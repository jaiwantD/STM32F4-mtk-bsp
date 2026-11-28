/*
 * Application/app_main.c
 * STM32F446RE Node2 Gateway - Micro T-Kernel 3.0 BSP2 port
 *
 * Role: Receive CAN telemetry from STM32H533RE (MCP2515 over SPI1, "hspib"
 *       Micro T-Kernel device driver) and forward it as CSV lines over
 *       USART6 to the HC-05 Bluetooth module -> ESP32 dashboard, while also
 *       printing decoded values via tm_printf (USART2 debug console).
 *
 * Pin mapping (NUCLEO-F446RE):
 *   SPI1  : PA5=SCK, PA6=MISO, PA7=MOSI     (MCP2515 CAN controller, 500 kbps)
 *   GPIO  : PB6=CS (Arduino D10), PA10=INT (Arduino D2, unused/polled)
 *   USART2: PA2=TX, PA3=RX  (115200)  -> mtk3_bsp2 debug console (tm_printf)
 *   USART6: PC6=TX, PC7=RX  (9600)    -> HC-05 Bluetooth -> ESP32
 *
 * CAN Telemetry Protocol (matches STM32H533RE diag_task + sensor tasks):
 *   0x201  8B  Accel X,Y,Z (int16) + MPU Temp x100 (int16)
 *   0x202  6B  Gyro X,Y,Z (int16)
 *   0x203  6B  MQ5 Raw (uint16) + Voltage mV (uint16) + PPM (uint16)
 *   0x204  8B  BMP280 Pressure Pa (uint32) + Temp x100 (int16) + Alt m (int16)
 *   0x300  2B  Diagnosis/Alert bitmask
 *   0x100  4B  Sample ping -> replies with 0x101 (echoes seq byte)
 */

#include <tk/tkernel.h>
#include <tk/device.h>
#include <tm/tmonitor.h>
#include <stdio.h>
#include <string.h>
#include "stm32f4xx_hal.h"

/* ====== MCP2515 SPI Configuration ====== */
extern SPI_HandleTypeDef hspi1;
#define MCP2515_CS_PORT         GPIOB
#define MCP2515_CS_PIN          GPIO_PIN_6
#define MCP2515_SPI_TIMEOUT_MS  50

/* MCP2515 commands */
#define MCP2515_CMD_RESET       0xC0
#define MCP2515_CMD_READ        0x03
#define MCP2515_CMD_WRITE       0x02
#define MCP2515_CMD_BIT_MODIFY  0x05
#define MCP2515_CMD_RTS_TXB0    0x81

/* MCP2515 registers */
#define MCP2515_CANSTAT         0x0E
#define MCP2515_CANCTRL         0x0F
#define MCP2515_CNF3            0x28
#define MCP2515_CNF2            0x29
#define MCP2515_CNF1            0x2A
#define MCP2515_CANINTE         0x2B
#define MCP2515_CANINTF         0x2C
#define MCP2515_TXB0CTRL        0x30
#define MCP2515_TXB0SIDH        0x31
#define MCP2515_TXB0SIDL        0x32
#define MCP2515_TXB0DLC         0x35
#define MCP2515_TXB0D0          0x36
#define MCP2515_RXB0CTRL        0x60
#define MCP2515_RXB0SIDH        0x61
#define MCP2515_RXB0SIDL        0x62
#define MCP2515_RXB0DLC         0x65
#define MCP2515_RXB0D0          0x66

/* MCP2515 mode bits */
#define MCP2515_MODE_MASK       0xE0
#define MCP2515_MODE_NORMAL     0x00
#define MCP2515_MODE_CONFIG     0x80

/* Diagnosis alert bitmask (CAN ID 0x300, matches STM32H533RE diag_task) */
#define DIAG_ALERT_SENSOR_MPU    0x0001
#define DIAG_ALERT_SENSOR_BMP    0x0002
#define DIAG_ALERT_SENSOR_MQ5    0x0004
#define DIAG_ALERT_CRASH         0x0008
#define DIAG_ALERT_ROLLOVER      0x0010
#define DIAG_ALERT_CABIN_PRESS   0x0020
#define DIAG_ALERT_GAS_LEAK      0x0040

/* ====== Bluetooth USART6 Configuration (HC-05 -> ESP32) ====== */
extern UART_HandleTypeDef huart6;
#define BT_UART_BAUDRATE  9600

/* ====== Log / SPI / Bluetooth Synchronization ====== */
LOCAL ID log_semid = 0;
LOCAL CONST T_CSEM log_csem = { NULL, TA_TFIFO | TA_FIRST, 1, 1 };

LOCAL ID spi_semid = 0;
LOCAL CONST T_CSEM spi_csem = { NULL, TA_TFIFO | TA_FIRST, 1, 1 };

LOCAL ID bt_semid = 0;
LOCAL CONST T_CSEM bt_csem = { NULL, TA_TFIFO | TA_FIRST, 1, 1 };

LOCAL void log_lock(void)   { if (log_semid > E_OK) tk_wai_sem(log_semid, 1, TMO_FEVR); }
LOCAL void log_unlock(void) { if (log_semid > E_OK) tk_sig_sem(log_semid, 1); }
LOCAL void spi_lock(void)   { if (spi_semid > E_OK) tk_wai_sem(spi_semid, 1, TMO_FEVR); }
LOCAL void spi_unlock(void) { if (spi_semid > E_OK) tk_sig_sem(spi_semid, 1); }
LOCAL void bt_lock(void)    { if (bt_semid  > E_OK) tk_wai_sem(bt_semid, 1, TMO_FEVR); }
LOCAL void bt_unlock(void)  { if (bt_semid  > E_OK) tk_sig_sem(bt_semid, 1); }

/* ====== Task Definitions ====== */
LOCAL void mcp2515_task(INT stacd, void *exinf);
LOCAL ID   mcp_tskid;
LOCAL T_CTSK mcp_ctsk = {
	.itskpri = 9,
	.stksz   = 3072,
	.task    = mcp2515_task,
	.tskatr  = TA_HLNG | TA_RNG3,
};

LOCAL void heartbeat_task(INT stacd, void *exinf);
LOCAL ID   hb_tskid;
LOCAL T_CTSK hb_ctsk = {
	.itskpri = 11,
	.stksz   = 1024,
	.task    = heartbeat_task,
	.tskatr  = TA_HLNG | TA_RNG3,
};

/* ====== Micro T-Kernel 3.0 HAL SPI Device Driver ("hspib" for SPI1) ====== */
typedef struct {
	SPI_HandleTypeDef	*hspi;
	ID			devid;
	UINT			omode;
} T_HAL_SPI_DCB;

LOCAL T_HAL_SPI_DCB dev_spi_cb = {0};

LOCAL ER dev_spi_openfn(ID devid, UINT omode, void *exinf)
{
	T_HAL_SPI_DCB *p_dcb = (T_HAL_SPI_DCB*)exinf;
	p_dcb->omode = omode;
	return E_OK;
}

LOCAL ER dev_spi_closefn(ID devid, UINT option, void *exinf)
{
	return E_OK;
}

LOCAL ER dev_spi_execfn(T_DEVREQ *devreq, TMO tmout, void *exinf)
{
	T_HAL_SPI_DCB *p_dcb = (T_HAL_SPI_DCB*)exinf;
	HAL_StatusTypeDef sts;

	if (devreq == NULL || devreq->buf == NULL || devreq->size <= 0) {
		return E_PAR;
	}

	spi_lock();
	if (devreq->cmd == TDC_READ) {
		sts = HAL_SPI_Receive(p_dcb->hspi, (uint8_t*)devreq->buf, (uint16_t)devreq->size, MCP2515_SPI_TIMEOUT_MS);
	} else if (devreq->cmd == TDC_WRITE) {
		sts = HAL_SPI_Transmit(p_dcb->hspi, (uint8_t*)devreq->buf, (uint16_t)devreq->size, MCP2515_SPI_TIMEOUT_MS);
	} else {
		spi_unlock();
		return E_NOSPT;
	}
	spi_unlock();

	if (sts == HAL_OK) {
		devreq->asize = devreq->size;
		devreq->error = E_OK;
		return E_OK;
	}

	devreq->error = E_IO;
	return E_IO;
}

LOCAL INT dev_spi_waitfn(T_DEVREQ *devreq, INT nreq, TMO tmout, void *exinf)
{
	return nreq;
}

LOCAL ER dev_spi_abortfn(ID tskid, T_DEVREQ *devreq, INT nreq, void *exinf)
{
	return E_OK;
}

LOCAL INT dev_spi_eventfn(INT evttyp, void *evtinf, void *exinf)
{
	return 0;
}

LOCAL ER dev_init_hal_spi(SPI_HandleTypeDef *hspi)
{
	T_DDEV ddev = {0};
	T_IDEV idev = {0};
	ID devid;

	dev_spi_cb.hspi = hspi;

	ddev.exinf   = &dev_spi_cb;
	ddev.drvatr  = 0;
	ddev.devatr  = TDK_UNDEF;
	ddev.nsub    = 0;
	ddev.blksz   = 1;
	ddev.openfn  = (FP)dev_spi_openfn;
	ddev.closefn = (FP)dev_spi_closefn;
	ddev.execfn  = (FP)dev_spi_execfn;
	ddev.waitfn  = (FP)dev_spi_waitfn;
	ddev.abortfn = (FP)dev_spi_abortfn;
	ddev.eventfn = (FP)dev_spi_eventfn;

	devid = tk_def_dev((CONST UB*)"hspib", &ddev, &idev);
	if (devid <= E_OK) {
		return (ER)devid;
	}
	dev_spi_cb.devid = devid;
	return E_OK;
}

/* ====== USART6 Bluetooth Init (manual - not part of the CubeMX .ioc) ====== */
LOCAL void bt_uart_init(void)
{
	GPIO_InitTypeDef gpio = {0};

	__HAL_RCC_USART6_CLK_ENABLE();
	__HAL_RCC_GPIOC_CLK_ENABLE();

	gpio.Pin       = GPIO_PIN_6 | GPIO_PIN_7;
	gpio.Mode      = GPIO_MODE_AF_PP;
	gpio.Pull      = GPIO_PULLUP;
	gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
	gpio.Alternate = GPIO_AF8_USART6;
	HAL_GPIO_Init(GPIOC, &gpio);

	huart6.Instance          = USART6;
	huart6.Init.BaudRate     = BT_UART_BAUDRATE;
	huart6.Init.WordLength   = UART_WORDLENGTH_8B;
	huart6.Init.StopBits     = UART_STOPBITS_1;
	huart6.Init.Parity       = UART_PARITY_NONE;
	huart6.Init.Mode         = UART_MODE_TX_RX;
	huart6.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
	huart6.Init.OverSampling = UART_OVERSAMPLING_16;

	if (HAL_UART_Init(&huart6) != HAL_OK) {
		log_lock();
		tm_printf((UB*)"[BT] ERROR: USART6 init failed\n");
		log_unlock();
	}
}

LOCAL void bt_send(const char *msg)
{
	bt_lock();
	HAL_UART_Transmit(&huart6, (uint8_t*)msg, (uint16_t)strlen(msg), 100);
	bt_unlock();
}

/* ====== MCP2515 Low-Level Helpers (via uT-Kernel "hspib" device) ====== */
LOCAL void mcp2515_gpio_init(void)
{
	/* CS pin already configured in Core/Src/main.c MX_GPIO_Init(). */
	HAL_GPIO_WritePin(MCP2515_CS_PORT, MCP2515_CS_PIN, GPIO_PIN_SET);
}

LOCAL void mcp2515_cs_select(void)   { HAL_GPIO_WritePin(MCP2515_CS_PORT, MCP2515_CS_PIN, GPIO_PIN_RESET); }
LOCAL void mcp2515_cs_unselect(void) { HAL_GPIO_WritePin(MCP2515_CS_PORT, MCP2515_CS_PIN, GPIO_PIN_SET); }

LOCAL INT mcp2515_spi_xfer(ID spi_dd, const UB *tx, UB *rx, INT len)
{
	HAL_StatusTypeDef sts;

	if ((spi_dd <= E_OK) || (tx == NULL) || (rx == NULL) || (len <= 0)) {
		return -1;
	}

	spi_lock();
	mcp2515_cs_select();
	sts = HAL_SPI_TransmitReceive(dev_spi_cb.hspi, (uint8_t*)tx, (uint8_t*)rx, (uint16_t)len, MCP2515_SPI_TIMEOUT_MS);
	mcp2515_cs_unselect();
	spi_unlock();

	return (sts == HAL_OK) ? 0 : -1;
}

LOCAL INT mcp2515_reset(ID spi_dd)
{
	UB tx[1] = { MCP2515_CMD_RESET };
	UB rx[1] = { 0 };

	if (mcp2515_spi_xfer(spi_dd, tx, rx, 1) != 0) {
		return -1;
	}
	tk_dly_tsk(10);
	return 0;
}

LOCAL INT mcp2515_read_reg(ID spi_dd, UB reg, UB *val)
{
	UB tx[3] = { MCP2515_CMD_READ, reg, 0x00 };
	UB rx[3] = { 0, 0, 0 };

	if (mcp2515_spi_xfer(spi_dd, tx, rx, 3) != 0) {
		return -1;
	}
	*val = rx[2];
	return 0;
}

LOCAL INT mcp2515_write_reg(ID spi_dd, UB reg, UB val)
{
	UB tx[3] = { MCP2515_CMD_WRITE, reg, val };
	UB rx[3] = { 0, 0, 0 };
	return mcp2515_spi_xfer(spi_dd, tx, rx, 3);
}

LOCAL INT mcp2515_bit_modify(ID spi_dd, UB reg, UB mask, UB data)
{
	UB tx[4] = { MCP2515_CMD_BIT_MODIFY, reg, mask, data };
	UB rx[4] = { 0, 0, 0, 0 };
	return mcp2515_spi_xfer(spi_dd, tx, rx, 4);
}

LOCAL INT mcp2515_set_mode(ID spi_dd, UB mode)
{
	UB canstat = 0;
	INT i;

	if (mcp2515_bit_modify(spi_dd, MCP2515_CANCTRL, MCP2515_MODE_MASK, mode) != 0) {
		return -1;
	}

	for (i = 0; i < 20; i++) {
		if (mcp2515_read_reg(spi_dd, MCP2515_CANSTAT, &canstat) == 0) {
			if ((canstat & MCP2515_MODE_MASK) == mode) {
				return 0;
			}
		}
		tk_dly_tsk(5);
	}

	log_lock();
	tm_printf((UB*)"[MCP2515] set_mode 0x%02X timeout, CANSTAT=0x%02X\n", mode, canstat);
	log_unlock();
	return -1;
}

LOCAL INT mcp2515_init_500k_8mhz(ID spi_dd)
{
	if (mcp2515_reset(spi_dd) != 0) return -1;
	if (mcp2515_set_mode(spi_dd, MCP2515_MODE_CONFIG) != 0) return -1;
	if (mcp2515_write_reg(spi_dd, MCP2515_CNF1, 0x00) != 0) return -1;
	if (mcp2515_write_reg(spi_dd, MCP2515_CNF2, 0x90) != 0) return -1;
	if (mcp2515_write_reg(spi_dd, MCP2515_CNF3, 0x02) != 0) return -1;
	/* Accept any standard frame into RXB0 */
	if (mcp2515_write_reg(spi_dd, MCP2515_RXB0CTRL, 0x60) != 0) return -1;
	if (mcp2515_write_reg(spi_dd, MCP2515_CANINTE, 0x00) != 0) return -1; /* polling */
	if (mcp2515_write_reg(spi_dd, MCP2515_CANINTF, 0x00) != 0) return -1;
	if (mcp2515_set_mode(spi_dd, MCP2515_MODE_NORMAL) != 0) return -1;
	return 0;
}

LOCAL INT mcp2515_send_std(ID spi_dd, UW can_id, const UB *data, UB dlc)
{
	UB tx[2] = { MCP2515_CMD_RTS_TXB0, 0 };
	UB rx[2] = { 0, 0 };
	UB txreq = 0;
	INT i;

	if (dlc > 8) dlc = 8;

	if (mcp2515_write_reg(spi_dd, MCP2515_TXB0SIDH, (UB)(can_id >> 3)) != 0) return -1;
	if (mcp2515_write_reg(spi_dd, MCP2515_TXB0SIDL, (UB)((can_id & 0x07) << 5)) != 0) return -1;
	if (mcp2515_write_reg(spi_dd, MCP2515_TXB0DLC, (UB)(dlc & 0x0F)) != 0) return -1;

	for (i = 0; i < dlc; i++) {
		if (mcp2515_write_reg(spi_dd, (UB)(MCP2515_TXB0D0 + i), data[i]) != 0) return -1;
	}

	if (mcp2515_spi_xfer(spi_dd, tx, rx, 1) != 0) return -1;

	for (i = 0; i < 20; i++) {
		if (mcp2515_read_reg(spi_dd, MCP2515_TXB0CTRL, &txreq) != 0) return -1;
		if ((txreq & 0x08) == 0) return 0;
		tk_dly_tsk(2);
	}

	return -1;
}

LOCAL INT mcp2515_recv_std(ID spi_dd, UW *can_id, UB *data, UB *dlc)
{
	UB intf = 0;
	UB sidh = 0;
	UB sidl = 0;
	UB rd_dlc = 0;
	INT i;

	if (mcp2515_read_reg(spi_dd, MCP2515_CANINTF, &intf) != 0) return -1;
	if ((intf & 0x01) == 0) return 1; /* no data */

	if (mcp2515_read_reg(spi_dd, MCP2515_RXB0SIDH, &sidh) != 0) return -1;
	if (mcp2515_read_reg(spi_dd, MCP2515_RXB0SIDL, &sidl) != 0) return -1;
	if (mcp2515_read_reg(spi_dd, MCP2515_RXB0DLC, &rd_dlc) != 0) return -1;

	*can_id = ((UW)sidh << 3) | ((UW)sidl >> 5);
	*dlc = (UB)(rd_dlc & 0x0F);
	if (*dlc > 8) *dlc = 8;

	for (i = 0; i < *dlc; i++) {
		if (mcp2515_read_reg(spi_dd, (UB)(MCP2515_RXB0D0 + i), &data[i]) != 0) return -1;
	}

	if (mcp2515_bit_modify(spi_dd, MCP2515_CANINTF, 0x01, 0x00) != 0) return -1;
	return 0;
}

/* ====== CAN Decode + Bluetooth Forward Task ====== */
LOCAL void mcp2515_task(INT stacd, void *exinf)
{
	UB tx_data[8] = {0};
	UB rx_data[8] = {0};
	UB dlc = 0;
	UW rx_id = 0;
	INT ret;
	BOOL initialized = FALSE;
	ID spi_dd = E_NOEXS;

	H ax, ay, az, gx, gy, gz, mpu_temp_x100;
	UW mq5_raw, mq5_mv, mq5_ppm;
	UW bmp_press_pa;
	H  bmp_temp_x100, bmp_alt_m;
	UW diag_flags;
	INT ti, tf;
	char csv[96];

	log_lock();
	tm_printf((UB*)"[MCP2515] Task started via uT-Kernel SPI device API (hspib)\n");
	log_unlock();

	mcp2515_gpio_init();
	bt_uart_init();
	bt_send("F446_MTK_GATEWAY_BOOT\r\n");

	spi_dd = tk_opn_dev((UB*)"hspib", TD_UPDATE);
	if (spi_dd <= E_OK) {
		log_lock();
		tm_printf((UB*)"[MCP2515] ERROR: tk_opn_dev(hspib) failed, err=%d\n", spi_dd);
		log_unlock();
		return;
	}

	while (1) {
		if (!initialized) {
			if (mcp2515_init_500k_8mhz(spi_dd) != 0) {
				log_lock();
				tm_printf((UB*)"[MCP2515] ERROR: init failed. Retrying in 2s... (check PB6=CS, PA5=SCK, PA6=SO, PA7=SI)\n");
				log_unlock();
				tk_dly_tsk(2000);
				continue;
			}
			initialized = TRUE;
			log_lock();
			tm_printf((UB*)"[MCP2515] Init OK via uT-Kernel hspib, mode=NORMAL, bitrate=500k\n");
			tm_printf((UB*)"[MCP2515] Listening for sensor CAN frames, forwarding to USART6 BT...\n\n");
			log_unlock();
		}

		ret = mcp2515_recv_std(spi_dd, &rx_id, rx_data, &dlc);
		if (ret == 0) {
			switch (rx_id) {
			case 0x201: /* MPU6050 Accel (X,Y,Z) + Temperature */
				if (dlc >= 8) {
					ax = (H)((rx_data[0] << 8) | rx_data[1]);
					ay = (H)((rx_data[2] << 8) | rx_data[3]);
					az = (H)((rx_data[4] << 8) | rx_data[5]);
					mpu_temp_x100 = (H)((rx_data[6] << 8) | rx_data[7]);
					ti = mpu_temp_x100 / 100;
					tf = (mpu_temp_x100 >= 0) ? (mpu_temp_x100 % 100) : (-(mpu_temp_x100 % 100));

					log_lock();
					tm_printf((UB*)"[CAN 0x201] ACC: X=%6d Y=%6d Z=%6d | TMP: %d.%02dC\n",
						ax, ay, az, ti, tf);
					log_unlock();

					snprintf(csv, sizeof(csv), "ACC,%d,%d,%d,%d\r\n", ax, ay, az, mpu_temp_x100);
					bt_send(csv);
				}
				break;

			case 0x202: /* MPU6050 Gyro (X,Y,Z) */
				if (dlc >= 6) {
					gx = (H)((rx_data[0] << 8) | rx_data[1]);
					gy = (H)((rx_data[2] << 8) | rx_data[3]);
					gz = (H)((rx_data[4] << 8) | rx_data[5]);

					log_lock();
					tm_printf((UB*)"[CAN 0x202] GYR: X=%6d Y=%6d Z=%6d\n", gx, gy, gz);
					log_unlock();

					snprintf(csv, sizeof(csv), "GYR,%d,%d,%d\r\n", gx, gy, gz);
					bt_send(csv);
				}
				break;

			case 0x203: /* MQ5 Gas Sensor Telemetry */
				if (dlc >= 6) {
					mq5_raw = (UW)((rx_data[0] << 8) | rx_data[1]);
					mq5_mv  = (UW)((rx_data[2] << 8) | rx_data[3]);
					mq5_ppm = (UW)((rx_data[4] << 8) | rx_data[5]);

					log_lock();
					tm_printf((UB*)"[CAN 0x203] MQ5: Raw=%4d | Volt=%4d mV | PPM=%4d\n",
						mq5_raw, mq5_mv, mq5_ppm);
					log_unlock();

					snprintf(csv, sizeof(csv), "MQ5,%lu,%lu,%lu\r\n", mq5_raw, mq5_mv, mq5_ppm);
					bt_send(csv);
				}
				break;

			case 0x204: /* BMP280 Barometer Telemetry */
				if (dlc >= 8) {
					bmp_press_pa = ((UW)rx_data[0] << 24) | ((UW)rx_data[1] << 16) |
					               ((UW)rx_data[2] << 8)  | (UW)rx_data[3];
					bmp_temp_x100 = (H)((rx_data[4] << 8) | rx_data[5]);
					bmp_alt_m     = (H)((rx_data[6] << 8) | rx_data[7]);
					ti = bmp_temp_x100 / 100;
					tf = (bmp_temp_x100 >= 0) ? (bmp_temp_x100 % 100) : (-(bmp_temp_x100 % 100));

					log_lock();
					tm_printf((UB*)"[CAN 0x204] BMP280: Press=%d Pa | Temp=%d.%02dC | Alt=%d m\n",
						bmp_press_pa, ti, tf, bmp_alt_m);
					log_unlock();

					snprintf(csv, sizeof(csv), "BMP,%lu,%d,%d\r\n", bmp_press_pa, bmp_temp_x100, bmp_alt_m);
					bt_send(csv);
				}
				break;

			case 0x300: /* Diagnosis/Alert bitmask from H533 diag_task */
				if (dlc >= 2) {
					diag_flags = (UW)((rx_data[0] << 8) | rx_data[1]);

					log_lock();
					tm_printf((UB*)"[CAN 0x300] DIAG ALERT flags=0x%04X\n", diag_flags);
					log_unlock();

					snprintf(csv, sizeof(csv), "DIAG,%u,%u,%u,%u,%u,%u,%u\r\n",
						(diag_flags & DIAG_ALERT_SENSOR_MPU) ? 1 : 0,
						(diag_flags & DIAG_ALERT_SENSOR_BMP) ? 1 : 0,
						(diag_flags & DIAG_ALERT_SENSOR_MQ5) ? 1 : 0,
						(diag_flags & DIAG_ALERT_CRASH)      ? 1 : 0,
						(diag_flags & DIAG_ALERT_ROLLOVER)   ? 1 : 0,
						(diag_flags & DIAG_ALERT_CABIN_PRESS)? 1 : 0,
						(diag_flags & DIAG_ALERT_GAS_LEAK)   ? 1 : 0);
					bt_send(csv);
				}
				break;

			case 0x100: /* Sample Ping -> reply 0x101 */
				tx_data[0] = 0x5A;
				tx_data[1] = rx_data[1];
				tx_data[2] = 0x46;
				tx_data[3] = 0x34;
				mcp2515_send_std(spi_dd, 0x101, tx_data, 4);

				log_lock();
				tm_printf((UB*)"[CAN 0x100] Ping SEQ=%d (replied 0x101)\n", rx_data[1]);
				log_unlock();
				break;

			default:
				log_lock();
				tm_printf((UB*)"[CAN 0x%03X] DLC=%d D0=0x%02X D1=0x%02X\n",
					rx_id, dlc, rx_data[0], rx_data[1]);
				log_unlock();
				break;
			}
		} else if (ret < 0) {
			log_lock();
			tm_printf((UB*)"[MCP2515] ERROR: read failed\n");
			log_unlock();
			tk_dly_tsk(50);
		}

		tk_dly_tsk(5);
	}
}

/* ====== Heartbeat Task (confirms RTOS is alive on the debug console) ====== */
LOCAL void heartbeat_task(INT stacd, void *exinf)
{
	int msg_count = 0;

	log_lock();
	tm_printf((UB*)"[HB] Gateway heartbeat task started\n");
	log_unlock();

	while (1) {
		msg_count++;
		log_lock();
		tm_printf((UB*)"[HB] F446 MTK Gateway alive, tick #%d\n", msg_count);
		log_unlock();
		tk_dly_tsk(5000);
	}
}

/* ====== Main Application Entry Point ====== */
EXPORT INT usermain(void)
{
	log_semid = tk_cre_sem(&log_csem);
	spi_semid = tk_cre_sem(&spi_csem);
	bt_semid  = tk_cre_sem(&bt_csem);

	log_lock();
	tm_putstring((UB*)"\n");
	tm_putstring((UB*)"=====================================\n");
	tm_putstring((UB*)"  uT-Kernel 3.0 BSP2 Node2 Gateway\n");
	tm_putstring((UB*)"  STM32F446RE Cortex-M4\n");
	tm_putstring((UB*)"  NUCLEO-F446RE Board\n");
	tm_putstring((UB*)"=====================================\n");
	tm_putstring((UB*)"Starting RTOS Tasks...\n\n");
	log_unlock();

	/* Register Micro T-Kernel HAL SPI Device Driver ("hspib" for SPI1) */
	ER spi_reg_err = dev_init_hal_spi(&hspi1);
	if (spi_reg_err >= E_OK) {
		log_lock();
		tm_printf((UB*)"[INIT] Micro T-Kernel SPI device driver 'hspib' registered successfully\n");
		log_unlock();
	} else {
		log_lock();
		tm_printf((UB*)"[INIT] ERROR: dev_init_hal_spi failed, err=%d\n", spi_reg_err);
		log_unlock();
	}

	/* Create & Start MCP2515 CAN Decode + Bluetooth Forward Task */
	mcp_tskid = tk_cre_tsk(&mcp_ctsk);
	if (mcp_tskid > 0) {
		tk_sta_tsk(mcp_tskid, 0);
		log_lock();
		tm_printf((UB*)"[INIT] MCP2515 Task started (ID: %d)\n", mcp_tskid);
		log_unlock();
	} else {
		log_lock();
		tm_printf((UB*)"[INIT] ERROR: Failed to create MCP2515 task\n");
		log_unlock();
	}

	/* Create & Start Heartbeat Task */
	hb_tskid = tk_cre_tsk(&hb_ctsk);
	if (hb_tskid > 0) {
		tk_sta_tsk(hb_tskid, 0);
		log_lock();
		tm_printf((UB*)"[INIT] Heartbeat Task started (ID: %d)\n", hb_tskid);
		log_unlock();
	} else {
		log_lock();
		tm_printf((UB*)"[INIT] ERROR: Failed to create Heartbeat task\n");
		log_unlock();
	}

	log_lock();
	tm_putstring((UB*)"[INIT] All tasks initialized. System running.\n\n");
	log_unlock();

	tk_slp_tsk(TMO_FEVR);

	return 0;
}
