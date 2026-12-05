/* ct_fdcan.c - STM32H7 FDCAN backend (classic CAN 1 Mbit/s) for the TJA1051 path.
 *
 * The CubeMX settings of the FDCAN are mostly overwritten here (bit timing, message RAM layout,
 * mode, filters), so in CubeMX you only need: FDCANx activated, TX/RX pins, kernel clock source.
 *
 * Init = self test:
 *   RX pin idle level (recessive must be HIGH) -> bit timing from the kernel clock
 *   -> INTERNAL LOOPBACK frame (controller + message RAM, no transceiver involved)
 *   -> normal mode, auto-retransmission OFF (one-shot, same as the MCP2515 path).
 *
 * The protocol status register gives the error type of every failure (LEC):
 *   ACK error  = frame was transmitted correctly but nobody acknowledged it
 *   BIT0 error = we sent dominant but read recessive: the transceiver does not drive the bus
 *                (TXD not connected, TJA1051 S pin HIGH = silent mode, no VCC, CANH/CANL open)
 *   BIT1 error = we sent recessive but read dominant: bus held dominant / short
 *   STUFF/FORM/CRC = corrupted frames on the bus: bitrate mismatch, noise, termination
 */
#include "ct_fdcan.h"

#if CT_ENABLE_TJA

#ifndef HAL_FDCAN_MODULE_ENABLED
#error "Enable FDCAN in CubeMX (HAL_FDCAN_MODULE_ENABLED) or set CT_ENABLE_TJA 0"
#endif

#include <string.h>

static const uint32_t k_dlc[9] = {
	FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2, FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4,
	FDCAN_DLC_BYTES_5, FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8,
};

static uint8_t dlc_decode(uint32_t v)
{
	for (uint8_t i = 0; i <= 8; i++) {
		if (k_dlc[i] == v) {
			return i;
		}
	}
	return 8;   /* FD lengths > 8 cannot happen in classic mode */
}

/* nominal bit timing for CT_BITRATE from the kernel clock, sample point ~80 % */
static int calc_timing(CtFd *d)
{
	for (uint32_t p = 1; p <= 512; p++) {
		if (d->ker_hz % (p * CT_BITRATE) != 0) {
			continue;
		}
		uint32_t n = d->ker_hz / (p * CT_BITRATE);
		if (n < 8) {
			break;             /* clock too slow */
		}
		if (n > 80) {
			continue;          /* prefer a bigger prescaler, keep n reasonable */
		}
		uint32_t s2 = (n + 2) / 5;
		if (s2 < 2) {
			s2 = 2;
		}
		d->presc = p;
		d->tq = n;
		d->seg2 = s2;
		d->seg1 = n - 1 - s2;
		d->sjw = s2;
		return 0;
	}
	return -1;
}

static int configure(CtFd *d, uint32_t mode)
{
	FDCAN_HandleTypeDef *h = d->h;

	if (h->State == HAL_FDCAN_STATE_BUSY) {
		HAL_FDCAN_Stop(h);
	}
	h->Init.FrameFormat = FDCAN_FRAME_CLASSIC;
	h->Init.Mode = mode;
	h->Init.AutoRetransmission = DISABLE;     /* one-shot */
	h->Init.TransmitPause = DISABLE;
	h->Init.ProtocolException = DISABLE;
	h->Init.NominalPrescaler = d->presc;
	h->Init.NominalSyncJumpWidth = d->sjw;
	h->Init.NominalTimeSeg1 = d->seg1;
	h->Init.NominalTimeSeg2 = d->seg2;
	h->Init.DataPrescaler = 1;                 /* unused in classic mode, must pass the asserts */
	h->Init.DataSyncJumpWidth = 1;
	h->Init.DataTimeSeg1 = 1;
	h->Init.DataTimeSeg2 = 1;
	h->Init.MessageRAMOffset = CT_TJA_RAM_OFFSET;
	h->Init.StdFiltersNbr = 0;                 /* no filters: the global filter accepts everything */
	h->Init.ExtFiltersNbr = 0;
	h->Init.RxFifo0ElmtsNbr = 32;
	h->Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
	h->Init.RxFifo1ElmtsNbr = 0;
	h->Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
	h->Init.RxBuffersNbr = 0;
	h->Init.RxBufferSize = FDCAN_DATA_BYTES_8;
	h->Init.TxEventsNbr = 0;
	h->Init.TxBuffersNbr = 0;
	h->Init.TxFifoQueueElmtsNbr = 4;
	h->Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
	h->Init.TxElmtSize = FDCAN_DATA_BYTES_8;

	if (HAL_FDCAN_Init(h) != HAL_OK) {
		d->hal_err++;
		return -1;
	}
	if (HAL_FDCAN_ConfigGlobalFilter(h, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
	                                 FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) {
		d->hal_err++;
		return -1;
	}
	if (HAL_FDCAN_Start(h) != HAL_OK) {
		d->hal_err++;
		return -1;
	}
	return 0;
}

static int queue(CtFd *d, const CtFrame *f, uint32_t *mask)
{
	FDCAN_TxHeaderTypeDef th;

	memset(&th, 0, sizeof(th));
	th.Identifier = f->id;
	th.IdType = f->ext ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
	th.TxFrameType = FDCAN_DATA_FRAME;
	th.DataLength = k_dlc[f->dlc > 8 ? 8 : f->dlc];
	th.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	th.BitRateSwitch = FDCAN_BRS_OFF;
	th.FDFormat = FDCAN_CLASSIC_CAN;
	th.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	th.MessageMarker = 0;

	if (HAL_FDCAN_GetTxFifoFreeLevel(d->h) == 0) {
		return -1;
	}
	if (HAL_FDCAN_AddMessageToTxFifoQ(d->h, &th, (uint8_t *)f->data) != HAL_OK) {
		d->hal_err++;
		return -1;
	}
	*mask = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(d->h);   /* bit mask of the buffer used */
	return 0;
}

/* ------------------------------------------------------------ API */
int ct_fd_init(CtFd *d, FDCAN_HandleTypeDef *h)
{
	memset(d, 0, sizeof(*d));
	d->h = h;

#ifdef CT_TJA_S_PORT
	HAL_GPIO_WritePin(CT_TJA_S_PORT, CT_TJA_S_PIN, GPIO_PIN_RESET);   /* S low = normal mode */
	HAL_Delay(1);
#endif

	/* 1. RX idle level (pin may be in AF mode, IDR still shows the level) */
	uint32_t lows = 0;
	for (int i = 0; i < 200; i++) {
		if (HAL_GPIO_ReadPin(CT_TJA_RX_PORT, CT_TJA_RX_PIN) == GPIO_PIN_RESET) {
			lows++;
		}
		for (volatile int k = 0; k < 200; k++) {
		}
	}
	d->rx_idle_low_pct = (uint8_t)(lows / 2);
	d->rx_idle_high = (lows < 20);

	/* 2. bit timing */
	d->ker_hz = CT_TJA_KER_HZ ? CT_TJA_KER_HZ : HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN);
	if (d->ker_hz == 0 || calc_timing(d) != 0) {
		return CT_INIT_FD_CLOCK;
	}

	/* 3. internal loopback */
	if (configure(d, FDCAN_MODE_INTERNAL_LOOPBACK) != 0) {
		return CT_INIT_FD_HAL;
	}
	CtFrame lt = {.id = 0x7AB, .ext = 0, .dlc = 8, .data = {0x11, 0x22, 0x33, 0x44, 0xA5, 0x5A, 0x00, 0xFF}};
	CtFrame lr;
	uint32_t mask;
	if (queue(d, &lt, &mask) == 0) {
		uint32_t t0 = HAL_GetTick();
		while (HAL_GetTick() - t0 < 10) {
			if (ct_fd_recv(d, &lr) == 1) {
				d->loop_ok = (lr.id == lt.id && lr.ext == 0 && lr.dlc == 8 &&
				              memcmp(lr.data, lt.data, 8) == 0);
				break;
			}
		}
	}
	if (!d->loop_ok) {
		HAL_FDCAN_Stop(h);
		return CT_INIT_FD_LOOPBACK;
	}

	/* 4. normal mode */
	if (configure(d, FDCAN_MODE_NORMAL) != 0) {
		return CT_INIT_FD_HAL;
	}
	FDCAN_ProtocolStatusTypeDef ps;
	HAL_FDCAN_GetProtocolStatus(h, &ps);     /* clears the LEC left over from init */
	memset(d->lec, 0, sizeof(d->lec));
	d->ok = 1;
	return CT_INIT_OK;
}

int ct_fd_send(CtFd *d, const CtFrame *f, ct_idle_fn idle)
{
	uint32_t mask;

	ct_fd_poll_status(d);    /* keep the LEC of this frame separate from older ones */
	d->recent_lec = 0;
	if (queue(d, f, &mask) != 0) {
		return CT_TX_DRVERR;
	}
	uint32_t t0 = HAL_GetTick();
	while (d->h->Instance->TXBRP & mask) {
		if (HAL_GetTick() - t0 > 5) {
			HAL_FDCAN_AbortTxRequest(d->h, mask);
			ct_fd_poll_status(d);
			return CT_TX_TIMEOUT;
		}
		if (idle) {
			idle();
		}
	}
	if (d->h->Instance->TXBTO & mask) {
		d->last_tx_lec = 0;
		ct_fd_poll_status(d);
		return CT_TX_OK;
	}
	/* DAR = 1: a failed transmission ends with TXBCF set; the PSR tells why. idle() may already
	 * have read (and cleared) the LEC, so take it from recent_lec. */
	ct_fd_poll_status(d);
	d->last_tx_lec = d->recent_lec;
	return CT_TX_NACK;
}

int ct_fd_recv(CtFd *d, CtFrame *f)
{
	FDCAN_RxHeaderTypeDef rh;

	if (__HAL_FDCAN_GET_FLAG(d->h, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST)) {
		__HAL_FDCAN_CLEAR_FLAG(d->h, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);
		d->rx_lost++;
	}
	if (HAL_FDCAN_GetRxFifoFillLevel(d->h, FDCAN_RX_FIFO0) == 0) {
		return 0;
	}
	if (HAL_FDCAN_GetRxMessage(d->h, FDCAN_RX_FIFO0, &rh, f->data) != HAL_OK) {
		d->hal_err++;
		return -1;
	}
	f->id = rh.Identifier;
	f->ext = (rh.IdType == FDCAN_EXTENDED_ID);
	f->dlc = dlc_decode(rh.DataLength);
	return 1;
}

void ct_fd_poll_status(CtFd *d)
{
	FDCAN_ProtocolStatusTypeDef ps;

	if (HAL_FDCAN_GetProtocolStatus(d->h, &ps) != HAL_OK) {
		return;
	}
	if (ps.LastErrorCode > 0 && ps.LastErrorCode < 7) {
		d->lec[ps.LastErrorCode]++;
		d->recent_lec = (uint8_t)ps.LastErrorCode;
	}
	d->err_passive = (uint8_t)ps.ErrorPassive;
	if (ps.BusOff) {
		if (!d->is_bus_off) {
			d->bus_off++;
		}
		d->is_bus_off = 1;
		/* leave INIT: the controller rejoins after 128 x 11 recessive bits */
		CLEAR_BIT(d->h->Instance->CCCR, FDCAN_CCCR_INIT);
	} else {
		d->is_bus_off = 0;
	}
}

void ct_fd_counters(CtFd *d)
{
	FDCAN_ErrorCountersTypeDef ec;

	ct_fd_poll_status(d);
	if (HAL_FDCAN_GetErrorCounters(d->h, &ec) == HAL_OK) {
		d->tec = (uint8_t)ec.TxErrorCnt;
		d->rec = (uint8_t)ec.RxErrorCnt;
	}
}

#endif
