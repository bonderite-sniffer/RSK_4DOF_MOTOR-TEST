/* ct_fdcan.h - STM32H7 FDCAN backend (classic CAN, 1 Mbit/s, one-shot) for the TJA1051 path. */
#ifndef CT_FDCAN_H
#define CT_FDCAN_H

#include "ct_common.h"

#if CT_ENABLE_TJA

typedef struct {
	FDCAN_HandleTypeDef *h;

	/* config / self-test (Live Expressions) */
	uint32_t ker_hz;             /* FDCAN kernel clock used                          */
	uint32_t presc, seg1, seg2, sjw, tq;   /* computed nominal bit timing           */
	uint8_t rx_idle_high;        /* RX pin at boot: 1 = recessive (good), 0 = stuck LOW */
	uint8_t rx_idle_low_pct;     /* % of 200 samples that read LOW                   */
	uint8_t loop_ok;             /* 1 = internal loopback passed                     */
	uint8_t ok;
	uint32_t hal_err;

	/* run-time health */
	uint32_t lec[8];             /* last-error-code histogram: 1 stuff 2 form 3 ACK 4 bit1 5 bit0 6 CRC */
	uint32_t bus_off;            /* entries into bus-off (auto-recovered)            */
	uint32_t rx_lost;            /* RX FIFO0 message lost                            */
	uint8_t tec, rec, err_passive, is_bus_off;
	uint8_t last_tx_lec;         /* LEC of the last failed TX (0 = last TX was OK)   */
	uint8_t recent_lec;          /* last LEC 1..6 seen by ct_fd_poll_status          */
} CtFd;

int ct_fd_init(CtFd *d, FDCAN_HandleTypeDef *h);
int ct_fd_send(CtFd *d, const CtFrame *f, ct_idle_fn idle);
int ct_fd_recv(CtFd *d, CtFrame *f);
void ct_fd_poll_status(CtFd *d);     /* LEC histogram, bus-off recovery - call often */
void ct_fd_counters(CtFd *d);        /* TEC/REC (call ~10 Hz)                         */

#endif
#endif
