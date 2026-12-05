/* ct_mcp2515.h - MCP2515 backend for the CAN module test (polled, one-shot, TXB0 only).
 * Standalone: does not use the Firmware_Gateway mcp2515.c, so both can live in one project. */
#ifndef CT_MCP2515_H
#define CT_MCP2515_H

#include "ct_common.h"

typedef struct {
	/* wiring */
	SPI_HandleTypeDef *hspi;
	GPIO_TypeDef *cs_port;
	uint16_t cs_pin;

	/* self-test results (Live Expressions) */
	uint8_t canstat_reset;     /* expect 0x80 */
	uint8_t canctrl_reset;     /* expect 0x87 */
	uint8_t pat_wr[4], pat_rd[4];
	uint8_t cnf_wr[3], cnf_rd[3];
	uint8_t loop_ok;           /* 1 = own frame came back in internal loopback */
	uint8_t ok;                /* in normal mode, ready */

	/* run-time health */
	uint32_t spi_err;          /* HAL SPI errors */
	uint32_t rx_ovf;           /* RX buffer overflow (EFLG RX0OVR/RX1OVR) */
	uint32_t merr;             /* CANINTF.MERRF: error during a TX or RX on the bus */
	uint32_t tx_txerr;         /* TXB0CTRL.TXERR after a send: bus error while sending */
	uint32_t tx_mloa;          /* TXB0CTRL.MLOA: lost arbitration */
	uint8_t last_txbctrl;      /* TXB0CTRL after the last send */
	uint8_t eflg, tec, rec;
} CtMcp;

int ct_mcp_init(CtMcp *m, SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port, uint16_t cs_pin);

/* send and wait (max ~5 ms) for the result: CT_TX_OK / NACK / TIMEOUT / DRVERR */
int ct_mcp_send(CtMcp *m, const CtFrame *f, ct_idle_fn idle);

/* 1 = frame read, 0 = nothing, -1 = SPI error */
int ct_mcp_recv(CtMcp *m, CtFrame *f);

/* refresh TEC/REC/EFLG, count + clear overflow / MERR (call ~10 Hz) */
void ct_mcp_counters(CtMcp *m);

#endif
