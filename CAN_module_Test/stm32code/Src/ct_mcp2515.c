/* ct_mcp2515.c - MCP2515 backend for the CAN module test.
 *
 * Init = step-by-step self test (same idea as Firmware_Gateway mcp2515_diag.c):
 *   reset -> CANSTAT/CANCTRL defaults -> register write/read patterns -> bit timing readback
 *   -> INTERNAL LOOPBACK frame (proves the oscillator + CAN controller, no bus needed)
 *   -> normal mode, one-shot (a frame is sent once; failure is reported, not retried).
 * TX uses only TXB0 and waits for the result, so every request gets its own verdict.
 */
#include "ct_mcp2515.h"
#include <string.h>

/* SPI instructions */
#define CMD_RESET        0xC0
#define CMD_READ         0x03
#define CMD_WRITE        0x02
#define CMD_BITMOD       0x05
#define CMD_RX_STATUS    0xB0
#define CMD_READ_RXB0    0x90
#define CMD_READ_RXB1    0x94
#define CMD_LOAD_TXB0    0x40
#define CMD_RTS_TXB0     0x81

/* registers */
#define REG_CANSTAT   0x0E
#define REG_CANCTRL   0x0F
#define REG_TEC       0x1C
#define REG_CNF3      0x28
#define REG_CNF1      0x2A
#define REG_CANINTE   0x2B
#define REG_CANINTF   0x2C
#define REG_EFLG      0x2D
#define REG_TXB0CTRL  0x30
#define REG_RXB0CTRL  0x60
#define REG_RXB1CTRL  0x70

#define MODE_MASK      0xE0
#define MODE_NORMAL    0x00
#define MODE_LOOPBACK  0x40
#define MODE_CONFIG    0x80
#define CANCTRL_OSM    0x08
#define CANCTRL_ABAT   0x10

#define INTF_RX0IF    0x01
#define INTF_ERRIF    0x20
#define INTF_MERRF    0x80
#define EFLG_RX0OVR   0x40
#define EFLG_RX1OVR   0x80

#define TXB_ABTF      0x40
#define TXB_MLOA      0x20
#define TXB_TXERR     0x10
#define TXB_TXREQ     0x08

#define SPI_MAX       16u

/* ------------------------------------------------------------ SPI */
static int xfer(CtMcp *m, const uint8_t *tx, uint8_t *rx, uint16_t n)
{
	uint8_t dummy[SPI_MAX];

	if (n == 0 || n > SPI_MAX) {
		return -1;
	}
	if (rx == NULL) {
		rx = dummy;
	}
	HAL_GPIO_WritePin(m->cs_port, m->cs_pin, GPIO_PIN_RESET);
	HAL_StatusTypeDef s = HAL_SPI_TransmitReceive(m->hspi, (uint8_t *)tx, rx, n, 5);
	HAL_GPIO_WritePin(m->cs_port, m->cs_pin, GPIO_PIN_SET);
	if (s != HAL_OK) {
		m->spi_err++;
		return -1;
	}
	return 0;
}

static int rd(CtMcp *m, uint8_t reg, uint8_t *out, uint8_t n)
{
	uint8_t tx[SPI_MAX] = {CMD_READ, reg};
	uint8_t rx[SPI_MAX];

	if (xfer(m, tx, rx, (uint16_t)(n + 2)) != 0) {
		return -1;
	}
	memcpy(out, &rx[2], n);
	return 0;
}

static int rd1(CtMcp *m, uint8_t reg, uint8_t *v)
{
	return rd(m, reg, v, 1);
}

static int wr(CtMcp *m, uint8_t reg, const uint8_t *d, uint8_t n)
{
	uint8_t tx[SPI_MAX] = {CMD_WRITE, reg};

	memcpy(&tx[2], d, n);
	return xfer(m, tx, NULL, (uint16_t)(n + 2));
}

static int wr1(CtMcp *m, uint8_t reg, uint8_t v)
{
	return wr(m, reg, &v, 1);
}

static int bitmod(CtMcp *m, uint8_t reg, uint8_t mask, uint8_t val)
{
	uint8_t tx[4] = {CMD_BITMOD, reg, mask, val};

	return xfer(m, tx, NULL, 4);
}

/* ------------------------------------------------------------ helpers */
static void timing(uint8_t *cnf1, uint8_t *cnf2, uint8_t *cnf3)
{
	/* TQ = 2 * (BRP + 1) / Fosc.  Bit = Sync(1) + PropSeg + PS1 + PS2
	 * CNF1 = (SJW-1)<<6 | BRP;  CNF2 = BTLMODE | (PS1-1)<<3 | (PropSeg-1);  CNF3 = PS2-1 */
#if (CT_MCP_OSC_HZ == 8000000u)
	/* OUT OF SPEC: 4 TQ = 1+1+1+1, sample point 75 %, PS2 = 1 TQ (datasheet min 2) */
	*cnf1 = 0x00;
	*cnf2 = 0x80;
	*cnf3 = 0x00;
#elif (CT_MCP_OSC_HZ == 16000000u)
	/* 8 TQ = 1+2+3+2, sample point 75 % */
	*cnf1 = 0x00;
	*cnf2 = (uint8_t)(0x80 | ((3 - 1) << 3) | (2 - 1));
	*cnf3 = (uint8_t)(2 - 1);
#elif (CT_MCP_OSC_HZ == 20000000u)
	/* 10 TQ = 1+3+4+2, sample point 80 % */
	*cnf1 = 0x00;
	*cnf2 = (uint8_t)(0x80 | ((4 - 1) << 3) | (3 - 1));
	*cnf3 = (uint8_t)(2 - 1);
#else
#error "CT_MCP_OSC_HZ must be 8, 16 or 20 MHz (1 Mbit/s)"
#endif
}

static void encode_id(uint32_t id, uint8_t ext, uint8_t out[4])
{
	if (ext) {
		out[0] = (uint8_t)(id >> 21);
		out[1] = (uint8_t)(((id >> 13) & 0xE0) | 0x08 | ((id >> 16) & 0x03));
		out[2] = (uint8_t)(id >> 8);
		out[3] = (uint8_t)id;
	} else {
		out[0] = (uint8_t)(id >> 3);
		out[1] = (uint8_t)((id & 0x07) << 5);
		out[2] = 0;
		out[3] = 0;
	}
}

static void decode_id(const uint8_t in[4], uint32_t *id, uint8_t *ext)
{
	if (in[1] & 0x08) {
		*ext = 1;
		*id = ((uint32_t)in[0] << 21) | ((uint32_t)(in[1] & 0xE0) << 13) |
		      ((uint32_t)(in[1] & 0x03) << 16) | ((uint32_t)in[2] << 8) | in[3];
	} else {
		*ext = 0;
		*id = ((uint32_t)in[0] << 3) | (in[1] >> 5);
	}
}

static int set_mode(CtMcp *m, uint8_t mode_bits, uint8_t extra)
{
	uint8_t v;

	wr1(m, REG_CANCTRL, (uint8_t)(mode_bits | extra));
	uint32_t t0 = HAL_GetTick();
	do {
		if (rd1(m, REG_CANSTAT, &v) == 0 && (v & MODE_MASK) == mode_bits) {
			return 0;
		}
	} while (HAL_GetTick() - t0 < 20);
	return -1;
}

static int load_txb0(CtMcp *m, const CtFrame *f)
{
	uint8_t tx[14];
	uint8_t dlc = f->dlc > 8 ? 8 : f->dlc;

	tx[0] = CMD_LOAD_TXB0;
	encode_id(f->id, f->ext, &tx[1]);
	tx[5] = dlc;
	memcpy(&tx[6], f->data, dlc);
	return xfer(m, tx, NULL, (uint16_t)(6 + dlc));
}

static int read_rxb(CtMcp *m, uint8_t cmd, CtFrame *f)
{
	uint8_t tx[14] = {cmd};
	uint8_t rx[14];

	if (xfer(m, tx, rx, 14) != 0) {
		return -1;
	}
	decode_id(&rx[1], &f->id, &f->ext);
	f->dlc = rx[5] & 0x0F;
	if (f->dlc > 8) {
		f->dlc = 8;
	}
	memcpy(f->data, &rx[6], 8);
	return 0;
}

/* ------------------------------------------------------------ API */
int ct_mcp_init(CtMcp *m, SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port, uint16_t cs_pin)
{
	static const uint8_t pat[4] = {0x55, 0xAA, 0x0F, 0xF0};

	memset(m, 0, sizeof(*m));
	m->hspi = hspi;
	m->cs_port = cs_port;
	m->cs_pin = cs_pin;
	HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
	HAL_Delay(2);

	/* 1. reset -> configuration mode */
	uint8_t rst = CMD_RESET;
	if (xfer(m, &rst, NULL, 1) != 0) {
		return CT_INIT_SPI_HAL;
	}
	HAL_Delay(10);
	if (rd1(m, REG_CANSTAT, &m->canstat_reset) != 0 || rd1(m, REG_CANCTRL, &m->canctrl_reset) != 0) {
		return CT_INIT_SPI_HAL;
	}

	/* 2. write/read patterns in CNF1 (plain R/W register in config mode) */
	int bad = 0;
	for (int k = 0; k < 4; k++) {
		m->pat_wr[k] = pat[k];
		wr1(m, REG_CNF1, pat[k]);
		rd1(m, REG_CNF1, &m->pat_rd[k]);
		bad |= (m->pat_rd[k] != pat[k]);
	}
	if (m->spi_err) {
		return CT_INIT_SPI_HAL;
	}
	if (m->canstat_reset == 0xFF && m->canctrl_reset == 0xFF) {
		return CT_INIT_MISO_HIGH;
	}
	if (m->canstat_reset == 0x00 && m->canctrl_reset == 0x00 && m->pat_rd[0] == 0x00) {
		return CT_INIT_MISO_LOW;
	}
	if ((m->canstat_reset & MODE_MASK) != MODE_CONFIG || m->canctrl_reset != 0x87) {
		return CT_INIT_BAD_RESET;
	}
	if (bad) {
		return CT_INIT_WRITE_BAD;
	}

	/* 3. bit timing, burst write + burst read back (register order CNF3, CNF2, CNF1) */
	uint8_t c1, c2, c3;
	timing(&c1, &c2, &c3);
	m->cnf_wr[0] = c3;
	m->cnf_wr[1] = c2;
	m->cnf_wr[2] = c1;
	wr(m, REG_CNF3, m->cnf_wr, 3);
	rd(m, REG_CNF3, m->cnf_rd, 3);
	if (memcmp(m->cnf_wr, m->cnf_rd, 3) != 0) {
		return CT_INIT_WRITE_BAD;
	}

	/* RX: both buffers accept everything, RXB0 rolls over into RXB1 */
	wr1(m, REG_RXB0CTRL, 0x64);
	wr1(m, REG_RXB1CTRL, 0x60);
	wr1(m, REG_CANINTE, 0x00);
	wr1(m, REG_CANINTF, 0x00);
	wr1(m, REG_EFLG, 0x00);

	/* 4. internal loopback: proves oscillator + controller without any bus */
	if (set_mode(m, MODE_LOOPBACK, 0) != 0) {
		return CT_INIT_MCP_LOOPBACK;   /* mode change needs the oscillator */
	}
	CtFrame lt = {.id = 0x7AB, .ext = 0, .dlc = 8, .data = {0x11, 0x22, 0x33, 0x44, 0xA5, 0x5A, 0x00, 0xFF}};
	CtFrame lr;
	load_txb0(m, &lt);
	uint8_t rts = CMD_RTS_TXB0;
	xfer(m, &rts, NULL, 1);
	uint32_t t0 = HAL_GetTick();
	uint8_t intf = 0;
	while (HAL_GetTick() - t0 < 10) {
		if (rd1(m, REG_CANINTF, &intf) == 0 && (intf & INTF_RX0IF)) {
			break;
		}
	}
	if (intf & INTF_RX0IF) {
		read_rxb(m, CMD_READ_RXB0, &lr);
		m->loop_ok = (lr.id == lt.id && lr.ext == 0 && lr.dlc == 8 && memcmp(lr.data, lt.data, 8) == 0);
	}
	if (!m->loop_ok) {
		set_mode(m, MODE_CONFIG, 0);
		return CT_INIT_MCP_LOOPBACK;
	}

	/* 5. normal mode, one-shot */
	set_mode(m, MODE_CONFIG, 0);
	wr1(m, REG_CANINTF, 0x00);
	wr1(m, REG_EFLG, 0x00);
	if (set_mode(m, MODE_NORMAL, CANCTRL_OSM) != 0) {
		return CT_INIT_MCP_MODE;
	}
	m->ok = 1;
	return CT_INIT_OK;
}

int ct_mcp_send(CtMcp *m, const CtFrame *f, ct_idle_fn idle)
{
	uint8_t ctrl = 0;

	if (load_txb0(m, f) != 0) {
		return CT_TX_DRVERR;
	}
	uint8_t rts = CMD_RTS_TXB0;
	if (xfer(m, &rts, NULL, 1) != 0) {
		return CT_TX_DRVERR;
	}

	uint32_t t0 = HAL_GetTick();
	for (;;) {
		if (rd1(m, REG_TXB0CTRL, &ctrl) != 0) {
			return CT_TX_DRVERR;
		}
		if (!(ctrl & TXB_TXREQ)) {
			break;
		}
		if (HAL_GetTick() - t0 > 5) {
			/* abort and give up: bus stuck dominant, or the chip is not clocked */
			bitmod(m, REG_CANCTRL, CANCTRL_ABAT, CANCTRL_ABAT);
			HAL_Delay(1);
			bitmod(m, REG_CANCTRL, CANCTRL_ABAT, 0);
			m->last_txbctrl = ctrl;
			return CT_TX_TIMEOUT;
		}
		if (idle) {
			idle();
		}
	}
	m->last_txbctrl = ctrl;
	if (ctrl & TXB_TXERR) {
		m->tx_txerr++;
	}
	if (ctrl & TXB_MLOA) {
		m->tx_mloa++;
	}
	return (ctrl & (TXB_ABTF | TXB_TXERR | TXB_MLOA)) ? CT_TX_NACK : CT_TX_OK;
}

int ct_mcp_recv(CtMcp *m, CtFrame *f)
{
	uint8_t tx[2] = {CMD_RX_STATUS, 0}, rx[2];

	if (xfer(m, tx, rx, 2) != 0) {
		return -1;
	}
	if (rx[1] & 0x40) {
		return read_rxb(m, CMD_READ_RXB0, f) == 0 ? 1 : -1;
	}
	if (rx[1] & 0x80) {
		return read_rxb(m, CMD_READ_RXB1, f) == 0 ? 1 : -1;
	}
	return 0;
}

void ct_mcp_counters(CtMcp *m)
{
	uint8_t v[2], e, intf;

	if (rd(m, REG_TEC, v, 2) == 0) {
		m->tec = v[0];
		m->rec = v[1];
	}
	if (rd1(m, REG_EFLG, &e) == 0) {
		m->eflg = e;
		if (e & (EFLG_RX0OVR | EFLG_RX1OVR)) {
			m->rx_ovf++;
			bitmod(m, REG_EFLG, EFLG_RX0OVR | EFLG_RX1OVR, 0);
		}
	}
	if (rd1(m, REG_CANINTF, &intf) == 0 && (intf & (INTF_MERRF | INTF_ERRIF))) {
		if (intf & INTF_MERRF) {
			m->merr++;
		}
		bitmod(m, REG_CANINTF, INTF_MERRF | INTF_ERRIF, 0);
	}
}
