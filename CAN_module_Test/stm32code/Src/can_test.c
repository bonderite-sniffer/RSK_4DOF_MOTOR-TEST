/* can_test.c - MCP2515 + TJA1051 module test against a CANable running CANABLE/can_echo.py
 *
 * Every pass the STM sends ONE request on ONE path (round robin MCP1 -> MCP2 -> TJA), waits for
 * the echo, and counts what happened. Once per CT_REPORT_MS it prints a table + a verdict per
 * path on USB CDC (or UART). The same numbers are in g_ct / g_ct_mcp / g_ct_fd (Live Expressions).
 *
 * How a fault is located (per path, over the last report window):
 *   STM sends            CANable ACKs?   STM gets beacon?   echo back?     -> verdict
 *   init failed          -               -                  -              -> SPI / chip / crystal / FDCAN config
 *   yes                  no              no                 no             -> no bus at all
 *   yes                  no              yes                -              -> TX path broken (RX is fine)
 *   yes                  yes             no                 no             -> RX path broken (TX is fine)
 *   yes                  yes             yes                some lost      -> intermittent (timing/termination)
 *   yes                  yes             yes                all            -> OK
 * The beacon also carries how many valid requests the CANable saw from each path, so the STM
 * knows if its frames really arrived (and not just got ACKed by another node on a shared bus).
 */
#include "can_test.h"
#include "ct_mcp2515.h"
#include "ct_fdcan.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

#if CT_OUTPUT_USB_CDC
#include "usbd_cdc_if.h"
#endif

CanTest g_ct;
CtMcp g_ct_mcp[2];
#if CT_ENABLE_TJA
CtFd g_ct_fd;
#endif

enum { P_MCP1 = 0, P_MCP2 = 1, P_TJA = 2 };

static uint32_t s_last_tx_cyc;
static uint32_t s_last_cnt_ms, s_last_rep_ms;
static uint8_t s_rr;
static char s_verdict[CT_NUM_PATHS][160];

/* ================================================================ small helpers */
static const char *const k_init_str[CT_INIT_COUNT] = {
	[CT_INIT_OK]           = "OK",
	[CT_INIT_DISABLED]     = "DISABLED",
	[CT_INIT_SPI_HAL]      = "SPI_HAL_ERROR",
	[CT_INIT_MISO_HIGH]    = "MISO_HIGH(no answer)",
	[CT_INIT_MISO_LOW]     = "MISO_LOW",
	[CT_INIT_BAD_RESET]    = "BAD_RESET_STATE",
	[CT_INIT_WRITE_BAD]    = "SPI_WRITE_MISMATCH",
	[CT_INIT_MCP_LOOPBACK] = "LOOPBACK_FAIL(crystal)",
	[CT_INIT_MCP_MODE]     = "NORMAL_MODE_FAIL",
	[CT_INIT_FD_CLOCK]     = "FDCAN_CLOCK_BAD",
	[CT_INIT_FD_HAL]       = "FDCAN_HAL_ERROR",
	[CT_INIT_FD_LOOPBACK]  = "FDCAN_LOOPBACK_FAIL",
};

const char *ct_init_str(int code)
{
	return (code >= 0 && code < CT_INIT_COUNT && k_init_str[code]) ? k_init_str[code] : "?";
}

void ct_dwt_init(void)
{
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
#if (__CORTEX_M == 7U)
	DWT->LAR = 0xC5ACCE55;     /* unlock on Cortex-M7 */
#endif
	DWT->CYCCNT = 0;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t ct_cycles(void)
{
	return DWT->CYCCNT;
}

uint32_t ct_cycles_to_us(uint32_t cyc)
{
	uint32_t mhz = SystemCoreClock / 1000000u;
	return mhz ? cyc / mhz : 0;
}

/* ================================================================ payload (same as can_echo.py) */
void ct_make_request(uint8_t path, uint8_t k, uint16_t s, CtFrame *f)
{
	static const uint8_t fill[4] = {0x55, 0xAA, 0x00, 0xFF};

	memset(f, 0, sizeof(*f));
	f->ext = (k >= 6);
	f->id = (f->ext ? CT_REQ_EXT_BASE : CT_REQ_STD_BASE) | ((uint32_t)path << 4) | k;

	switch (k) {
	case 0: case 1: case 2: case 3:
		f->dlc = 8;
		memset(f->data, fill[k], 8);
		break;
	case 4:
		f->dlc = 0;
		break;
	case 5:
		f->dlc = (uint8_t)(1 + (s % 8));
		for (int i = 0; i < f->dlc; i++) {
			f->data[i] = (uint8_t)(s + i);
		}
		break;
	case 6: {
		uint32_t x = (uint32_t)s * 2654435761u + 1u;
		f->dlc = 8;
		f->data[0] = (uint8_t)s;
		f->data[1] = (uint8_t)(s >> 8);
		for (int i = 2; i < 8; i++) {
			x ^= x << 13;
			x ^= x >> 17;
			x ^= x << 5;
			f->data[i] = (uint8_t)x;
		}
		break;
	}
	default:   /* 7: walking bit */
		f->dlc = 8;
		for (int i = 0; i < 8; i++) {
			f->data[i] = (uint8_t)(1u << ((s + i) % 8));
		}
		break;
	}
}

static void make_expected(const CtFrame *req, CtFrame *e)
{
	*e = *req;
	e->id = req->ext ? (req->id | CT_RESP_EXT_BIT) : (req->id + CT_RESP_STD_ADD);
	for (int i = 0; i < 8; i++) {
		e->data[i] = (i < req->dlc) ? (uint8_t)~req->data[i] : 0;
	}
}

static int frame_eq(const CtFrame *a, const CtFrame *b)
{
	return a->id == b->id && a->ext == b->ext && a->dlc == b->dlc &&
	       memcmp(a->data, b->data, a->dlc) == 0;
}

/* response ID -> path, -1 if not a response */
static int resp_path(const CtFrame *f)
{
	if (!f->ext && (f->id & 0x700u) == (CT_REQ_STD_BASE + CT_RESP_STD_ADD)) {
		return (int)((f->id >> 4) & 0xF);
	}
	if (f->ext && (f->id & 0x1FFFFF00u) == (CT_REQ_EXT_BASE | CT_RESP_EXT_BIT)) {
		return (int)((f->id >> 4) & 0xF);
	}
	return -1;
}

static int is_request(const CtFrame *f)
{
	return (!f->ext && (f->id & 0x700u) == CT_REQ_STD_BASE) ||
	       (f->ext && (f->id & 0x1FFFFF00u) == CT_REQ_EXT_BASE);
}

static uint16_t u16le(const uint8_t *b)
{
	return (uint16_t)(b[0] | (b[1] << 8));
}

/* ================================================================ backend dispatch */
static int path_ready(uint8_t p)
{
	return g_ct.path[p].enabled && g_ct.path[p].init_code == CT_INIT_OK;
}

static int recv_on(uint8_t p, CtFrame *f)
{
	switch (p) {
	case P_MCP1: return ct_mcp_recv(&g_ct_mcp[0], f);
	case P_MCP2: return ct_mcp_recv(&g_ct_mcp[1], f);
#if CT_ENABLE_TJA
	case P_TJA:  return ct_fd_recv(&g_ct_fd, f);
#endif
	default:     return 0;
	}
}

static void idle_drain(void);

static int send_on(uint8_t p, const CtFrame *f)
{
	switch (p) {
	case P_MCP1: return ct_mcp_send(&g_ct_mcp[0], f, idle_drain);
	case P_MCP2: return ct_mcp_send(&g_ct_mcp[1], f, idle_drain);
#if CT_ENABLE_TJA
	case P_TJA:  return ct_fd_send(&g_ct_fd, f, idle_drain);
#endif
	default:     return CT_TX_DRVERR;
	}
}

/* ================================================================ RX handling */
static void handle_rx(uint8_t p, const CtFrame *f)
{
	CtPath *P = &g_ct.path[p];

	if (!f->ext && f->id == CT_BEACON_ID && f->dlc == 8) {
		P->c.beacon_rx++;
		P->canable_seen = u16le(&f->data[2 + 2 * p]);
		P->canable_valid = 1;
		return;
	}
	if (!f->ext && f->id == CT_BEACON2_ID && f->dlc == 8) {
		P->canable_bad = u16le(&f->data[2 * p]);
		return;
	}

	int rp = resp_path(f);
	if (rp >= 0) {
		if (rp != p) {
			P->c.foreign_rx++;       /* shared bus: echo for another path */
			return;
		}
		if (P->out_active && frame_eq(f, &P->out_expect)) {
			uint32_t us = ct_cycles_to_us(ct_cycles() - P->out_t0_cyc);
			P->out_active = 0;
			P->c.resp_ok++;
			P->lat_sum += us;
			P->lat_n++;
			if (us < P->lat_min) {
				P->lat_min = us;
			}
			if (us > P->lat_max) {
				P->lat_max = us;
			}
			return;
		}
		for (uint8_t i = 0; i < P->late_n; i++) {
			if (frame_eq(f, &P->late[i])) {
				P->c.resp_late++;
				P->late[i].dlc = 0xFF;   /* consume */
				return;
			}
		}
		P->c.resp_bad++;
		return;
	}
	if (is_request(f)) {
		P->c.foreign_rx++;           /* shared bus: request from another path */
		return;
	}
	P->c.other_rx++;
}

static void idle_drain(void)
{
	CtFrame f;

	for (uint8_t p = 0; p < CT_NUM_PATHS; p++) {
		if (!path_ready(p)) {
			continue;
		}
		for (int n = 0; n < 8 && recv_on(p, &f) == 1; n++) {
			handle_rx(p, &f);
		}
	}
#if CT_ENABLE_TJA
	if (path_ready(P_TJA)) {
		ct_fd_poll_status(&g_ct_fd);
	}
#endif
}

/* ================================================================ TX */
static void send_request(uint8_t p)
{
	CtPath *P = &g_ct.path[p];
	CtFrame req;
	uint8_t k = P->next_case;

	ct_make_request(p, k, P->seq, &req);
	make_expected(&req, &P->out_expect);
	P->out_active = 1;                  /* before sending: the echo may arrive during idle_drain */
	P->out_t0_ms = HAL_GetTick();
	P->out_t0_cyc = ct_cycles();
	P->c.tx_req++;

	int r = send_on(p, &req);
	switch (r) {
	case CT_TX_OK:      P->c.tx_ack++; break;
	case CT_TX_NACK:    P->c.tx_nack++; break;
	case CT_TX_TIMEOUT: P->c.tx_timeout++; break;
	default:            P->c.tx_drverr++; break;
	}
	if (r != CT_TX_OK) {
		P->out_active = 0;              /* nobody got it, no echo will come */
	}
	P->seq++;
	P->next_case = (uint8_t)((k + 1) % CT_NUM_CASES);
	s_last_tx_cyc = ct_cycles();
}

static void check_timeouts(void)
{
	uint32_t now = HAL_GetTick();

	for (uint8_t p = 0; p < CT_NUM_PATHS; p++) {
		CtPath *P = &g_ct.path[p];
		if (P->out_active && now - P->out_t0_ms > CT_RESP_TIMEOUT_MS) {
			P->out_active = 0;
			P->c.resp_lost++;
			P->late[P->late_wr] = P->out_expect;
			P->late_wr = (uint8_t)((P->late_wr + 1) % 4);
			if (P->late_n < 4) {
				P->late_n++;
			}
		}
	}
}

static int any_outstanding(void)
{
	for (uint8_t p = 0; p < CT_NUM_PATHS; p++) {
		if (g_ct.path[p].out_active) {
			return 1;
		}
	}
	return 0;
}

/* ================================================================ output */
static char s_out[2][3072];
static uint8_t s_out_sel;
static uint16_t s_out_len;

static void out_printf(const char *fmt, ...)
{
	va_list ap;
	size_t room = sizeof(s_out[0]) - s_out_len;

	if (room < 2) {
		return;
	}
	va_start(ap, fmt);
	int n = vsnprintf(&s_out[s_out_sel][s_out_len], room, fmt, ap);
	va_end(ap);
	if (n > 0) {
		s_out_len = (uint16_t)(s_out_len + ((size_t)n < room ? (size_t)n : room - 1));
	}
}

static void out_flush(void)
{
	if (s_out_len == 0) {
		return;
	}
#if CT_OUTPUT_USB_CDC
	/* asynchronous: alternate buffers so the one still in flight is never overwritten.
	 * If no terminal has the port open the transfer stays busy and the report is dropped. */
	if (CT_CDC_TRANSMIT((uint8_t *)s_out[s_out_sel], s_out_len) == USBD_OK) {
		s_out_sel ^= 1;
	}
#else
	HAL_UART_Transmit(CT_UART, (uint8_t *)s_out[s_out_sel], s_out_len, 500);
#endif
	s_out_len = 0;
}

/* ================================================================ verdict */
static void make_verdict(uint8_t p, const CtCounters *d, uint16_t dseen, uint8_t seen_known)
{
	CtPath *P = &g_ct.path[p];
	char *v = s_verdict[p];
	size_t n = sizeof(s_verdict[p]);
	uint8_t is_fd = (p == P_TJA);

	P->verdict = v;
	if (!P->enabled) {
		snprintf(v, n, "dinonaktifkan di can_test_config.h");
		return;
	}
	switch (P->init_code) {
	case CT_INIT_OK:
		break;
	case CT_INIT_SPI_HAL:
		snprintf(v, n, "GAGAL INIT: HAL SPI error -> SPI belum di-init / handle salah");
		return;
	case CT_INIT_MISO_HIGH:
		snprintf(v, n, "GAGAL INIT: MCP2515 tidak menjawab (0xFF) -> VCC/GND, CS, SO(MISO), SCK");
		return;
	case CT_INIT_MISO_LOW:
		snprintf(v, n, "GAGAL INIT: MISO selalu 0 -> SO short GND / pin salah / chip mati");
		return;
	case CT_INIT_BAD_RESET:
		snprintf(v, n, "GAGAL INIT: register reset salah -> mode SPI (CPOL/CPHA=0,0), data size 8 bit");
		return;
	case CT_INIT_WRITE_BAD:
		snprintf(v, n, "GAGAL INIT: tulis SPI korup -> MOSI(SI)/SCK, modul 5V vs 3.3V, SPI terlalu cepat");
		return;
	case CT_INIT_MCP_LOOPBACK:
		snprintf(v, n, "GAGAL INIT: loopback internal gagal -> kristal MCP2515 tidak jalan / solder");
		return;
	case CT_INIT_MCP_MODE:
		snprintf(v, n, "GAGAL INIT: tidak bisa masuk normal mode");
		return;
	case CT_INIT_FD_CLOCK:
		snprintf(v, n, "GAGAL INIT: clock FDCAN tidak kelipatan 1 MHz -> ubah kernel clock di CubeMX");
		return;
	case CT_INIT_FD_HAL:
		snprintf(v, n, "GAGAL INIT: HAL_FDCAN Init/Start error -> cek handle/instance/message RAM offset");
		return;
	case CT_INIT_FD_LOOPBACK:
		snprintf(v, n, "GAGAL INIT: loopback internal FDCAN gagal -> clock FDCAN / message RAM");
		return;
	default:
		snprintf(v, n, "GAGAL INIT (%d)", P->init_code);
		return;
	}

	if (d->tx_req == 0) {
		snprintf(v, n, "idle");
		return;
	}
	if (d->tx_drverr == d->tx_req) {
		snprintf(v, n, "TX ERROR DRIVER: SPI/HAL gagal saat kirim");
		return;
	}

	uint8_t bus_off = 0;
	const char *fdhint = "";
#if CT_ENABLE_TJA
	if (is_fd) {
		bus_off = g_ct_fd.is_bus_off;
		if (g_ct_fd.last_tx_lec == 5) {
			fdhint = " [BIT0 error: TJA tidak menarik bus dominan -> TXD putus, pin S HIGH (silent), VCC 5V TJA tidak ada]";
		} else if (g_ct_fd.last_tx_lec == 3) {
			fdhint = " [ACK error: frame keluar benar tapi tidak ada yang ACK]";
		} else if (g_ct_fd.last_tx_lec == 4) {
			fdhint = " [BIT1 error: bus tertahan dominan -> short CANH/CANL]";
		}
		if (!g_ct_fd.rx_idle_high) {
			fdhint = " [RX pin LOW saat idle: TJA tanpa VCC / bus short / RX pin salah]";
		}
	}
#endif
	if (!is_fd && (g_ct_mcp[p].eflg & 0x20)) {
		bus_off = 1;
	}

	if (d->tx_ack == 0 && d->tx_timeout > 0) {
		snprintf(v, n, "TX MACET: bus dominan terus / controller tidak selesai kirim%s%s",
		         bus_off ? " (BUS-OFF)" : "", fdhint);
		return;
	}
	if (d->tx_ack == 0) {
		if (d->beacon_rx > 0) {
			snprintf(v, n, "TX GAGAL, RX OK: beacon CANable diterima tapi frame STM tidak di-ACK -> "
			         "jalur TX (TXD/TXCAN ke transceiver, transceiver TX, pin S/STBY)%s%s",
			         bus_off ? " BUS-OFF" : "", fdhint);
		} else {
			snprintf(v, n, "TIDAK ADA KOMUNIKASI: transceiver tanpa VCC / CANH-CANL putus/terbalik / "
			         "terminasi / bitrate beda / can_echo.py belum jalan%s", fdhint);
		}
		return;
	}
	/* frames leave and get ACKed */
	if (d->beacon_rx == 0 && d->resp_ok == 0) {
		snprintf(v, n, "RX GAGAL, TX OK: frame terkirim (di-ACK%s) tapi tidak ada yang diterima -> "
		         "jalur RX (RXD/RXCAN dari transceiver, transceiver RX)",
		         (seen_known && dseen > 0) ? ", CANable juga melihatnya" : "");
		return;
	}
	if (seen_known && dseen == 0) {
		snprintf(v, n, "ACK dari node lain, CANable TIDAK melihat frame jalur ini -> cek wiring ke CANable");
		return;
	}
	if (d->resp_ok == 0) {
		snprintf(v, n, "Echo tidak kembali walau beacon masuk -> can_echo.py tidak membalas?");
		return;
	}
	uint32_t bad = d->resp_lost + d->resp_bad + d->tx_nack + d->tx_timeout;
	if (bad > 0) {
		uint32_t pct10 = (bad * 1000u) / d->tx_req;
		snprintf(v, n, "INTERMITTEN: %lu.%lu%% gagal (nack %lu, lost %lu, bad %lu) -> terminasi 60R H-L, "
		         "kabel/GND, bit timing%s%s", (unsigned long)(pct10 / 10), (unsigned long)(pct10 % 10),
		         (unsigned long)d->tx_nack, (unsigned long)d->resp_lost, (unsigned long)d->resp_bad,
		         (!is_fd && CT_MCP_OSC_HZ == 8000000u) ? " (MCP 8 MHz @1M di luar spec!)" : "", fdhint);
		return;
	}
	snprintf(v, n, "OK");
}

/* ================================================================ report */
static void report(void)
{
	uint32_t t = (HAL_GetTick() - g_ct.t_start_ms) / 1000u;

	g_ct.reports++;
	out_printf("\r\n===== CAN module test  t=%lus  %lu bit/s  (window %lu ms) =====\r\n",
	           (unsigned long)t, (unsigned long)CT_BITRATE, (unsigned long)CT_REPORT_MS);

	/* init info (repeated, because USB is not enumerated yet when the self test runs) */
	for (uint8_t i = 0; i < 2; i++) {
		CtPath *P = &g_ct.path[i];
		if (!P->enabled) {
			continue;
		}
		CtMcp *m = &g_ct_mcp[i];
		out_printf("%-4s init %-22s CANSTAT=%02X CANCTRL=%02X CNF=%02X%02X%02X/%02X%02X%02X loop=%u osc=%luMHz\r\n",
		           P->name, ct_init_str(P->init_code), m->canstat_reset, m->canctrl_reset,
		           m->cnf_wr[0], m->cnf_wr[1], m->cnf_wr[2], m->cnf_rd[0], m->cnf_rd[1], m->cnf_rd[2],
		           m->loop_ok, (unsigned long)(CT_MCP_OSC_HZ / 1000000u));
	}
#if CT_ENABLE_TJA
	{
		CtPath *P = &g_ct.path[P_TJA];
		CtFd *d = &g_ct_fd;
		out_printf("%-4s init %-22s ker=%luHz presc=%lu tq=%lu seg1=%lu seg2=%lu sjw=%lu loop=%u RXidle=%s(%u%% low)\r\n",
		           P->name, ct_init_str(P->init_code), (unsigned long)d->ker_hz, (unsigned long)d->presc,
		           (unsigned long)d->tq, (unsigned long)d->seg1, (unsigned long)d->seg2,
		           (unsigned long)d->sjw, d->loop_ok, d->rx_idle_high ? "HIGH" : "LOW!", d->rx_idle_low_pct);
	}
#endif

	out_printf("path  txReq   ACK  NACK  tout | echoOK lost late  bad | beacon canSaw canBad | TEC REC | lat us min/avg/max\r\n");
	for (uint8_t p = 0; p < CT_NUM_PATHS; p++) {
		CtPath *P = &g_ct.path[p];
		CtCounters d;
		uint32_t *a = (uint32_t *)&P->c, *b = (uint32_t *)&P->prev, *o = (uint32_t *)&d;
		for (size_t i = 0; i < sizeof(CtCounters) / 4; i++) {
			o[i] = a[i] - b[i];
		}
		P->prev = P->c;

		uint16_t dseen = 0, dbad = 0;
		uint8_t seen_known = P->canable_valid && P->canable_prev_valid;
		if (seen_known) {
			dseen = (uint16_t)(P->canable_seen - P->canable_seen_prev);
			dbad = (uint16_t)(P->canable_bad - P->canable_bad_prev);
		}
		P->canable_seen_prev = P->canable_seen;
		P->canable_bad_prev = P->canable_bad;
		P->canable_prev_valid = P->canable_valid;

		make_verdict(p, &d, dseen, seen_known);
		if (!P->enabled) {
			continue;
		}

		uint8_t tec = 0, rec = 0;
		if (p < 2) {
			tec = g_ct_mcp[p].tec;
			rec = g_ct_mcp[p].rec;
		}
#if CT_ENABLE_TJA
		else {
			tec = g_ct_fd.tec;
			rec = g_ct_fd.rec;
		}
#endif
		char saw[8], sbad[8];
		if (seen_known) {
			snprintf(saw, sizeof(saw), "%u", dseen);
			snprintf(sbad, sizeof(sbad), "%u", dbad);
		} else {
			strcpy(saw, "?");
			strcpy(sbad, "?");
		}
		out_printf("%-4s %6lu %5lu %5lu %5lu | %6lu %4lu %4lu %4lu | %6lu %6s %6s | %3u %3u | %lu/%lu/%lu\r\n",
		           P->name, (unsigned long)d.tx_req, (unsigned long)d.tx_ack, (unsigned long)d.tx_nack,
		           (unsigned long)d.tx_timeout, (unsigned long)d.resp_ok, (unsigned long)d.resp_lost,
		           (unsigned long)d.resp_late, (unsigned long)d.resp_bad, (unsigned long)d.beacon_rx,
		           saw, sbad, tec, rec,
		           (unsigned long)(P->lat_n ? P->lat_min : 0),
		           (unsigned long)(P->lat_n ? P->lat_sum / P->lat_n : 0), (unsigned long)P->lat_max);
		P->lat_min = 0xFFFFFFFFu;
		P->lat_max = P->lat_sum = P->lat_n = 0;
	}

	/* controller details (cumulative) */
	for (uint8_t i = 0; i < 2; i++) {
		if (!path_ready(i)) {
			continue;
		}
		CtMcp *m = &g_ct_mcp[i];
		out_printf("%-4s EFLG=%02X%s TXERR=%lu MLOA=%lu MERR=%lu RXOVF=%lu SPIerr=%lu\r\n", g_ct.path[i].name,
		           m->eflg, (m->eflg & 0x20) ? "(BUS-OFF)" : (m->eflg & 0x18) ? "(ERR-PASSIVE)" : "",
		           (unsigned long)m->tx_txerr, (unsigned long)m->tx_mloa, (unsigned long)m->merr,
		           (unsigned long)m->rx_ovf, (unsigned long)m->spi_err);
	}
#if CT_ENABLE_TJA
	if (path_ready(P_TJA)) {
		CtFd *d = &g_ct_fd;
		out_printf("TJA  LEC stuff=%lu form=%lu ACK=%lu bit1=%lu bit0=%lu crc=%lu | busOff=%lu passive=%u rxLost=%lu\r\n",
		           (unsigned long)d->lec[1], (unsigned long)d->lec[2], (unsigned long)d->lec[3],
		           (unsigned long)d->lec[4], (unsigned long)d->lec[5], (unsigned long)d->lec[6],
		           (unsigned long)d->bus_off, d->err_passive, (unsigned long)d->rx_lost);
	}
#endif
	for (uint8_t p = 0; p < CT_NUM_PATHS; p++) {
		if (g_ct.path[p].enabled) {
			out_printf(">> %-4s: %s\r\n", g_ct.path[p].name, g_ct.path[p].verdict);
		}
	}
	out_flush();
}

/* ================================================================ public */
void can_test_init(void)
{
	static const char *const names[CT_NUM_PATHS] = {"MCP1", "MCP2", "TJA"};
	static const uint8_t en[CT_NUM_PATHS] = {CT_ENABLE_MCP1, CT_ENABLE_MCP2, CT_ENABLE_TJA};

	memset(&g_ct, 0, sizeof(g_ct));
	ct_dwt_init();
	for (uint8_t p = 0; p < CT_NUM_PATHS; p++) {
		g_ct.path[p].name = names[p];
		g_ct.path[p].enabled = en[p];
		g_ct.path[p].init_code = CT_INIT_DISABLED;
		g_ct.path[p].lat_min = 0xFFFFFFFFu;
		g_ct.path[p].verdict = "-";
	}

	/* deselect both MCP2515 before touching either SPI bus */
	HAL_GPIO_WritePin(CT_MCP1_CS_PORT, CT_MCP1_CS_PIN, GPIO_PIN_SET);
	HAL_GPIO_WritePin(CT_MCP2_CS_PORT, CT_MCP2_CS_PIN, GPIO_PIN_SET);

	if (CT_ENABLE_MCP1) {
		g_ct.path[P_MCP1].init_code = ct_mcp_init(&g_ct_mcp[0], CT_MCP1_SPI, CT_MCP1_CS_PORT, CT_MCP1_CS_PIN);
	}
	if (CT_ENABLE_MCP2) {
		g_ct.path[P_MCP2].init_code = ct_mcp_init(&g_ct_mcp[1], CT_MCP2_SPI, CT_MCP2_CS_PORT, CT_MCP2_CS_PIN);
	}
#if CT_ENABLE_TJA
	g_ct.path[P_TJA].init_code = ct_fd_init(&g_ct_fd, CT_TJA_FDCAN);
#endif

	g_ct.t_start_ms = HAL_GetTick();
	s_last_cnt_ms = s_last_rep_ms = g_ct.t_start_ms;
	s_last_tx_cyc = ct_cycles();
}

void can_test_loop(void)
{
	uint32_t now;

	g_ct.loops++;
	idle_drain();
	check_timeouts();

	/* next request: one at a time, round robin over the ready paths */
	if (!any_outstanding() && ct_cycles_to_us(ct_cycles() - s_last_tx_cyc) >= CT_GAP_US) {
		for (uint8_t i = 0; i < CT_NUM_PATHS; i++) {
			uint8_t p = (uint8_t)((s_rr + i) % CT_NUM_PATHS);
			if (path_ready(p)) {
				send_request(p);
				s_rr = (uint8_t)(p + 1);
				break;
			}
		}
	}

	now = HAL_GetTick();
	if (now - s_last_cnt_ms >= 100u) {
		s_last_cnt_ms = now;
		for (uint8_t i = 0; i < 2; i++) {
			if (path_ready(i)) {
				ct_mcp_counters(&g_ct_mcp[i]);
			}
		}
#if CT_ENABLE_TJA
		if (path_ready(P_TJA)) {
			ct_fd_counters(&g_ct_fd);
		}
#endif
	}
	if (now - s_last_rep_ms >= CT_REPORT_MS) {
		s_last_rep_ms = now;
		report();
	}
}
