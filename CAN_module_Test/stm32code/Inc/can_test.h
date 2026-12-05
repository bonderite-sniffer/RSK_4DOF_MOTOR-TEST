/* can_test.h - MCP2515 + TJA1051 module test against a CANable running CANABLE/can_echo.py
 *
 * main.c (CubeMX), inside the USER CODE blocks:
 *     USER CODE BEGIN Includes :  #include "can_test.h"
 *     USER CODE BEGIN 2        :  can_test_init();
 *     USER CODE BEGIN 3        :  can_test_loop();        (inside while(1))
 *
 * Protocol (shared with can_echo.py - keep both in sync):
 *   request  STM -> CANable : std 0x100 | path<<4 | case     ext 0x01ABC000 | path<<4 | case
 *   response CANable -> STM : std  request + 0x400 (0x5xx)  ext  request | 0x10000000
 *                             same DLC, every data byte inverted (~b)
 *   beacon   CANable -> all : 0x7E0 [seq u16, valid requests seen from path0 u16, path1 u16, path2 u16]
 *                             0x7E1 [bad requests from path0 u16, path1 u16, path2 u16, 0, 0]
 *                             every 50 ms -> lets the STM test RX alone and know what the CANable saw.
 *   cases: 0..3 std DLC8 0x55/0xAA/0x00/0xFF, 4 std DLC0, 5 std DLC 1..8 counter,
 *          6 ext DLC8 seq+PRNG, 7 ext DLC8 walking bit
 */
#ifndef CAN_TEST_H
#define CAN_TEST_H

#include "ct_common.h"

#define CT_NUM_PATHS     3
#define CT_NUM_CASES     8

#define CT_REQ_STD_BASE  0x100u
#define CT_REQ_EXT_BASE  0x01ABC000u
#define CT_RESP_STD_ADD  0x400u
#define CT_RESP_EXT_BIT  0x10000000u
#define CT_BEACON_ID     0x7E0u
#define CT_BEACON2_ID    0x7E1u

typedef struct {
	uint32_t tx_req;       /* requests attempted                    */
	uint32_t tx_ack;       /* ACKed on the bus                      */
	uint32_t tx_nack;      /* failed on the bus (no ACK / error)     */
	uint32_t tx_timeout;   /* controller never finished              */
	uint32_t tx_drverr;    /* SPI / HAL error                        */
	uint32_t resp_ok;      /* correct echo in time                   */
	uint32_t resp_lost;    /* no echo within CT_RESP_TIMEOUT_MS      */
	uint32_t resp_late;    /* echo arrived after the timeout         */
	uint32_t resp_bad;     /* echo with wrong data / DLC             */
	uint32_t beacon_rx;    /* CANable beacons received (RX-only test) */
	uint32_t foreign_rx;   /* echoes meant for another path (shared bus) */
	uint32_t other_rx;     /* anything else                          */
} CtCounters;

typedef struct {
	const char *name;
	uint8_t enabled;
	int init_code;
	CtCounters c;          /* cumulative                              */
	CtCounters prev;       /* snapshot at the previous report         */
	uint16_t seq;
	uint8_t next_case;
	/* what the CANable reported in its beacon */
	uint8_t canable_valid;
	uint16_t canable_seen, canable_bad;
	uint16_t canable_seen_prev, canable_bad_prev;
	uint8_t canable_prev_valid;
	/* latency of correct echoes, us */
	uint32_t lat_min, lat_max, lat_sum, lat_n;
	/* outstanding request */
	uint8_t out_active;
	CtFrame out_expect;
	uint32_t out_t0_ms, out_t0_cyc;
	CtFrame late[4];
	uint8_t late_n, late_wr;
	const char *verdict;
} CtPath;

typedef struct {
	CtPath path[CT_NUM_PATHS];
	uint32_t loops;
	uint32_t reports;
	uint32_t t_start_ms;
} CanTest;

extern CanTest g_ct;     /* Live Expressions: g_ct.path[0..2], plus g_ct_mcp[0..1], g_ct_fd */

void can_test_init(void);
void can_test_loop(void);

/* the payload generator, identical in can_echo.py */
void ct_make_request(uint8_t path, uint8_t k, uint16_t seq, CtFrame *f);

#endif
