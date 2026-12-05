/* ct_common.h - types shared by the MCP2515 backend, the FDCAN backend and the test logic. */
#ifndef CT_COMMON_H
#define CT_COMMON_H

#include "can_test_config.h"
#include <stdint.h>

typedef struct {
	uint32_t id;       /* 11-bit or 29-bit */
	uint8_t ext;       /* 1 = 29-bit ID */
	uint8_t dlc;       /* 0..8 */
	uint8_t data[8];
} CtFrame;

/* result of one transmission (one-shot: a frame is sent exactly once, no retries) */
enum {
	CT_TX_OK      = 0,   /* frame on the bus and ACKed by somebody                         */
	CT_TX_NACK    = 1,   /* transmission failed: no ACK / bit error / lost arbitration      */
	CT_TX_TIMEOUT = 2,   /* the controller never finished (bus stuck dominant, bus-off...)  */
	CT_TX_DRVERR  = 3,   /* SPI / HAL error before the frame reached the controller         */
};

/* init / self-test result of one path */
enum {
	CT_INIT_OK = 0,
	CT_INIT_DISABLED,
	/* MCP2515 */
	CT_INIT_SPI_HAL,       /* HAL_SPI_TransmitReceive failed (SPI not initialised / wrong handle) */
	CT_INIT_MISO_HIGH,     /* every read = 0xFF: chip not answering (power, CS, SO wire)            */
	CT_INIT_MISO_LOW,      /* every read = 0x00: SO shorted to GND / wrong pin / chip dead          */
	CT_INIT_BAD_RESET,     /* answers, but registers after reset are wrong (SPI mode / bits)        */
	CT_INIT_WRITE_BAD,     /* reads OK but writes corrupted (MOSI/SCK, 5 V module, SPI too fast)    */
	CT_INIT_MCP_LOOPBACK,  /* registers fine but no frame in internal loopback: crystal not running */
	CT_INIT_MCP_MODE,      /* cannot enter normal mode                                              */
	/* FDCAN */
	CT_INIT_FD_CLOCK,      /* kernel clock not usable for 1 Mbit/s (not a multiple of 1 MHz)        */
	CT_INIT_FD_HAL,        /* HAL_FDCAN_Init / ConfigGlobalFilter / Start failed                    */
	CT_INIT_FD_LOOPBACK,   /* own frame not received in internal loopback: controller/RAM config    */
	CT_INIT_COUNT
};

const char *ct_init_str(int code);

/* called while a backend busy-waits, so the other controllers' RX buffers are drained */
typedef void (*ct_idle_fn)(void);

/* microsecond-ish cycle counter (DWT) */
void ct_dwt_init(void);
uint32_t ct_cycles(void);
uint32_t ct_cycles_to_us(uint32_t cyc);

#endif
