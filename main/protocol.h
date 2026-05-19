#pragma once

#include <stdint.h>
#include <stdbool.h>

/*
 * --- ADC data frame (4 bytes) ---
 *   [0xAA] [adc_h] [adc_l] [xor]
 */
#define PROTO_SYNC_DATA  0xAA
#define PROTO_DATA_SIZE  4

/*
 * --- Time mark frame (5 bytes, no timestamp - PC stamps with cv2) ---
 *   [0xBB] [type] [adc_h] [adc_l] [xor]
 *   type = 0x01 rising (dark->bright), 0x02 falling (bright->dark)
 */
#define PROTO_SYNC_MARK  0xBB
#define PROTO_MARK_SIZE  5
#define MARK_RISING      0x01
#define MARK_FALLING     0x02

/*
 * --- Threshold command PC->ESP32 (4 bytes, single threshold) ---
 *   [0xCC] [thresh_h] [thresh_l] [xor]
 *   12-bit value: thresh_h = val >> 8, thresh_l = val & 0xFF
 */
#define PROTO_SYNC_CMD   0xCC
#define PROTO_CMD_SIZE   4

/* ----- Data frame ----- */

static inline void proto_build_data(uint8_t *f, uint16_t adc)
{
    f[0] = PROTO_SYNC_DATA;
    f[1] = (uint8_t)(adc >> 4);
    f[2] = (uint8_t)((adc & 0x0F) << 4);
    f[3] = f[0] ^ f[1] ^ f[2];
}

/* ----- Time mark (ESP32 -> PC, no timestamp) ----- */

typedef struct {
    uint8_t  type;     /* MARK_RISING or MARK_FALLING */
    uint16_t adc_val;
} time_mark_t;

static inline void proto_build_mark(uint8_t *f, const time_mark_t *m)
{
    f[0] = PROTO_SYNC_MARK;
    f[1] = m->type;
    f[2] = (uint8_t)(m->adc_val >> 4);
    f[3] = (uint8_t)((m->adc_val & 0x0F) << 4);
    f[4] = f[0] ^ f[1] ^ f[2] ^ f[3];
}

/*
 * --- ACK frame ESP32->PC (4 bytes, echoes received threshold) ---
 *   [0xDD] [thresh_h] [thresh_l] [xor]
 */
#define PROTO_SYNC_ACK   0xDD
#define PROTO_ACK_SIZE   4

static inline void proto_build_ack(uint8_t *f, uint16_t thresh)
{
    f[0] = PROTO_SYNC_ACK;
    f[1] = (uint8_t)(thresh >> 8);
    f[2] = (uint8_t)(thresh & 0xFF);
    f[3] = f[0] ^ f[1] ^ f[2];
}

/* ----- Threshold command (PC -> ESP32, single value) ----- */

static inline void proto_build_cmd(uint8_t *f, uint16_t thresh)
{
    f[0] = PROTO_SYNC_CMD;
    f[1] = (uint8_t)(thresh >> 8);
    f[2] = (uint8_t)(thresh & 0xFF);
    f[3] = f[0] ^ f[1] ^ f[2];
}

static inline bool proto_parse_cmd(const uint8_t *f, uint16_t *thresh)
{
    if (f[0] != PROTO_SYNC_CMD)
        return false;
    if (f[3] != (f[0] ^ f[1] ^ f[2]))
        return false;
    *thresh = ((uint16_t)f[1] << 8) | f[2];
    return true;
}
