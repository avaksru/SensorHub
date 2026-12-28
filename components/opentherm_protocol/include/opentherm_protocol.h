#ifndef OPENTHERM_PROTOCOL_H
#define OPENTHERM_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    OT_READ_DATA = 0,
    OT_WRITE_DATA = 1,
    OT_INVALID_DATA = 2,
    OT_READ_ACK = 4,
    OT_WRITE_ACK = 5,
    OT_DATA_INVALID = 6,
    OT_UNKNOWN_DATA_ID = 7
} ot_message_type_t;

typedef struct {
    ot_message_type_t type;
    uint8_t id;
    uint16_t data;
    uint32_t raw;
} ot_frame_t;

typedef enum {
    OT_REPLY_READ_ACK,
    OT_REPLY_WRITE_ACK,
    OT_REPLY_DATA_INVALID,
    OT_REPLY_UNKNOWN_ID,
    OT_REPLY_BAD_REQUEST,
    OT_REPLY_BAD_PARITY,
    OT_REPLY_WRONG_ID,
    OT_REPLY_WRONG_TYPE
} ot_reply_status_t;

bool ot_build_request(ot_message_type_t type, unsigned int id,
                      unsigned int data, uint32_t *frame);
bool ot_decode_frame(uint32_t raw, ot_frame_t *frame);
ot_reply_status_t ot_match_reply(uint32_t request, uint32_t response,
                                 ot_frame_t *decoded);

double ot_decode_f88(uint16_t data);
bool ot_encode_f88(double value, uint16_t *data);

/* Levels are expressed at the input/output of the external OpenTherm interface. */
#define OT_FRAME_HALF_BITS 68
typedef struct {
    uint32_t duration_us;
    bool level;
} ot_pulse_t;

void ot_encode_manchester(uint32_t frame, bool idle_level,
                          bool levels[OT_FRAME_HALF_BITS]);
bool ot_decode_manchester(const ot_pulse_t *pulses, size_t count,
                          bool idle_level, uint32_t *frame);

#ifdef __cplusplus
}
#endif

#endif
