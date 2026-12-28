#include "opentherm_protocol.h"

static bool even_parity(uint32_t value)
{
    value ^= value >> 16;
    value ^= value >> 8;
    value ^= value >> 4;
    value ^= value >> 2;
    value ^= value >> 1;
    return (value & 1u) == 0;
}

bool ot_build_request(ot_message_type_t type, unsigned int id,
                      unsigned int data, uint32_t *frame)
{
    if (!frame || id > UINT8_MAX || data > UINT16_MAX ||
        (type != OT_READ_DATA && type != OT_WRITE_DATA && type != OT_INVALID_DATA)) {
        return false;
    }

    uint32_t value = ((uint32_t)type << 28) | ((uint32_t)id << 16) | data;
    if (!even_parity(value)) value |= UINT32_C(0x80000000);
    *frame = value;
    return true;
}

bool ot_decode_frame(uint32_t raw, ot_frame_t *frame)
{
    if (!frame || !even_parity(raw)) return false;
    frame->type = (ot_message_type_t)((raw >> 28) & 7u);
    frame->id = (uint8_t)(raw >> 16);
    frame->data = (uint16_t)raw;
    frame->raw = raw;
    return true;
}

ot_reply_status_t ot_match_reply(uint32_t request, uint32_t response,
                                 ot_frame_t *decoded)
{
    ot_frame_t sent;
    ot_frame_t received;
    if (!ot_decode_frame(request, &sent) ||
        (sent.type != OT_READ_DATA && sent.type != OT_WRITE_DATA &&
         sent.type != OT_INVALID_DATA)) {
        return OT_REPLY_BAD_REQUEST;
    }
    if (!ot_decode_frame(response, &received)) return OT_REPLY_BAD_PARITY;
    if (decoded) *decoded = received;
    if (received.id != sent.id) return OT_REPLY_WRONG_ID;
    if (received.type == OT_DATA_INVALID) return OT_REPLY_DATA_INVALID;
    if (received.type == OT_UNKNOWN_DATA_ID) return OT_REPLY_UNKNOWN_ID;
    if (sent.type == OT_READ_DATA && received.type == OT_READ_ACK) return OT_REPLY_READ_ACK;
    if (sent.type == OT_WRITE_DATA && received.type == OT_WRITE_ACK) return OT_REPLY_WRITE_ACK;
    return OT_REPLY_WRONG_TYPE;
}

double ot_decode_f88(uint16_t data)
{
    int32_t signed_value = data < UINT16_C(0x8000) ? (int32_t)data : (int32_t)data - 65536;
    return (double)signed_value / 256.0;
}

bool ot_encode_f88(double value, uint16_t *data)
{
    if (!data || !(value >= -128.0 && value <= 32767.0 / 256.0)) return false;
    double scaled = value * 256.0;
    int32_t rounded = (int32_t)(scaled < 0 ? scaled - 0.5 : scaled + 0.5);
    *data = (uint16_t)rounded;
    return true;
}

void ot_encode_manchester(uint32_t frame, bool idle_level,
                          bool levels[OT_FRAME_HALF_BITS])
{
    if (!levels) return;
    for (unsigned int bit = 0; bit < 34; ++bit) {
        bool value = bit == 0 || bit == 33 ||
                     ((frame >> (32 - bit)) & 1u);
        levels[bit * 2] = value ? !idle_level : idle_level;
        levels[bit * 2 + 1] = !levels[bit * 2];
    }
}

bool ot_decode_manchester(const ot_pulse_t *pulses, size_t count,
                          bool idle_level, uint32_t *frame)
{
    if (!pulses || !count || !frame) return false;
    bool levels[OT_FRAME_HALF_BITS];
    size_t n = 0;
    for (size_t i = 0; i < count; ++i) {
        uint32_t duration = pulses[i].duration_us;
        unsigned int halves;
        if (n == OT_FRAME_HALF_BITS - 1 && pulses[i].level == idle_level &&
            duration >= 350) {
            halves = 1;
        } else if (duration >= 350 && duration <= 650) {
            halves = 1;
        } else if (duration >= 700 && duration <= 1300) {
            halves = 2;
        } else {
            return false;
        }
        if (i && pulses[i].level == pulses[i - 1].level) return false;
        if (n + halves > OT_FRAME_HALF_BITS) return false;
        while (halves--) levels[n++] = pulses[i].level;
    }
    /* Some RMT targets omit the final idle half-symbol. */
    if (n == OT_FRAME_HALF_BITS - 1) levels[n++] = idle_level;
    if (n != OT_FRAME_HALF_BITS) return false;
    uint32_t result = 0;
    for (unsigned int bit = 0; bit < 34; ++bit) {
        bool first = levels[bit * 2];
        bool second = levels[bit * 2 + 1];
        if (first == second) return false;
        bool value = first != idle_level;
        if ((bit == 0 || bit == 33) && !value) return false;
        if (bit > 0 && bit < 33) result = (result << 1) | value;
    }
    *frame = result;
    return true;
}
