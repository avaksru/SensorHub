#include "opentherm_protocol.h"
#include "opentherm_scheduler.h"

static uint32_t response(unsigned int type, unsigned int id, unsigned int data)
{
    uint32_t raw = (type << 28) | (id << 16) | data;
    uint32_t bits = raw;
    unsigned int count = 0;
    while (bits) {
        count += bits & 1u;
        bits >>= 1;
    }
    return raw | ((count & 1u) << 31);
}

static int test_waveforms(void)
{
    bool levels[OT_FRAME_HALF_BITS];
    ot_pulse_t pulses[OT_FRAME_HALF_BITS];
    ot_encode_manchester(0x80000000u, true, levels);
    if (levels[0] || !levels[1] || levels[2] || !levels[3] ||
        !levels[4] || levels[5] || levels[66] || !levels[67]) return 24;
    for (unsigned int invert = 0; invert < 2; ++invert) {
        for (unsigned int id = 0; id <= 255; ++id) {
            uint32_t raw = response(OT_READ_ACK, id, id * 257u);
            uint32_t decoded = 0;
            size_t n = 0;
            ot_encode_manchester(raw, invert != 0, levels);
            for (size_t i = 0; i < OT_FRAME_HALF_BITS; ++i) {
                if (n && pulses[n - 1].level == levels[i])
                    pulses[n - 1].duration_us += 500;
                else {
                    pulses[n].level = levels[i];
                    pulses[n++].duration_us = 500;
                }
            }
            if (!ot_decode_manchester(pulses, n, invert != 0, &decoded) ||
                decoded != raw) return 20;
            pulses[n - 1].duration_us = 1500;
            if (!ot_decode_manchester(pulses, n, invert != 0, &decoded) ||
                decoded != raw) return 21;
            if (!ot_decode_manchester(pulses, n - 1, invert != 0, &decoded) ||
                decoded != raw) return 22;
            pulses[0].duration_us = 100;
            if (ot_decode_manchester(pulses, n, invert != 0, &decoded)) return 23;
        }
    }
    return 0;
}

static int test_scheduler(void)
{
    ot_poll_entry_t entries[2] = {
        { .id = 11, .data = 0x0100, .interval_ms = 1000, .enabled = true },
        { .id = 11, .data = 0x0200, .interval_ms = 1000, .enabled = true }
    };
    ot_scheduler_t scheduler;
    ot_scheduled_request_t request;
    ot_frame_t frame;
    ot_scheduler_init(&scheduler, entries, 2, 0x0300, false);
    if (!ot_scheduler_enqueue(&scheduler, OT_WRITE_DATA, 255, 0xbeef, 123)) return 30;
    if (!ot_scheduler_next(&scheduler, 0, &request) || request.cookie != 123 ||
        !ot_decode_frame(request.frame, &frame) || frame.id != 255 || frame.data != 0xbeef)
        return 31;
    if (ot_scheduler_next(&scheduler, 1, &request) ||
        !ot_scheduler_finish(&scheduler, 40) ||
        ot_scheduler_next(&scheduler, 139, &request)) return 32;
    if (!ot_scheduler_next(&scheduler, 140, &request) || !request.is_poll ||
        request.poll_index != 0 || !ot_decode_frame(request.frame, &frame) ||
        frame.id != 11 || frame.data != 0x0100) return 33;
    if (!ot_scheduler_finish(&scheduler, 180) ||
        !ot_scheduler_next(&scheduler, 280, &request) || request.poll_index != 1 ||
        !ot_decode_frame(request.frame, &frame) || frame.data != 0x0200) return 34;
    if (!ot_scheduler_finish(&scheduler, 320) ||
        ot_scheduler_next(&scheduler, 1179, &request) ||
        !ot_scheduler_next(&scheduler, 1180, &request) || request.poll_index != 0)
        return 35;
    if (!ot_scheduler_finish(&scheduler, 1200)) return 36;
    for (unsigned int i = 0; i < OT_COMMAND_QUEUE_CAPACITY; ++i)
        if (!ot_scheduler_enqueue(&scheduler, OT_READ_DATA, i, 0, i)) return 37;
    if (ot_scheduler_enqueue(&scheduler, OT_READ_DATA, 1, 0, 0) ||
        ot_scheduler_enqueue(&scheduler, OT_READ_DATA, 256, 0, 0)) return 38;
    ot_scheduler_init(&scheduler, NULL, 0, 0x0300, false);
    if (ot_scheduler_enqueue(&scheduler, OT_READ_DATA, 256, 0, 0) ||
        !ot_scheduler_enqueue(&scheduler, OT_READ_DATA, 0, 0x1200, 456) ||
        !ot_scheduler_next(&scheduler, 0, &request) || request.cookie != 456 ||
        !ot_scheduler_finish(&scheduler, 40)) return 40;
    if (!ot_scheduler_next(&scheduler, 900, &request) || !request.is_heartbeat ||
        !ot_decode_frame(request.frame, &frame) || frame.data != 0x1200) return 41;
    ot_poll_entry_t status = {
        .id = 0, .data = 0xff34, .interval_ms = 100, .enabled = true
    };
    ot_scheduler_init(&scheduler, &status, 1, 0x0300, false);
    if (!ot_scheduler_enqueue(&scheduler, OT_READ_DATA, 0, 0x1256, 789) ||
        !ot_scheduler_next(&scheduler, 0, &request) || request.cookie != 789 ||
        !ot_scheduler_finish(&scheduler, 0) ||
        !ot_scheduler_next(&scheduler, 100, &request) || !request.is_poll ||
        !ot_decode_frame(request.frame, &frame) || frame.data != 0x1200)
        return 43;
    ot_scheduler_init(&scheduler, &status, 1, 0x0300, true);
    if (!ot_scheduler_next(&scheduler, 0, &request) || !request.is_poll ||
        !ot_decode_frame(request.frame, &frame) || frame.data != 0x03ca)
        return 44;
    ot_scheduler_init(&scheduler, NULL, 0, 0x0300, true);
    if (!ot_scheduler_enqueue(&scheduler, OT_READ_DATA, 0, 0x1256, 789) ||
        !ot_scheduler_next(&scheduler, 0, &request) || request.cookie != 789 ||
        !ot_decode_frame(request.frame, &frame) || frame.data != 0x1256 ||
        !ot_scheduler_finish(&scheduler, 0) ||
        !ot_scheduler_next(&scheduler, 900, &request) || !request.is_heartbeat ||
        !ot_decode_frame(request.frame, &frame) || frame.data != 0x12ca)
        return 45;
    ot_scheduler_init(&scheduler, NULL, 0, 0x03ca, false);
    if (!ot_scheduler_next(&scheduler, 5000, &request) || !request.is_heartbeat ||
        !ot_decode_frame(request.frame, &frame) || frame.id != 0 || frame.data != 0x0300 ||
        !ot_scheduler_finish(&scheduler, 5040) ||
        ot_scheduler_next(&scheduler, 5899, &request) ||
        !ot_scheduler_next(&scheduler, 5900, &request) || !request.is_heartbeat)
        return 39;

    for (unsigned int flags = 0; flags < 128; ++flags) {
        for (unsigned int bit = 0; bit < 7; ++bit) {
            for (unsigned int value = 0; value < 2; ++value) {
                ot_scheduler_init(&scheduler, NULL, 0, (uint16_t)(flags << 8), false);
                if (!ot_scheduler_enqueue_status(&scheduler, bit, value != 0, 100) ||
                    !ot_scheduler_next(&scheduler, 0, &request) || request.cookie != 100 ||
                    !request.is_status_update || !ot_decode_frame(request.frame, &frame))
                    return 46;
                unsigned int expected = value ? (flags | (1u << bit)) : (flags & ~(1u << bit));
                if (frame.id != 0 || frame.data != (expected << 8)) return 47;
            }
        }
    }
    ot_scheduler_init(&scheduler, NULL, 0, 0x0300, false);
    if (!ot_scheduler_enqueue(&scheduler, OT_READ_DATA, 0, 0x1256, 1) ||
        !ot_scheduler_enqueue_status(&scheduler, 0, true, 2) ||
        !ot_scheduler_enqueue_status(&scheduler, 7, true, 3) ||
        !ot_scheduler_enqueue_status(&scheduler, 7, false, 4) ||
        ot_scheduler_enqueue_status(&scheduler, 8, true, 5))
        return 48;
    const uint16_t status_data[] = {0x1256, 0x1300, 0x13ca, 0x1300};
    for (unsigned int i = 0; i < 4; ++i) {
        uint64_t now = i * 100;
        if (!ot_scheduler_next(&scheduler, now, &request) || request.cookie != i + 1 ||
            !ot_decode_frame(request.frame, &frame) || frame.data != status_data[i] ||
            !ot_scheduler_finish(&scheduler, now)) return 49;
    }
    ot_scheduler_init(&scheduler, NULL, 0, 0x0300, false);
    for (unsigned int i = 0; i < OT_COMMAND_QUEUE_CAPACITY; ++i)
        if (!ot_scheduler_enqueue_status(&scheduler, 0, true, i)) return 50;
    if (ot_scheduler_enqueue_status(&scheduler, 0, false, 99) ||
        scheduler.heartbeat_data != 0x0300) return 51;

    ot_poll_entry_t write_entry = {
        .id = 1, .data = 0x1234, .interval_ms = 500, .enabled = true, .write = true
    };
    ot_scheduler_init(&scheduler, &write_entry, 1, 0x0300, false);
    if (!ot_scheduler_next(&scheduler, 0, &request) || !request.is_poll ||
        !ot_decode_frame(request.frame, &frame) || frame.type != OT_WRITE_DATA ||
        frame.id != 1 || frame.data != 0x1234 || !ot_scheduler_finish(&scheduler, 0))
        return 52;
    write_entry.data = 0xabcd;
    if (!ot_scheduler_next(&scheduler, 500, &request) || !request.is_poll ||
        !ot_decode_frame(request.frame, &frame) || frame.type != OT_WRITE_DATA ||
        frame.data != 0xabcd) return 53;
    write_entry.id = 0;
    ot_scheduler_init(&scheduler, &write_entry, 1, 0x0300, false);
    if (ot_scheduler_next(&scheduler, 0, &request)) return 54;

    ot_poll_entry_t many[300] = {0};
    for (size_t i = 0; i < 300; ++i) {
        many[i].id = (uint8_t)i;
        many[i].data = (uint16_t)i;
        many[i].interval_ms = 100000;
        many[i].enabled = true;
    }
    ot_scheduler_init(&scheduler, many, 300, 0, false);
    for (size_t i = 0; i < 300; ++i) {
        uint64_t now = i * 100;
        if (!ot_scheduler_next(&scheduler, now, &request) || !request.is_poll ||
            request.poll_index != i || !ot_decode_frame(request.frame, &frame) ||
            frame.id != (uint8_t)i || frame.data != ((uint8_t)i == 0 ? 0 : i) ||
            !ot_scheduler_finish(&scheduler, now)) return 42;
    }
    return 0;
}

int test_protocol(void)
{
    uint32_t req;
    uint16_t data;
    ot_frame_t frame;

    for (unsigned int id = 0; id <= 255; ++id) {
        if (!ot_build_request(OT_READ_DATA, id, 0x1234, &req)) return 1;
        if (!ot_decode_frame(req, &frame) || frame.id != id || frame.data != 0x1234) return 2;
        if (ot_match_reply(req, response(OT_READ_ACK, id, 0xabcd), &frame) != OT_REPLY_READ_ACK ||
            frame.data != 0xabcd) return 3;
    }
    if (ot_build_request(OT_READ_DATA, 256, 0, &req) ||
        ot_build_request(OT_READ_DATA, 1, 65536, &req) ||
        ot_build_request(OT_READ_ACK, 1, 0, &req) ||
        ot_build_request(OT_READ_DATA, 1, 0, 0)) return 4;
    if (!ot_build_request(OT_WRITE_DATA, 11, 0x0311, &req)) return 5;
    if (ot_match_reply(req, response(OT_WRITE_ACK, 11, 0x0312), &frame) != OT_REPLY_WRITE_ACK ||
        frame.data != 0x0312) return 6;
    if (ot_match_reply(req, response(OT_DATA_INVALID, 11, 0), 0) != OT_REPLY_DATA_INVALID ||
        ot_match_reply(req, response(OT_UNKNOWN_DATA_ID, 11, 0), 0) != OT_REPLY_UNKNOWN_ID ||
        ot_match_reply(req, response(OT_WRITE_ACK, 12, 0), 0) != OT_REPLY_WRONG_ID ||
        ot_match_reply(req, response(OT_READ_ACK, 11, 0), 0) != OT_REPLY_WRONG_TYPE ||
        ot_match_reply(req, response(OT_WRITE_ACK, 11, 0) ^ 1, 0) != OT_REPLY_BAD_PARITY)
        return 7;
    if (!ot_build_request(OT_INVALID_DATA, 1, 0, &req) ||
        ot_match_reply(req, response(OT_WRITE_ACK, 1, 0), 0) != OT_REPLY_WRONG_TYPE ||
        ot_match_reply(req, response(OT_DATA_INVALID, 1, 0), 0) != OT_REPLY_DATA_INVALID)
        return 8;
    if (ot_match_reply(req ^ 1, response(OT_DATA_INVALID, 1, 0), 0) != OT_REPLY_BAD_REQUEST ||
        ot_match_reply(req, response(OT_DATA_INVALID, 1, 0) ^ 0x03000000u, 0) != OT_REPLY_DATA_INVALID)
        return 11;
    if (!ot_encode_f88(-5.25, &data) || data != 0xfac0 ||
        ot_decode_f88(data) != -5.25 ||
        !ot_encode_f88(21.5, &data) || data != 0x1580 ||
        !ot_encode_f88(-128.0, &data) || data != 0x8000 ||
        !ot_encode_f88(32767.0 / 256.0, &data) || data != 0x7fff) return 9;
    if (ot_encode_f88(-128.01, &data) || ot_encode_f88(128.0, &data) ||
        ot_encode_f88(0.0, 0)) return 10;
    volatile double zero = 0.0;
    if (ot_encode_f88(zero / zero, &data) || ot_encode_f88(1.0 / zero, &data))
        return 12;
    int result = test_waveforms();
    return result ? result : test_scheduler();
}

#ifdef OT_TEST_MAIN
int main(void)
{
    return test_protocol();
}
#endif
