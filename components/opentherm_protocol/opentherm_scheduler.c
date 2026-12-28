#include "opentherm_scheduler.h"
#include <string.h>

static uint64_t add_ms(uint64_t now, uint32_t delay)
{
    return UINT64_MAX - now < delay ? UINT64_MAX : now + delay;
}

void ot_scheduler_init(ot_scheduler_t *s, ot_poll_entry_t *entries,
                       size_t count, uint16_t heartbeat_data, bool immergas_fix)
{
    if (!s) return;
    memset(s, 0, sizeof(*s));
    s->entries = entries;
    s->entry_count = entries ? count : 0;
    s->heartbeat_data = heartbeat_data & 0xff00u;
    s->immergas_fix = immergas_fix;
    for (size_t i = 0; i < s->entry_count; ++i) entries[i].next_due_ms = 0;
}

bool ot_scheduler_enqueue(ot_scheduler_t *s, ot_message_type_t type,
                          unsigned int id, unsigned int data, uint32_t cookie)
{
    uint32_t frame;
    if (!s || s->queue_count == OT_COMMAND_QUEUE_CAPACITY ||
        !ot_build_request(type, id, data, &frame)) return false;
    size_t tail = (s->queue_head + s->queue_count) % OT_COMMAND_QUEUE_CAPACITY;
    s->queue[tail] = (ot_scheduled_request_t){
        .frame = frame, .cookie = cookie, .poll_index = 0,
        .is_poll = false, .is_heartbeat = false
    };
    ++s->queue_count;
    return true;
}

bool ot_scheduler_enqueue_status(ot_scheduler_t *s, unsigned int bit,
                                 bool value, uint32_t cookie)
{
    if (!s || bit > 7 || s->queue_count == OT_COMMAND_QUEUE_CAPACITY) return false;
    size_t tail = (s->queue_head + s->queue_count) % OT_COMMAND_QUEUE_CAPACITY;
    s->queue[tail] = (ot_scheduled_request_t){
        .cookie = cookie, .is_status_update = true,
        .status_bit = (uint8_t)bit, .status_value = value
    };
    ++s->queue_count;
    return true;
}

bool ot_scheduler_enqueue_fault_query(ot_scheduler_t *s)
{
    uint32_t frame;
    if (!s || s->queue_count == OT_COMMAND_QUEUE_CAPACITY ||
        !ot_build_request(OT_READ_DATA, 5, 0, &frame)) return false;
    size_t tail = (s->queue_head + s->queue_count) % OT_COMMAND_QUEUE_CAPACITY;
    s->queue[tail] = (ot_scheduled_request_t){
        .frame = frame, .is_fault_query = true
    };
    ++s->queue_count;
    return true;
}

bool ot_scheduler_next(ot_scheduler_t *s, uint64_t now_ms,
                       ot_scheduled_request_t *request)
{
    if (!s || !request || s->in_flight || now_ms < s->earliest_ms ||
        (s->started && now_ms < s->last_start_ms)) return false;
    size_t due = s->entry_count;
    for (size_t i = 0; i < s->entry_count; ++i) {
        size_t index = (s->next_entry + i) % s->entry_count;
        if (s->entries[index].enabled && s->entries[index].interval_ms &&
            now_ms >= s->entries[index].next_due_ms) {
            due = index;
            break;
        }
    }

    ot_scheduled_request_t next = {0};
    if (s->queue_count && (due == s->entry_count || !s->prefer_poll)) {
        next = s->queue[s->queue_head];
        s->queue_head = (s->queue_head + 1) % OT_COMMAND_QUEUE_CAPACITY;
        --s->queue_count;
        if (next.is_fault_query) {
            s->prefer_poll = true;
        } else if (next.is_status_update) {
            if (next.status_bit == 7) {
                s->immergas_fix = next.status_value;
            } else {
                uint16_t mask = (uint16_t)(1u << (next.status_bit + 8));
                if (next.status_value) s->heartbeat_data |= mask;
                else s->heartbeat_data &= (uint16_t)~mask;
            }
            uint16_t data = (uint16_t)(s->heartbeat_data | (s->immergas_fix ? 0xcau : 0u));
            if (!ot_build_request(OT_READ_DATA, 0, data, &next.frame)) return false;
        }
        s->prefer_poll = true;
    } else if (due != s->entry_count) {
        ot_poll_entry_t *entry = &s->entries[due];
        uint16_t data = entry->id == 0 ?
            (uint16_t)(s->heartbeat_data | (s->immergas_fix ? 0xcau : 0u)) : entry->data;
        if (entry->write && entry->id == 0) return false;
        if (!ot_build_request(entry->write ? OT_WRITE_DATA : OT_READ_DATA, entry->id, data, &next.frame))
            return false;
        next.poll_index = due;
        next.is_poll = true;
        s->next_entry = (due + 1) % s->entry_count;
        s->prefer_poll = false;
    } else if (!s->started || now_ms - s->last_start_ms >= 900) {
        uint16_t data = (uint16_t)(s->heartbeat_data | (s->immergas_fix ? 0xcau : 0u));
        if (!ot_build_request(OT_READ_DATA, 0, data, &next.frame))
            return false;
        next.is_heartbeat = true;
    } else {
        return false;
    }
    if (((next.frame >> 28) & 7u) == OT_READ_DATA &&
        ((next.frame >> 16) & 0xffu) == 0)
        s->heartbeat_data = (uint16_t)(next.frame & 0xff00u);
    s->active = next;
    s->in_flight = true;
    s->started = true;
    s->last_start_ms = now_ms;
    *request = next;
    return true;
}

bool ot_scheduler_finish(ot_scheduler_t *s, uint64_t now_ms)
{
    if (!s || !s->in_flight || now_ms < s->last_start_ms) return false;
    if (s->active.is_poll) {
        ot_poll_entry_t *entry = &s->entries[s->active.poll_index];
        entry->next_due_ms = add_ms(now_ms, entry->interval_ms);
    }
    s->earliest_ms = add_ms(now_ms, 100);
    s->in_flight = false;
    return true;
}
