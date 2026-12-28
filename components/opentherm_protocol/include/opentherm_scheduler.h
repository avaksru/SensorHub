#ifndef OPENTHERM_SCHEDULER_H
#define OPENTHERM_SCHEDULER_H

#include "opentherm_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OT_COMMAND_QUEUE_CAPACITY 16

typedef struct {
    uint8_t id;
    uint16_t data;
    uint32_t interval_ms;
    uint64_t next_due_ms;
    bool enabled;
    bool write;
} ot_poll_entry_t;

typedef struct {
    uint32_t frame;
    uint32_t cookie;
    size_t poll_index;
    bool is_poll;
    bool is_heartbeat;
    bool is_status_update;
    uint8_t status_bit;
    bool status_value;
    bool is_fault_query;
} ot_scheduled_request_t;

typedef struct {
    ot_poll_entry_t *entries;
    size_t entry_count;
    size_t next_entry;
    ot_scheduled_request_t queue[OT_COMMAND_QUEUE_CAPACITY];
    size_t queue_head;
    size_t queue_count;
    ot_scheduled_request_t active;
    uint64_t earliest_ms;
    uint64_t last_start_ms;
    uint16_t heartbeat_data;
    bool immergas_fix;
    bool in_flight;
    bool started;
    bool prefer_poll;
} ot_scheduler_t;

/* Access from multiple tasks must be serialized by the caller. */
void ot_scheduler_init(ot_scheduler_t *s, ot_poll_entry_t *entries,
                       size_t count, uint16_t heartbeat_data, bool immergas_fix);
bool ot_scheduler_enqueue(ot_scheduler_t *s, ot_message_type_t type,
                          unsigned int id, unsigned int data, uint32_t cookie);
bool ot_scheduler_enqueue_status(ot_scheduler_t *s, unsigned int bit,
                                 bool value, uint32_t cookie);
bool ot_scheduler_enqueue_fault_query(ot_scheduler_t *s);
bool ot_scheduler_next(ot_scheduler_t *s, uint64_t now_ms,
                       ot_scheduled_request_t *request);
bool ot_scheduler_finish(ot_scheduler_t *s, uint64_t now_ms);

#ifdef __cplusplus
}
#endif
#endif
