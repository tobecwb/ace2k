// The reports off at a link loss (link_quiet.h).
#include "core/link_quiet.h"

bool ace2k_link_quiet_register(struct ace2k_link_quiet *q, struct ace2k_report *r,
                               volatile bool *due)
{
    for (uint8_t i = 0; i < q->count; i++) {
        if (q->report[i] == r) {
            return true;
        }
    }
    if (q->count >= ACE2K_LINK_QUIET_SLOTS) {
        return false;
    }
    q->report[q->count] = r;
    q->due[q->count] = due;
    q->count++;
    return true;
}

void ace2k_link_quiet_update(struct ace2k_link_quiet *q, bool link_ok, uint32_t now_ms)
{
    if (!q->was_ok && link_ok) {
        q->up_ms = now_ms; /* the hold starts */
    }
    if (q->was_ok && !link_ok) {
        for (uint8_t i = 0; i < q->count; i++) {
            if (q->report[i]->rest_ms != 0U) {
                q->owed = true;
            }
            q->report[i]->rest_ms = 0U;
            *q->due[i] = false;
        }
        q->sent = false; /* a new loss: the next link-up sends when its hold ends */
    }
    q->was_ok = link_ok;
}

bool ace2k_link_quiet_owed(const struct ace2k_link_quiet *q, uint32_t now_ms)
{
    if (!q->owed || !q->was_ok || !ace2k_time_after(now_ms, q->up_ms + ACE2K_LINK_QUIET_HOLD_MS)) {
        return false;
    }
    return (bool)(!q->sent || ace2k_time_after(now_ms, q->sent_ms + ACE2K_LINK_QUIET_REPEAT_MS));
}

void ace2k_link_quiet_sent(struct ace2k_link_quiet *q, uint32_t now_ms)
{
    q->sent = true;
    q->sent_ms = now_ms;
}

void ace2k_link_quiet_ack(struct ace2k_link_quiet *q)
{
    q->owed = false;
    q->sent = false;
}
