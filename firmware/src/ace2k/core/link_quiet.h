/* What: a unit without its host stops its periodic reports (not the shutdown's quiet, quiet.h,
 * which drops every frame), and says so 3 s after the host is back, every second until the host
 * asks again. A host that is gone reads nothing, so the reports only fill the line; a host that
 * comes back asks for them again when it hears the notice (ace2k_reports_off).
 * How: one struct ace2k_link_quiet, owned by the binding core/link_quiet_cmds.c, holds every
 * report the host has set. The query of a report registers it (ace2k_link_quiet_register), the
 * first one and every later one, which is a no-op. The binding's task hands ace2k_link_ok() to
 * ace2k_link_quiet_update() every tick. On its falling edge, every registered report gets period
 * 0 and its due flag cleared, and the notice is owed when one of them was on. The notice is due
 * once the link has been up again for ACE2K_LINK_QUIET_HOLD_MS (ace2k_link_quiet_owed): update
 * dates the rising edge. A report query inside that hold acknowledges the notice, and none goes
 * out; that is the restart's case, whose init commands carry the queries. A new loss inside the
 * hold still owes one notice, and the next link-up starts the hold again. It stays owed until the
 * host's next report query (ace2k_link_quiet_ack), because the wire acknowledges no frame of the
 * unit, and a notice lost to a collision on the half-duplex line would leave the host without
 * reports. So the binding sends it, and sends it again every ACE2K_LINK_QUIET_REPEAT_MS after one
 * went out (ace2k_link_quiet_sent), until a query arrives. A frame that did not fit is tried on
 * the next pass, without waiting. A query that arrives before the first notice left acknowledges
 * it too: the host already asks, and no notice goes out. Two losses before the host asked still
 * owe one notice; a loss after a notice went out makes the next link-up send when its hold ends.
 * Only the edge stops reports, never the state. A query handled while the link still reads down
 * sets its report, and the next passes leave it. A query that arrives before the task saw the
 * loss is a valid frame, so the link reads up again on that pass, and there is no edge at all.
 * The link starts down at boot (ace2k_board/serial.h), so the boot's first link-up owes nothing.
 * Events are not touched: they keep their own resend rules.
 * The tick reads the report pairs in the timer interrupt, so the caller of update masks
 * interrupts, as ace2k_report_query() does.
 * Depends on: <stdbool.h>, <stdint.h>, report.h, util.h. */
#ifndef ACE2K_LINK_QUIET_H
#define ACE2K_LINK_QUIET_H
#include <stdbool.h>
#include <stdint.h>
#include "core/report.h"
#include "core/util.h"

/* sensors, lane counters, lane motor, airflow, mains, dryer, dryer modes, env, feed,
 * feed-forward, rfid: 11 in the fullest image, one to spare. A twelfth binding fits; a thirteenth
 * fills the list, and the shutdown in the binding's registration is the guard. */
#define ACE2K_LINK_QUIET_SLOTS 12U

struct ace2k_link_quiet {
    struct ace2k_report *report[ACE2K_LINK_QUIET_SLOTS];
    volatile bool *due[ACE2K_LINK_QUIET_SLOTS];
    uint8_t count;
    bool was_ok;      /* the link at the last update; false at boot */
    bool owed;        /* a loss stopped a report, and no report query came since */
    bool sent;        /* a notice went out since the last loss */
    uint32_t sent_ms; /* when the last notice went out */
    uint32_t up_ms;   /* when the link came up last */
};

/* How long the link must have been up before the first notice. At a Klipper restart the first
 * valid frame is the identify; this unit's clock sync follows, and the init commands, which carry
 * the report queries, come only once every MCU has identified, seconds later. A notice in the clock
 * sync's window could collide with its clock queries on the half-duplex line. 3 s takes the notice
 * past this unit's identify and clock sync, so at a restart the init queries acknowledge it first
 * and none leaves. A host that only stalled gets its reports back 3 s later. */
#define ACE2K_LINK_QUIET_HOLD_MS 3000U

/* The period of the notice's repeat while the host has not asked again. */
#define ACE2K_LINK_QUIET_REPEAT_MS 1000U

/* Adds the report r and its due flag. A report already held is kept once. True when the report is
 * held, now or from before; false when every slot is taken, and the report is not held. A full
 * list is a programming error: the binding stops the unit on false. */
bool ace2k_link_quiet_register(struct ace2k_link_quiet *q, struct ace2k_report *r,
                               volatile bool *due);

/* One pass with the link as it reads at now_ms. The caller masks interrupts. */
void ace2k_link_quiet_update(struct ace2k_link_quiet *q, bool link_ok, uint32_t now_ms);

/* True when the notice is to be sent at now_ms: owed, the link up for ACE2K_LINK_QUIET_HOLD_MS,
 * and either none went out since the loss or ACE2K_LINK_QUIET_REPEAT_MS passed since the last one.
 * Wrap-safe. */
bool ace2k_link_quiet_owed(const struct ace2k_link_quiet *q, uint32_t now_ms);

/* A notice went out at now_ms: the next one is due a repeat later. */
void ace2k_link_quiet_sent(struct ace2k_link_quiet *q, uint32_t now_ms);

/* A report query arrived: the host asks again, so no notice is owed any more. The binding calls
 * it at every report query, under the query's mask. */
void ace2k_link_quiet_ack(struct ace2k_link_quiet *q);

#endif
