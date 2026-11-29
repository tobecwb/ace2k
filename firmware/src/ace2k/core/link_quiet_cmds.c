// Binding of the reports off at a link loss (link_quiet.h, link_quiet_cmds.h). The tick wakes the
// task every 10 ms. The task reads the link and applies its edge with the tick masked, because
// the tick reads the report pairs in the timer interrupt. A query is handled by Klipper's command
// task, never inside this task's pass. So the link that this pass reads already counts the frame
// of any query handled before it: such a query ends the loss, and its report is never wiped.
// The notice is a report-like frame: one that did not fit stays owed for the next pass. It is
// sent 3 s after the link is back, then repeated every second until a report query acknowledges
// it (link_quiet.h). Every query registers its report here, so the registration is also the
// acknowledgement.
#include "core/link_quiet_cmds.h"
#include "core/link_quiet.h"
#include "ace2k_board/serial.h" // ace2k_link_ok
#include "ace2k_board/tick.h"   // ace2k_tick_register, ace2k_tick_now_ms
#include "ace2k_board/tx.h"     // ACE2K_SENDF
#include "board/irq.h"          // irq_save, irq_restore
#include "command.h"            // shutdown
#include "sched.h"              // DECL_INIT, DECL_TASK, sched_wake_task, sched_check_wake

static struct ace2k_link_quiet ace2k_link_quiet_instance;
static struct task_wake ace2k_link_quiet_wake;

// A full list is a programming error: a report the loss would not stop. Loud, as the tick
// registry is.
void ace2k_link_quiet_binding_register(struct ace2k_report *r, volatile bool *due)
{
    if (!ace2k_link_quiet_register(&ace2k_link_quiet_instance, r, due)) {
        shutdown("ace2k: link quiet slots exhausted");
    }
    ace2k_link_quiet_ack(&ace2k_link_quiet_instance); // the host asks again
}

static void tick(void *ctx, uint32_t now_ms)
{
    (void)ctx;
    (void)now_ms;
    sched_wake_task(&ace2k_link_quiet_wake);
}

// Klipper calls every DECL_TASK target by name from generated code, so it is not static.
void ace2k_link_quiet_binding_task(void)
{
    if (!sched_check_wake(&ace2k_link_quiet_wake)) {
        return;
    }
    uint32_t now = ace2k_tick_now_ms();
    irqstatus_t flag = irq_save();
    ace2k_link_quiet_update(&ace2k_link_quiet_instance, ace2k_link_ok(), now);
    irq_restore(flag);
    if (ace2k_link_quiet_owed(&ace2k_link_quiet_instance, now) &&
        ACE2K_SENDF("ace2k_reports_off")) {
        ace2k_link_quiet_sent(&ace2k_link_quiet_instance, now);
    }
}
DECL_TASK(ace2k_link_quiet_binding_task);

// Klipper calls every DECL_INIT target by name from generated code, so it is not static. A full
// registry is a programming error, and loud.
void ace2k_link_quiet_binding_init(void)
{
    if (ace2k_tick_register(tick, NULL) != 0) {
        shutdown("ace2k: tick slots exhausted");
    }
}
DECL_INIT(ace2k_link_quiet_binding_init);
