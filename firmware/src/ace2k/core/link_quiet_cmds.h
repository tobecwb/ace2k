/* What: the image's one struct ace2k_link_quiet (link_quiet.h), and how a report binding joins
 * it.
 * How: the query of a report calls ace2k_link_quiet_binding_register() with its report and due
 * flag: ace2k_report_query() for ten bindings, the dryer's query by hand for the eleventh. The
 * binding's task follows ace2k_link_ok() every tick. After a loss that stopped a report, it sends
 * ace2k_reports_off once the link has been back for 3 s, and again every second until a report
 * query comes. The registration is that query's acknowledgement. Task context.
 * Depends on: link_quiet.h, ace2k_board/serial.h, ace2k_board/tick.h, ace2k_board/tx.h (binding:
 * Klipper-side code). */
#ifndef ACE2K_LINK_QUIET_CMDS_H
#define ACE2K_LINK_QUIET_CMDS_H
#include <stdbool.h>
#include "core/report.h"

/* Adds the report to the ones a link loss stops, and acknowledges the notice: the host asks
 * again. Idempotent. A full list stops the unit (Klipper's shutdown). */
void ace2k_link_quiet_binding_register(struct ace2k_report *r, volatile bool *due);

#endif
