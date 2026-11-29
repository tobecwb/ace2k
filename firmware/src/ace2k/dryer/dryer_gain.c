/* What: the heater's rate, learned per unit. The response rule (dryer_protect.c) judges the rise
 * of each window against this rate times the duty that drove it. A unit with a stored rate judges
 * from the first full window. A unit without one only measures over the first GAIN_LEARN of
 * HEATING, then judges with the largest ratio it saw, with the margin, bounded by the floor and
 * the maximum of dryer_log.h. A clean cycle stores that rate in the log, once: HEATING reached the
 * drive target, ran GAIN_CLEAN more with no fault, and from that first reach on the sides never
 * drifted further apart than GAIN_SIDES. The gap of the warm-up before the reach does not count:
 * it is the heater ramping, and a blocked duct shows after the reach. A fault drops a candidate
 * not yet on the page, never a stored rate. Only the forget (or a reflash) clears a stored rate.
 * How: plain functions on struct ace2k_dryer, called from dryer.c (init, the entry into HEATING,
 * every HEATING tick, a fault), from dryer_protect.c (the windows), from dryer_log.c (a store of
 * the page) and from the command layer (the forget, the query). Integers only.
 * Depends on: dryer.h, dryer_internal.h. */
#include "dryer/dryer.h"
#include "core/util.h"
#include "dryer/dryer_internal.h"

#define GAIN_PCT 100

void ace2k_dryer_gain_init(struct ace2k_dryer *self)
{
    struct ace2k_dryer_gain *g = &self->gain;
    *g = (struct ace2k_dryer_gain){ 0 };
    g->rate_mc_s_per_pct = self->log->gain_mc_s_per_pct;
    g->source = g->rate_mc_s_per_pct != 0U ? ACE2K_DRYER_GAIN_STORED : ACE2K_DRYER_GAIN_NONE;
}

void ace2k_dryer_gain_begin(struct ace2k_dryer *self)
{
    struct ace2k_dryer_gain *g = &self->gain;
    bool pending = g->pending;
    uint32_t pending_gen = g->pending_gen;
    *g = (struct ace2k_dryer_gain){ 0 };
    g->pending = pending;
    g->pending_gen = pending_gen;
    if (self->log->gain_mc_s_per_pct != 0U) {
        g->rate_mc_s_per_pct = self->log->gain_mc_s_per_pct;
        g->source = ACE2K_DRYER_GAIN_STORED;
        return;
    }
    g->source = ACE2K_DRYER_GAIN_LEARNING;
    g->sides_ok = true;
}

void ace2k_dryer_gain_learn(struct ace2k_dryer *self, int32_t rise_mc, int32_t duty_pct_s)
{
    struct ace2k_dryer_gain *g = &self->gain;
    if (duty_pct_s < ACE2K_DRYER_GAIN_MIN_DUTY_PCT_S || rise_mc <= 0) {
        return; /* too little heat went in for the ratio to mean anything */
    }
    /* rise is a few tens of °C in m°C (heat's 85 °C fault bounds it) and duty is at least
     * MIN_DUTY: the ratio is under a thousand and every product fits int32_t. */
    int32_t num = rise_mc * ACE2K_DRYER_GAIN_MARGIN_PCT;
    int32_t den = duty_pct_s * GAIN_PCT;
    int32_t ratio = (num + den - 1) / den; /* rounded up, at least 1 */
    if (ratio > g->best_mc_s_per_pct) {
        g->best_mc_s_per_pct = (uint16_t)ratio;
    }
}

void ace2k_dryer_gain_finish(struct ace2k_dryer *self)
{
    struct ace2k_dryer_gain *g = &self->gain;
    g->source = ACE2K_DRYER_GAIN_LEARNED;
    if (g->best_mc_s_per_pct == 0U) {                             /* no window counted */
        g->rate_mc_s_per_pct = ACE2K_DRYER_GAIN_MAX_MC_S_PER_PCT; /* the maximum, unstored */
        return;
    }
    g->rate_mc_s_per_pct =
        (uint8_t)ace2k_clamp_i32((int32_t)g->best_mc_s_per_pct, ACE2K_DRYER_GAIN_FLOOR_MC_S_PER_PCT,
                                 ACE2K_DRYER_GAIN_MAX_MC_S_PER_PCT);
}

/* One full window of the response rule: the rate to judge it with, or 0 while the unit still
 * learns. since_ms is the time in HEATING; the learning ends at GAIN_LEARN. */
uint8_t ace2k_dryer_gain_window(struct ace2k_dryer *self, int32_t rise_mc, int32_t duty_pct_s,
                                uint32_t since_ms)
{
    const struct ace2k_dryer_gain *g = &self->gain;
    if (g->rate_mc_s_per_pct == 0U) {
        if (since_ms < ACE2K_DRYER_GAIN_LEARN_MS) {
            ace2k_dryer_gain_learn(self, rise_mc, duty_pct_s);
            return 0U;
        }
        ace2k_dryer_gain_finish(self);
    }
    return g->rate_mc_s_per_pct;
}

/* The first reach is followed from the entry into HEATING, learning included, and the sides from
 * that reach on. The store waits for the learned rate. */
void ace2k_dryer_gain_track(struct ace2k_dryer *self, const struct ace2k_dryer_inputs *in,
                            uint32_t now_ms)
{
    struct ace2k_dryer_gain *g = &self->gain;
    /* A rate in the log, stored or still pending, ends the tracking: the store happens once. A
     * rate at the maximum is the capped one: never stored. */
    if (g->rate_mc_s_per_pct == ACE2K_DRYER_GAIN_MAX_MC_S_PER_PCT ||
        self->log->gain_mc_s_per_pct != 0U) {
        return;
    }
    if (!g->reached && ace2k_dryer_hotter_mc(in) >= ace2k_dryer_drive_mc(self)) {
        g->reached = true;
        g->reached_ms = now_ms;
    }
    if (!g->reached) {
        return; /* the warm-up: its side gap does not count */
    }
    if (ace2k_abs_i32(in->ntc_left_mc - in->ntc_right_mc) > (uint32_t)ACE2K_DRYER_GAIN_SIDES_MC) {
        g->sides_ok = false; /* for good, this cycle */
    }
    if (g->source != ACE2K_DRYER_GAIN_LEARNED || !g->sides_ok ||
        ace2k_time_since(now_ms, g->reached_ms) < ACE2K_DRYER_GAIN_CLEAN_MS) {
        return;
    }
    self->log->gain_mc_s_per_pct = g->rate_mc_s_per_pct;
    ace2k_dryer_log_mark(self);
    g->pending = true;
    g->pending_gen = self->log_gen;
}

/* The page took generation: a candidate written into the log at that generation or before is on
 * the page. */
void ace2k_dryer_gain_stored(struct ace2k_dryer *self, uint32_t generation)
{
    struct ace2k_dryer_gain *g = &self->gain;
    if (g->pending && (int32_t)(generation - g->pending_gen) >= 0) {
        g->pending = false; /* the candidate rate is on the page */
        g->source = ACE2K_DRYER_GAIN_STORED;
    }
}

void ace2k_dryer_gain_fault(struct ace2k_dryer *self)
{
    struct ace2k_dryer_gain *g = &self->gain;
    if (!g->pending) {
        return;
    }
    self->log->gain_mc_s_per_pct = 0U;
    g->pending = false;
    if (g->source == ACE2K_DRYER_GAIN_STORED) {
        g->source = ACE2K_DRYER_GAIN_LEARNED; /* a new cycle took the unstored candidate */
    }
    ace2k_dryer_log_mark(self);
}

enum ace2k_dryer_refusal ace2k_dryer_gain_forget(struct ace2k_dryer *self)
{
    if (ace2k_dryer_running_state(self->state)) {
        return ACE2K_DRYER_BUSY;
    }
    struct ace2k_dryer_gain *g = &self->gain;
    bool held = (bool)(self->log->gain_mc_s_per_pct != 0U || g->pending);
    self->log->gain_mc_s_per_pct = 0U;
    g->pending = false;
    g->rate_mc_s_per_pct = 0U;
    g->source = ACE2K_DRYER_GAIN_NONE;
    if (held) {
        ace2k_dryer_log_mark(self); /* nothing held: no page write for nothing */
    }
    return ACE2K_DRYER_OK;
}

void ace2k_dryer_gain_get(const struct ace2k_dryer *self, uint16_t *gain, uint8_t *source)
{
    *gain = self->gain.rate_mc_s_per_pct;
    *source = self->gain.source;
}
