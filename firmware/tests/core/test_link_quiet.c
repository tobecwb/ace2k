#include "test.h"
#include "core/link_quiet.h"

/* A clock for the tests that do not look at the repeat or the hold: the link passes are at UP,
 * and NOW is past the hold after them. */
#define UP  0U
#define NOW 5000U

/* Three reports: two on, one off; a fourth never registered. */
struct ace2k_quiet_rig {
    struct ace2k_link_quiet q;
    struct ace2k_report r[4];
    volatile bool due[4];
};

static void rig_init(struct ace2k_quiet_rig *g)
{
    *g = (struct ace2k_quiet_rig){ 0 };
    ace2k_report_set(&g->r[0], 1000U, 0U, 0U);
    ace2k_report_set(&g->r[1], 100U, 0U, 10U);
    ace2k_report_set(&g->r[2], 0U, 0U, 20U);
    ace2k_report_set(&g->r[3], 1000U, 0U, 30U);
    for (unsigned i = 0; i < 4U; i++) {
        g->due[i] = true;
    }
    for (unsigned i = 0; i < 3U; i++) {
        ace2k_link_quiet_register(&g->q, &g->r[i], &g->due[i]);
    }
}

TEST(a_loss_turns_every_set_report_off)
{
    struct ace2k_quiet_rig g;
    rig_init(&g);
    ace2k_link_quiet_update(&g.q, true, UP);
    ASSERT_EQ(g.r[0].rest_ms, 1000U); /* the link coming up touches nothing */
    ASSERT_TRUE(g.due[0]);
    ace2k_link_quiet_update(&g.q, false, UP);
    for (unsigned i = 0; i < 3U; i++) {
        ASSERT_EQ(g.r[i].rest_ms, 0U);
        ASSERT_TRUE(!g.due[i]);
        ASSERT_TRUE(!ace2k_report_due(&g.r[i], 100000U));
    }
    ASSERT_EQ(g.r[3].rest_ms, 1000U); /* never registered: untouched */
    ASSERT_TRUE(g.due[3]);
}

TEST(the_first_link_up_owes_nothing)
{
    struct ace2k_quiet_rig g;
    rig_init(&g);
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, NOW));
    ace2k_link_quiet_update(&g.q, false, UP); /* the link starts down: no edge */
    ASSERT_EQ(g.r[0].rest_ms, 1000U);
    ace2k_link_quiet_update(&g.q, true, UP);
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, NOW));
    ASSERT_EQ(g.r[0].rest_ms, 1000U);
}

TEST(the_notice_is_owed_after_a_loss)
{
    struct ace2k_quiet_rig g;
    rig_init(&g);
    ace2k_link_quiet_update(&g.q, true, UP);
    ace2k_link_quiet_update(&g.q, false, UP);
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, NOW)); /* not while the link is down */
    ace2k_link_quiet_update(&g.q, false, UP);
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, NOW));
    ace2k_link_quiet_update(&g.q, true, UP);
    ASSERT_TRUE(ace2k_link_quiet_owed(&g.q, NOW));
    ace2k_link_quiet_update(&g.q, true, UP); /* not sent yet (no room): still owed */
    ASSERT_TRUE(ace2k_link_quiet_owed(&g.q, NOW));
    ace2k_link_quiet_sent(&g.q, NOW);
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, NOW));
    ace2k_link_quiet_update(&g.q, true, UP);
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, NOW));
    ace2k_link_quiet_ack(&g.q); /* the host's first query */
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, NOW + (10U * ACE2K_LINK_QUIET_REPEAT_MS)));
}

TEST(no_frame_when_nothing_was_on)
{
    struct ace2k_link_quiet q = { 0 };
    struct ace2k_report r = { 0 };
    volatile bool due = false;
    ace2k_report_set(&r, 0U, 0U, 0U); /* the host asked period 0 */
    ace2k_link_quiet_register(&q, &r, &due);
    ace2k_link_quiet_update(&q, true, UP);
    ace2k_link_quiet_update(&q, false, UP);
    ace2k_link_quiet_update(&q, true, UP);
    ASSERT_TRUE(!ace2k_link_quiet_owed(&q, NOW));
    /* nothing registered at all: no frame either */
    struct ace2k_link_quiet empty = { 0 };
    ace2k_link_quiet_update(&empty, true, UP);
    ace2k_link_quiet_update(&empty, false, UP);
    ace2k_link_quiet_update(&empty, true, UP);
    ASSERT_TRUE(!ace2k_link_quiet_owed(&empty, NOW));
}

/* A query handled after the edge was seen sets its report, and later passes with the link still
 * down do not wipe it again: only the edge stops reports, not the state. A query that came in
 * before the edge was seen made the link valid again, so that pass sees no edge at all. */
TEST(a_query_after_the_loss_is_kept)
{
    struct ace2k_quiet_rig g;
    rig_init(&g);
    ace2k_link_quiet_update(&g.q, true, UP);
    ace2k_link_quiet_update(&g.q, false, UP);
    ace2k_report_set(&g.r[0], 1000U, 5000U, 0U); /* the query: register, then ack */
    ace2k_link_quiet_register(&g.q, &g.r[0], &g.due[0]);
    ace2k_link_quiet_ack(&g.q);
    ace2k_link_quiet_update(&g.q, false, UP);
    ASSERT_EQ(g.r[0].rest_ms, 1000U);
    ace2k_link_quiet_update(&g.q, true, UP);
    ASSERT_EQ(g.r[0].rest_ms, 1000U);
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, NOW)); /* the host already asks */
    /* A query before the pass that would see the loss is out of reach here: the binding's link
     * reads up from that query's frame (the frame count), so that pass has no edge. */
}

/* The frame could not leave before a second loss: still one frame, once the link is back. */
TEST(one_frame_for_two_quick_losses)
{
    struct ace2k_quiet_rig g;
    rig_init(&g);
    ace2k_link_quiet_update(&g.q, true, UP);
    ace2k_link_quiet_update(&g.q, false, UP);
    ace2k_link_quiet_update(&g.q, true, UP);
    ASSERT_TRUE(ace2k_link_quiet_owed(&g.q, NOW)); /* no room this pass */
    ace2k_link_quiet_update(&g.q, false, UP);      /* every report already off */
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, NOW));
    ace2k_link_quiet_update(&g.q, true, UP);
    ASSERT_TRUE(ace2k_link_quiet_owed(&g.q, NOW));
    ace2k_link_quiet_sent(&g.q, NOW);
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, NOW));
    /* a third loss right after a notice left: the next link-up sends when its hold ends */
    ace2k_link_quiet_update(&g.q, false, UP);
    ace2k_link_quiet_update(&g.q, true, UP);
    ASSERT_TRUE(ace2k_link_quiet_owed(&g.q, NOW + 10U));
}

TEST(the_notice_repeats_until_a_query)
{
    struct ace2k_quiet_rig g;
    rig_init(&g);
    const uint32_t t = 0xFFFFFE00U;                   /* the repeat crosses the clock's wrap */
    const uint32_t up = t - ACE2K_LINK_QUIET_HOLD_MS; /* the hold ends at t */
    ace2k_link_quiet_update(&g.q, true, up - 20U);
    ace2k_link_quiet_update(&g.q, false, up - 10U);
    ace2k_link_quiet_update(&g.q, true, up);
    ASSERT_TRUE(ace2k_link_quiet_owed(&g.q, t));
    ace2k_link_quiet_sent(&g.q, t);
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, t));
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, t + ACE2K_LINK_QUIET_REPEAT_MS - 1U));
    ASSERT_TRUE(ace2k_link_quiet_owed(&g.q, t + ACE2K_LINK_QUIET_REPEAT_MS));
    ace2k_link_quiet_sent(&g.q, t + ACE2K_LINK_QUIET_REPEAT_MS);
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, t + (2U * ACE2K_LINK_QUIET_REPEAT_MS) - 1U));
    ASSERT_TRUE(ace2k_link_quiet_owed(&g.q, t + (2U * ACE2K_LINK_QUIET_REPEAT_MS)));
    ace2k_link_quiet_ack(&g.q);
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, t + (2U * ACE2K_LINK_QUIET_REPEAT_MS)));
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, t + (4U * ACE2K_LINK_QUIET_REPEAT_MS)));
}

TEST(a_query_before_the_notice_acknowledges_it)
{
    struct ace2k_quiet_rig g;
    rig_init(&g);
    ace2k_link_quiet_update(&g.q, true, UP);
    ace2k_link_quiet_update(&g.q, false, UP);
    ace2k_link_quiet_update(&g.q, true, UP);
    ace2k_link_quiet_ack(&g.q); /* the reconnect's init queries, before the first notice */
    for (uint32_t now = NOW; now < NOW + (5U * ACE2K_LINK_QUIET_REPEAT_MS); now += 10U) {
        ace2k_link_quiet_update(&g.q, true, UP);
        ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, now));
    }
}

TEST(a_full_buffer_retries_without_waiting)
{
    struct ace2k_quiet_rig g;
    rig_init(&g);
    ace2k_link_quiet_update(&g.q, true, UP);
    ace2k_link_quiet_update(&g.q, false, UP);
    ace2k_link_quiet_update(&g.q, true, UP);
    ASSERT_TRUE(ace2k_link_quiet_owed(&g.q, NOW)); /* the send did not fit: no sent() */
    ace2k_link_quiet_update(&g.q, true, UP);
    ASSERT_TRUE(ace2k_link_quiet_owed(&g.q, NOW + 10U)); /* the next pass tries again */
}

TEST(the_notice_waits_the_hold)
{
    struct ace2k_quiet_rig g;
    rig_init(&g);
    const uint32_t up = 0xFFFFFA00U; /* the hold crosses the clock's wrap */
    ace2k_link_quiet_update(&g.q, true, up - 5000U);
    ace2k_link_quiet_update(&g.q, false, up - 1000U);
    ace2k_link_quiet_update(&g.q, true, up);
    for (uint32_t now = up; now != up + ACE2K_LINK_QUIET_HOLD_MS; now += 10U) {
        ace2k_link_quiet_update(&g.q, true, now);
        ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, now));
    }
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, up + ACE2K_LINK_QUIET_HOLD_MS - 1U));
    ASSERT_TRUE(ace2k_link_quiet_owed(&g.q, up + ACE2K_LINK_QUIET_HOLD_MS));
}

TEST(a_query_during_the_hold_means_no_notice)
{
    struct ace2k_quiet_rig g;
    rig_init(&g);
    ace2k_link_quiet_update(&g.q, true, 1000U);
    ace2k_link_quiet_update(&g.q, false, 2000U);
    ace2k_link_quiet_update(&g.q, true, 10000U);
    ace2k_link_quiet_ack(&g.q); /* the restart's init queries, inside the hold */
    for (uint32_t now = 10000U; now < 20000U; now += 10U) {
        ace2k_link_quiet_update(&g.q, true, now);
        ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, now));
    }
}

TEST(a_new_loss_restarts_the_hold)
{
    struct ace2k_quiet_rig g;
    rig_init(&g);
    ace2k_link_quiet_update(&g.q, true, 1000U);
    ace2k_link_quiet_update(&g.q, false, 2000U);
    ace2k_link_quiet_update(&g.q, true, 10000U);
    ace2k_link_quiet_update(&g.q, false, 11000U); /* lost again inside the hold */
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, 13000U));
    ace2k_link_quiet_update(&g.q, true, 20000U);
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, 20000U + ACE2K_LINK_QUIET_HOLD_MS - 1U));
    ASSERT_TRUE(ace2k_link_quiet_owed(&g.q, 20000U + ACE2K_LINK_QUIET_HOLD_MS)); /* still one */
    ace2k_link_quiet_sent(&g.q, 20000U + ACE2K_LINK_QUIET_HOLD_MS);
    ace2k_link_quiet_ack(&g.q);
    ASSERT_TRUE(!ace2k_link_quiet_owed(&g.q, 30000U));
}

TEST(registering_twice_keeps_one_slot)
{
    struct ace2k_link_quiet q = { 0 };
    struct ace2k_report r = { 0 };
    volatile bool due = false;
    ASSERT_TRUE(ace2k_link_quiet_register(&q, &r, &due));
    ASSERT_TRUE(ace2k_link_quiet_register(&q, &r, &due));
    ASSERT_EQ(q.count, 1U);
}

TEST(the_slots_hold_every_binding)
{
    /* every slot holds a report and is stopped; the one past them is refused, not held.
     * The 11 bindings: sensors, lane counters, lane motor, airflow, mains, dryer, dryer modes,
     * env, feed, feed-forward, rfid. */
    ASSERT_TRUE(ACE2K_LINK_QUIET_SLOTS >= 11U);
    struct ace2k_link_quiet q = { 0 };
    struct ace2k_report r[ACE2K_LINK_QUIET_SLOTS + 1U];
    volatile bool due[ACE2K_LINK_QUIET_SLOTS + 1U];
    for (unsigned i = 0; i <= ACE2K_LINK_QUIET_SLOTS; i++) {
        ace2k_report_set(&r[i], 1000U, 0U, 0U);
        due[i] = true;
        bool kept = ace2k_link_quiet_register(&q, &r[i], &due[i]);
        ASSERT_TRUE(kept == (i < ACE2K_LINK_QUIET_SLOTS)); /* the 13th distinct one: false */
    }
    ASSERT_EQ(q.count, ACE2K_LINK_QUIET_SLOTS);
    ASSERT_TRUE(ace2k_link_quiet_register(&q, &r[0], &due[0])); /* a held one, with the list full */
    ace2k_link_quiet_update(&q, true, UP);
    ace2k_link_quiet_update(&q, false, UP);
    for (unsigned i = 0; i < ACE2K_LINK_QUIET_SLOTS; i++) {
        ASSERT_EQ(r[i].rest_ms, 0U);
        ASSERT_TRUE(!due[i]);
    }
    ASSERT_EQ(r[ACE2K_LINK_QUIET_SLOTS].rest_ms, 1000U);
}

// NOLINTNEXTLINE(readability-identifier-naming)
int main(int argc, char **argv)
{
    return TEST_MAIN(argc, argv);
}
