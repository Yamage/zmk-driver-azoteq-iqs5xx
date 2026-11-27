/*
 * Copyright (c) 2025 Mariano Uvalle
 * SPDX-License-Identifier: MIT
 *
 * PC tests for drivers/input_processors/drag_threshold_logic.h.
 *
 * A small model of ZMK's input listener turns the events the processor lets
 * through into host reports, so each case states what the host receives:
 *   "B<mask>"         a button report from the click key (&mkp)
 *   "M<x>,<y>"        a cursor report from the trackpad listener
 *   "W<h>,<v>"        a scroll report (may be followed by M in the same report)
 * The model keeps unsynced events and sends them with the next synced one,
 * ignores event types other than REL / KEY, and counts the events that reach
 * the Auto Mouse Layer processor (between stage 0 and stage 1).
 *
 * Build and run from the repository root:
 *   gcc -Wall -Wextra -I drivers/input_processors tests/drag_threshold/drag_threshold_logic_test.c -o drag_threshold_test
 *   ./drag_threshold_test
 */

#include <stdio.h>
#include <string.h>

#include "drag_threshold_logic.h"

enum tp_ev { TP_X, TP_Y, TP_HWHEEL, TP_WHEEL, TP_FENCE };

static struct drag_threshold_state st;
static int64_t now;
static bool cfg_enabled;
static uint8_t cfg_threshold;
static uint16_t cfg_hold_ms;
static bool hook_result;
static int hook_calls;
static uint32_t hook_last_seq;
static int temp_layer_events;
static int hid_count[DRAG_THRESHOLD_BUTTONS];

// Trackpad listener model.
static bool l_move, l_wheel;
static int32_t l_x, l_y, l_h, l_v;

static char log_buf[1024];
static int failures;
static const char *current_test;

static void reset(void) {
    drag_threshold_init(&st);
    now = 0;
    cfg_enabled = true;
    cfg_threshold = 10;
    cfg_hold_ms = 250;
    hook_result = true;
    hook_calls = 0;
    hook_last_seq = 0;
    temp_layer_events = 0;
    memset(hid_count, 0, sizeof(hid_count));
    l_move = l_wheel = false;
    l_x = l_y = l_h = l_v = 0;
    log_buf[0] = '\0';
}

static void log_append(const char *s) {
    if (log_buf[0] != '\0') {
        strncat(log_buf, " ", sizeof(log_buf) - strlen(log_buf) - 1);
    }
    strncat(log_buf, s, sizeof(log_buf) - strlen(log_buf) - 1);
}

static int hid_mask(void) {
    int mask = 0;
    for (int i = 0; i < DRAG_THRESHOLD_BUTTONS; i++) {
        if (hid_count[i] > 0) {
            mask |= 1 << i;
        }
    }
    return mask;
}

static struct drag_threshold_cfg cfg_now(void) {
    // Same path as the firmware: one packed word, read once.
    uint32_t packed = drag_threshold_pack_cfg(cfg_enabled, cfg_threshold);
    struct drag_threshold_cfg cfg = {.hold_ms = cfg_hold_ms};
    drag_threshold_unpack_cfg(packed, &cfg.enabled, &cfg.threshold);
    return cfg;
}

// A click key (&mkp) changes a button: observer first, then ZMK's own report.
static void button(int btn, bool pressed) {
    uint32_t seq = drag_threshold_on_button(&st, btn, pressed, now, cfg_now());
    if (seq != 0) {
        hook_calls++;
        hook_last_seq = seq;
        drag_threshold_set_fence_expected(&st, seq, hook_result);
    }
    if (pressed) {
        hid_count[btn]++;
    } else if (hid_count[btn] > 0) {
        hid_count[btn]--;
    }
    char s[16];
    snprintf(s, sizeof(s), "B%d", hid_mask());
    log_append(s);
}

static void listener_take(enum tp_ev ev, int32_t value, bool sync) {
    switch (ev) {
    case TP_X:
        l_move = true;
        l_x += value;
        break;
    case TP_Y:
        l_move = true;
        l_y += value;
        break;
    case TP_HWHEEL:
        l_wheel = true;
        l_h += value;
        break;
    case TP_WHEEL:
        l_wheel = true;
        l_v += value;
        break;
    default:
        break;
    }
    if (!sync) {
        return;
    }
    char s[64] = "";
    char part[32];
    if (l_wheel) {
        snprintf(part, sizeof(part), "W%d,%d", (int)l_h, (int)l_v);
        strcat(s, part);
    }
    if (l_move) {
        snprintf(part, sizeof(part), "M%d,%d", (int)l_x, (int)l_y);
        strcat(s, part);
    }
    if (s[0] == '\0') {
        strcpy(s, "E"); // Empty report.
    }
    log_append(s);
    l_move = l_wheel = false;
    l_x = l_y = l_h = l_v = 0;
}

static enum drag_threshold_ev classify(enum tp_ev ev) {
    switch (ev) {
    case TP_X:
        return DRAG_THRESHOLD_EV_X;
    case TP_Y:
        return DRAG_THRESHOLD_EV_Y;
    case TP_HWHEEL:
    case TP_WHEEL:
        return DRAG_THRESHOLD_EV_WHEEL;
    case TP_FENCE:
        return DRAG_THRESHOLD_EV_FENCE;
    default:
        return DRAG_THRESHOLD_EV_OTHER;
    }
}

// One trackpad event through: stage 0 -> Auto Mouse Layer -> stage 1 -> listener.
static void tp(enum tp_ev ev, int32_t value, bool sync) {
    enum drag_threshold_ev dev = classify(ev);
    if (drag_threshold_stage_event(&st, 0, dev, sync, &value, now) == DRAG_THRESHOLD_STOP) {
        return;
    }
    temp_layer_events++;
    enum drag_threshold_result res = drag_threshold_stage_event(&st, 1, dev, sync, &value, now);
    if (res == DRAG_THRESHOLD_STOP) {
        return;
    }
    if (res == DRAG_THRESHOLD_REWRITE_X) {
        listener_take(TP_X, value, false);
        return;
    }
    if (ev == TP_FENCE) {
        return; // The listener ignores vendor events.
    }
    listener_take(ev, value, sync);
}

static void pair(int32_t x, int32_t y) {
    tp(TP_X, x, false);
    tp(TP_Y, y, true);
}

static void fence(uint32_t seq) { tp(TP_FENCE, (int32_t)seq, false); }

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            printf("FAIL %s:%d [%s] %s\n", __FILE__, __LINE__, current_test, #cond);               \
            failures++;                                                                            \
        }                                                                                          \
    } while (0)

#define CHECK_LOG(expected)                                                                        \
    do {                                                                                           \
        if (strcmp(log_buf, (expected)) != 0) {                                                    \
            printf("FAIL %s:%d [%s]\n  expected: %s\n  actual:   %s\n", __FILE__, __LINE__,        \
                   current_test, (expected), log_buf);                                             \
            failures++;                                                                            \
        }                                                                                          \
    } while (0)

// Nothing waits in the listener that a later report would send (a zero X may linger).
#define CHECK_LISTENER_EMPTY() CHECK(!l_wheel && l_x == 0 && l_y == 0)

#define TEST(name) static void name(void)

// Row 1: small jitter, released before hold-ms -> click only.
TEST(test_click_absorbs_jitter) {
    button(0, true);
    fence(hook_last_seq);
    now = 20;
    pair(3, 2);
    now = 40;
    pair(2, -1);
    now = 80;
    pair(-1, 3);
    now = 100;
    button(0, false);
    CHECK_LOG("B1 B0");
    CHECK_LISTENER_EMPTY();
    CHECK(hook_calls == 1);
}

// Row 2: X reaches the threshold; held X and Y go with it; then pass-through.
TEST(test_drag_starts_on_x) {
    button(0, true);
    fence(hook_last_seq);
    now = 16;
    pair(4, 1);
    now = 24;
    pair(7, 2); // acc X = 11 >= 10.
    now = 32;
    pair(1, 1);
    now = 40;
    button(0, false);
    CHECK_LOG("B1 M11,3 M1,1 B0");
    CHECK_LISTENER_EMPTY();
}

// Row 3 / 17: Y reaches the threshold right before release: X and Y go in one report.
TEST(test_drag_starts_on_y_then_release) {
    button(0, true);
    fence(hook_last_seq);
    now = 16;
    pair(3, 4);
    now = 24;
    pair(2, 7); // acc Y = 11; the held X = 5 waits in the listener and goes with it.
    button(0, false);
    CHECK_LOG("B1 M5,11 B0");
    CHECK_LISTENER_EMPTY();
}

// Y reaches the threshold and the thumb stops: nothing is lost after a long pause.
TEST(test_drag_on_y_keeps_held_x) {
    button(0, true);
    fence(hook_last_seq);
    now = 16;
    pair(3, 4);
    now = 24;
    pair(2, 7);
    now = 1100;
    button(0, false);
    now = 1110;
    pair(1, 0);
    CHECK_LOG("B1 M5,11 B0 M1,0");
    CHECK_LISTENER_EMPTY();
}

TEST(test_drag_on_y_then_more_movement) {
    button(0, true);
    fence(hook_last_seq);
    now = 16;
    pair(3, 4);
    now = 24;
    pair(2, 7);
    now = 32;
    pair(1, 0);
    CHECK_LOG("B1 M5,11 M1,0");
    CHECK_LISTENER_EMPTY();
}

TEST(test_drag_straight_down) {
    button(0, true);
    fence(hook_last_seq);
    now = 16;
    pair(0, 6);
    now = 24;
    pair(0, 6);
    now = 30;
    button(0, false);
    CHECK_LOG("B1 M0,12 B0");
    CHECK_LISTENER_EMPTY();
}

// Row 4: no movement for hold-ms, then a small move passes as is.
TEST(test_hold_then_small_move) {
    button(0, true);
    fence(hook_last_seq);
    now = 260;
    pair(2, 0);
    now = 270;
    pair(1, 1);
    CHECK_LOG("B1 M2,0 M1,1");
    CHECK_LISTENER_EMPTY();
}

// Row 5: jitter before hold-ms is dropped once hold-ms opens the gate.
TEST(test_hold_drops_early_jitter) {
    button(0, true);
    fence(hook_last_seq);
    now = 30;
    pair(3, 0);
    now = 100;
    pair(2, 0);
    now = 300;
    pair(2, 0);
    CHECK_LOG("B1 M2,0");
    CHECK_LISTENER_EMPTY();
}

// Row 6: movement queued before the fence never counts, even late or large.
TEST(test_pre_fence_movement_dropped) {
    button(0, true);
    now = 2;
    pair(12, 0);
    pair(12, 0);
    pair(12, 0);
    fence(hook_last_seq);
    now = 50;
    button(0, false);
    CHECK_LOG("B1 B0");
    CHECK_LISTENER_EMPTY();
}

TEST(test_pre_fence_movement_dropped_after_hold) {
    button(0, true);
    now = 300;
    pair(12, 0);
    pair(12, 0);
    fence(hook_last_seq);
    now = 310;
    pair(3, 0); // After the fence and after hold-ms: passes.
    CHECK_LOG("B1 M3,0");
    CHECK_LISTENER_EMPTY();
}

TEST(test_release_before_fence) {
    button(0, true);
    now = 5;
    button(0, false);
    now = 6;
    pair(12, 4); // Pre-press movement arrives after the release.
    fence(hook_last_seq);
    now = 20;
    pair(2, 1);
    CHECK_LOG("B1 B0 M2,1");
    CHECK_LISTENER_EMPTY();
}

TEST(test_fence_timeout) {
    button(0, true);
    now = 100;
    button(0, false);
    now = 400;
    pair(5, 0); // Still waiting for the fence: dropped.
    now = 500;
    pair(3, 0); // 500 ms passed: wait abandoned.
    CHECK_LOG("B1 B0 M3,0");
    CHECK_LISTENER_EMPTY();
}

// Row 7: double click; a stale fence does not end the newer wait.
TEST(test_repress_and_stale_fence) {
    button(0, true);
    uint32_t first = hook_last_seq;
    fence(first);
    now = 60;
    button(0, false);
    now = 70;
    pair(2, 0); // After release: passes.
    now = 90;
    button(0, true);
    uint32_t second = hook_last_seq;
    CHECK(second != first);
    fence(first); // Stale fence: ignored, still waiting.
    now = 95;
    pair(20, 0);
    fence(second);
    now = 100;
    pair(4, 0);
    now = 110;
    button(0, false);
    CHECK_LOG("B1 B0 M2,0 B1 B0");
    CHECK_LISTENER_EMPTY();
    CHECK(hook_calls == 2);
    CHECK(temp_layer_events == 6); // Every X/Y reaches AML; fences do not.
}

// Row 8 / 18: overlapping buttons keep one session; hook once per session.
TEST(test_overlapping_buttons) {
    button(0, true);
    fence(hook_last_seq);
    now = 20;
    pair(4, 0);
    button(1, true);
    now = 40;
    button(0, false);
    now = 60;
    pair(4, 0);
    now = 80;
    button(1, false);
    CHECK_LOG("B1 B3 B2 B0");
    CHECK(hook_calls == 1);
    CHECK_LISTENER_EMPTY();
}

TEST(test_same_button_two_keys) {
    button(0, true);
    fence(hook_last_seq);
    button(0, true); // Second key bound to the same button (N and G).
    now = 40;
    button(0, false);
    now = 50;
    pair(4, 0);
    now = 60;
    button(0, false);
    now = 70;
    pair(1, 0);
    CHECK_LOG("B1 B1 B1 B0 M1,0");
    CHECK(hook_calls == 1);
    CHECK_LISTENER_EMPTY();
}

TEST(test_button_counts) {
    CHECK(drag_threshold_on_button(&st, 0, true, now, cfg_now()) != 0);
    CHECK(drag_threshold_on_button(&st, 0, false, now, cfg_now()) == 0);
    CHECK(!st.session_active);
    CHECK(drag_threshold_on_button(&st, 0, false, now, cfg_now()) == 0); // Never below 0.
    CHECK(st.button_count[0] == 0);
    CHECK(drag_threshold_on_button(&st, 7, true, now, cfg_now()) == 0); // Not a mouse button.
    CHECK(!st.session_active);
}

// Row 9: wheels pass; a horizontal wheel X with a cursor Y sends the wheel now.
TEST(test_wheel_passes) {
    button(0, true);
    fence(hook_last_seq);
    now = 20;
    tp(TP_HWHEEL, 1, false);
    tp(TP_WHEEL, -2, true);
    CHECK_LOG("B1 W1,-2");
    CHECK_LISTENER_EMPTY();
}

TEST(test_hwheel_then_cursor_y) {
    button(0, true);
    fence(hook_last_seq);
    now = 20;
    tp(TP_HWHEEL, 1, false); // Scroll layer still on at X...
    tp(TP_Y, 3, true);       // ...and off at Y: Y is held but must flush the wheel.
    CHECK_LOG("B1 W1,0M0,0");
    CHECK_LISTENER_EMPTY();
    CHECK(st.acc_y == 3);
}

// Row 10 / 18: a session started disabled passes and never calls the hook.
TEST(test_disabled_session) {
    cfg_enabled = false;
    button(0, true);
    now = 20;
    pair(2, 1);
    cfg_enabled = true; // Changing the setting mid-press does not apply now.
    now = 40;
    pair(1, 0);
    button(0, false);
    CHECK(hook_calls == 0);
    now = 100;
    button(0, true); // New press uses the new setting.
    CHECK(hook_calls == 1);
    fence(hook_last_seq);
    now = 120;
    pair(2, 0);
    button(0, false);
    CHECK_LOG("B1 M2,1 M1,0 B0 B1 B0");
    CHECK_LISTENER_EMPTY();
}

TEST(test_threshold_snapshot) {
    cfg_threshold = 30;
    button(0, true);
    fence(hook_last_seq);
    cfg_threshold = 2; // Not applied to this press.
    now = 20;
    pair(8, 0);
    button(0, false);
    CHECK_LOG("B1 B0");
    CHECK_LISTENER_EMPTY();
}

// Row 11: press between X and Y; release between X and Y.
TEST(test_press_between_x_and_y) {
    now = 10;
    tp(TP_X, 5, false);
    button(0, true);
    tp(TP_Y, 2, true); // Pair passes as decided at X.
    now = 12;
    pair(9, 9); // Before the fence: dropped.
    CHECK_LOG("B1 M5,2");
    CHECK_LISTENER_EMPTY();
}

TEST(test_release_between_x_and_y) {
    button(0, true);
    fence(hook_last_seq);
    now = 20;
    tp(TP_X, 4, false); // Held.
    button(0, false);
    tp(TP_Y, 3, true); // Rule B-3: dropped.
    now = 30;
    pair(1, 1);
    CHECK_LOG("B1 B0 M1,1");
    CHECK_LISTENER_EMPTY();
}

// Row 12: values stay within int16_t.
TEST(test_clamp) {
    button(0, true);
    fence(hook_last_seq);
    now = 10;
    pair(8, 0);
    now = 20;
    pair(32767, 0);
    CHECK_LOG("B1 M32767,0");
    CHECK_LISTENER_EMPTY();
}

// Row 13: saved settings.
TEST(test_parse_settings) {
    bool en = false;
    uint8_t th = 0;
    uint8_t ok[2] = {1, 14};
    CHECK(drag_threshold_parse_settings(2, 2, ok, &en, &th) == 0 && en && th == 14);
    uint8_t off[2] = {0, 10};
    CHECK(drag_threshold_parse_settings(2, 2, off, &en, &th) == 0 && !en && th == 10);
    CHECK(drag_threshold_parse_settings(3, 2, ok, &en, &th) != 0);
    CHECK(drag_threshold_parse_settings(2, 1, ok, &en, &th) != 0);
    CHECK(drag_threshold_parse_settings(2, -5, ok, &en, &th) != 0);
    uint8_t bad_flag[2] = {2, 10};
    CHECK(drag_threshold_parse_settings(2, 2, bad_flag, &en, &th) != 0);
    uint8_t high[2] = {1, 200};
    CHECK(drag_threshold_parse_settings(2, 2, high, &en, &th) == 0 && th == 30);
    uint8_t low[2] = {1, 0};
    CHECK(drag_threshold_parse_settings(2, 2, low, &en, &th) == 0 && th == 2);
    uint8_t odd[2] = {1, 13};
    CHECK(drag_threshold_parse_settings(2, 2, odd, &en, &th) == 0 && th == 12);
}

// Row 14: stage 0 only consumes fences; movement (held or passed) reaches AML.
TEST(test_stage0_routing) {
    int32_t v = 5;
    CHECK(drag_threshold_stage_event(&st, 0, DRAG_THRESHOLD_EV_X, false, &v, now) ==
          DRAG_THRESHOLD_PASS);
    CHECK(drag_threshold_stage_event(&st, 0, DRAG_THRESHOLD_EV_Y, true, &v, now) ==
          DRAG_THRESHOLD_PASS);
    CHECK(drag_threshold_stage_event(&st, 0, DRAG_THRESHOLD_EV_WHEEL, true, &v, now) ==
          DRAG_THRESHOLD_PASS);
    CHECK(drag_threshold_stage_event(&st, 0, DRAG_THRESHOLD_EV_OTHER, true, &v, now) ==
          DRAG_THRESHOLD_PASS);
    CHECK(v == 5);
    CHECK(drag_threshold_stage_event(&st, 0, DRAG_THRESHOLD_EV_FENCE, false, &v, now) ==
          DRAG_THRESHOLD_STOP);
    // A fence reaching stage 1 (stage 0 missing) is consumed too.
    CHECK(drag_threshold_stage_event(&st, 1, DRAG_THRESHOLD_EV_FENCE, false, &v, now) ==
          DRAG_THRESHOLD_STOP);

    button(0, true);
    fence(hook_last_seq);
    now = 20;
    pair(3, 0); // Held, but still reaches AML.
    CHECK(temp_layer_events == 2);
}

// Row 16: packing.
TEST(test_pack_cfg) {
    bool en;
    uint8_t th;
    drag_threshold_unpack_cfg(drag_threshold_pack_cfg(true, 30), &en, &th);
    CHECK(en && th == 30);
    drag_threshold_unpack_cfg(drag_threshold_pack_cfg(false, 2), &en, &th);
    CHECK(!en && th == 2);
    CHECK(drag_threshold_normalize(31) == 30);
    CHECK(drag_threshold_normalize(1) == 2);
    CHECK(drag_threshold_normalize(11) == 10);
}

// Row 19: the driver did not promise a fence -> drop only the first pair.
TEST(test_fallback_without_fence) {
    hook_result = false;
    button(0, true);
    CHECK(hook_calls == 1);
    now = 3;
    pair(12, 0); // First pair: dropped uncounted.
    now = 11;
    pair(3, 0); // Held.
    now = 60;
    button(0, false);
    CHECK_LOG("B1 B0");
    CHECK_LISTENER_EMPTY();
}

TEST(test_fallback_first_pair_after_hold) {
    hook_result = false;
    button(0, true);
    now = 300;
    pair(2, 1); // First pair after hold-ms opens the gate.
    CHECK_LOG("B1 M2,1");
    CHECK_LISTENER_EMPTY();
}

// Fallback with a producer that sends X-only synced reports (no Y follows).
TEST(test_fallback_x_only_reports) {
    hook_result = false;
    button(0, true);
    now = 3;
    tp(TP_X, 12, true); // First report: dropped.
    now = 11;
    tp(TP_X, 12, true); // Second report reaches the threshold: the drag starts.
    now = 20;
    button(0, false);
    CHECK_LOG("B1 M12,0 B0");
    CHECK_LISTENER_EMPTY();
}

// No press: values pass unchanged.
TEST(test_idle_passthrough) {
    pair(7, -3);
    tp(TP_WHEEL, 1, true);
    pair(0, 0);
    CHECK_LOG("M7,-3 W0,1 M0,0");
    CHECK_LISTENER_EMPTY();
    CHECK(temp_layer_events == 5);
}

#define RUN(name)                                                                                  \
    do {                                                                                           \
        reset();                                                                                   \
        current_test = #name;                                                                      \
        name();                                                                                    \
        runs++;                                                                                    \
    } while (0)

int main(void) {
    int runs = 0;
    RUN(test_click_absorbs_jitter);
    RUN(test_drag_starts_on_x);
    RUN(test_drag_starts_on_y_then_release);
    RUN(test_drag_on_y_keeps_held_x);
    RUN(test_drag_on_y_then_more_movement);
    RUN(test_drag_straight_down);
    RUN(test_hold_then_small_move);
    RUN(test_hold_drops_early_jitter);
    RUN(test_pre_fence_movement_dropped);
    RUN(test_pre_fence_movement_dropped_after_hold);
    RUN(test_release_before_fence);
    RUN(test_fence_timeout);
    RUN(test_repress_and_stale_fence);
    RUN(test_overlapping_buttons);
    RUN(test_same_button_two_keys);
    RUN(test_button_counts);
    RUN(test_wheel_passes);
    RUN(test_hwheel_then_cursor_y);
    RUN(test_disabled_session);
    RUN(test_threshold_snapshot);
    RUN(test_press_between_x_and_y);
    RUN(test_release_between_x_and_y);
    RUN(test_clamp);
    RUN(test_parse_settings);
    RUN(test_stage0_routing);
    RUN(test_pack_cfg);
    RUN(test_fallback_without_fence);
    RUN(test_fallback_first_pair_after_hold);
    RUN(test_fallback_x_only_reports);
    RUN(test_idle_passthrough);
    printf("%d tests, %d failures\n", runs, failures);
    return failures == 0 ? 0 : 1;
}
