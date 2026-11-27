/*
 * Copyright (c) 2025 Mariano Uvalle
 * SPDX-License-Identifier: MIT
 *
 * Decision logic of the drag threshold input processor
 * (input_processor_drag_threshold.c). While a mouse button is held, cursor
 * movement is held back until it reaches the threshold (then it is sent
 * together with what was held back) or until hold-ms has passed since the
 * press (then what was held back is dropped and later movement passes). If
 * the buttons are released before either, the held movement is dropped, so a
 * thumb resting on the trackpad cannot turn a click into a drag.
 *
 * This header has no Zephyr dependency so the PC tests in
 * tests/drag_threshold/ can include it. All functions run on the input thread
 * (one event at a time), so the state needs no locking. The only value shared
 * with other threads is the packed configuration, which the caller reads once
 * per press with an atomic load.
 *
 * Assumptions and known limits:
 * - The trackpad sends cursor movement as a pair: X (no sync) then Y (sync),
 *   even when one of them is 0 (iqs5xx_emit_cursor_now()). How a pair is
 *   handled is decided at X and Y follows it. A Y without a preceding X is
 *   handled as if an X of 0 came first.
 * - ZMK's input listener keeps an unsynced X and sends it with the next
 *   synced event. A synced event that should be held back is therefore never
 *   stopped while such an X is waiting; its value is set to 0 and it passes.
 * - A press is not expected between the X and Y of one pair (the trackpad
 *   work queue cannot be preempted). If it happens, the pair keeps the
 *   decision made at X, so at most one report is off.
 * - Held X is passed into the listener unsynced (the listener keeps it), so
 *   when Y of the same pair reaches the threshold both axes go out in one
 *   report; ZMK input processors can send only one axis per event. When the
 *   gate stays closed, Y is rewritten into an unsynced X of -held, which
 *   cancels it without sending a report. Only a scroll key pressed between
 *   X and Y of one pair (microseconds) can let a held X out with the wheel.
 * - The press time is the time the input thread handled the press. Zephyr
 *   input events carry no timestamp, so a stalled input thread delays it.
 */

#ifndef ZMK_DRIVER_AZOTEQ_IQS5XX_DRAG_THRESHOLD_LOGIC_H_
#define ZMK_DRIVER_AZOTEQ_IQS5XX_DRAG_THRESHOLD_LOGIC_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define DRAG_THRESHOLD_MIN 2
#define DRAG_THRESHOLD_MAX 30
#define DRAG_THRESHOLD_STEP 2
// Longest wait for the trackpad's fence after a press. The trackpad work queue
// normally sends it within one report; its BLE hold-back is at most 100 ms.
#define DRAG_THRESHOLD_FENCE_TIMEOUT_MS 500
// Mouse buttons ZMK tracks (INPUT_BTN_0..4; INPUT_BTN_TOUCH counts as button 0).
#define DRAG_THRESHOLD_BUTTONS 5

// Events the processor tells apart. The caller maps Zephyr input events to these.
enum drag_threshold_ev {
    DRAG_THRESHOLD_EV_OTHER,
    DRAG_THRESHOLD_EV_X,
    DRAG_THRESHOLD_EV_Y,
    DRAG_THRESHOLD_EV_WHEEL, // INPUT_REL_WHEEL or INPUT_REL_HWHEEL.
    DRAG_THRESHOLD_EV_FENCE,
};

enum drag_threshold_result {
    DRAG_THRESHOLD_PASS,
    DRAG_THRESHOLD_STOP,
    DRAG_THRESHOLD_REWRITE_X, // Turn the event into an unsynced INPUT_REL_X with *value.
};

struct drag_threshold_cfg {
    bool enabled;
    uint8_t threshold; // counts, DRAG_THRESHOLD_MIN..MAX, even.
    uint16_t hold_ms;
};

enum drag_threshold_phase {
    DRAG_THRESHOLD_PHASE_IDLE,       // No press: pass.
    DRAG_THRESHOLD_PHASE_FIRST_PAIR, // Fallback without a fence: drop the first pair.
    DRAG_THRESHOLD_PHASE_HOLD,       // Hold movement back until threshold or hold-ms.
    DRAG_THRESHOLD_PHASE_PASS,       // Drag started, or press began disabled: pass.
};

enum drag_threshold_pair {
    DRAG_THRESHOLD_PAIR_PASS,
    DRAG_THRESHOLD_PAIR_DROP,       // Pre-press movement: drop without counting.
    DRAG_THRESHOLD_PAIR_DROP_FIRST, // First pair after the press (fallback).
    DRAG_THRESHOLD_PAIR_HOLD,       // X was held back; Y decides with rule B.
};

struct drag_threshold_state {
    int16_t button_count[DRAG_THRESHOLD_BUTTONS];

    // Press session: from the first button down to all buttons up.
    uint32_t seq;
    bool session_active;
    int64_t session_start_ms;
    struct drag_threshold_cfg session_cfg;
    enum drag_threshold_phase phase;
    int32_t acc_x;
    int32_t acc_y;
    int32_t carry_x; // Held X to add to the next X after Y reached the threshold.
    int32_t carry_y; // Held Y to add to this pair's Y after X reached the threshold.

    // Fence wait. Kept apart from the session so movement queued before the
    // press is still dropped when the buttons are released before the fence.
    bool fence_wait;
    uint32_t fence_seq;
    int64_t fence_start_ms;

    // Current X/Y pair.
    bool pair_open;
    enum drag_threshold_pair pair;
    uint32_t pair_seq;
    bool pair_in_session;

    // An unsynced event passed and the listener still holds it.
    bool listener_pending;

    // Held X of the current pair passed unsynced into the listener. Y sends it
    // together with Y when the gate opens, or cancels it with -value.
    int32_t pair_x_in_listener;
};

static inline void drag_threshold_init(struct drag_threshold_state *s) {
    *s = (struct drag_threshold_state){0};
}

static inline int32_t drag_threshold_abs(int32_t v) { return v < 0 ? -v : v; }

static inline int32_t drag_threshold_clamp16(int32_t v) {
    return v < INT16_MIN ? INT16_MIN : (v > INT16_MAX ? INT16_MAX : v);
}

static inline bool drag_threshold_reached(int32_t x, int32_t y, uint8_t threshold) {
    int32_t ax = drag_threshold_abs(x);
    int32_t ay = drag_threshold_abs(y);
    return (ax > ay ? ax : ay) >= (int32_t)threshold;
}

static inline uint8_t drag_threshold_normalize(int value) {
    if (value < DRAG_THRESHOLD_MIN) {
        value = DRAG_THRESHOLD_MIN;
    } else if (value > DRAG_THRESHOLD_MAX) {
        value = DRAG_THRESHOLD_MAX;
    }
    return (uint8_t)(value & ~1);
}

// Enabled flag and threshold packed into one word so one atomic load reads both.
#define DRAG_THRESHOLD_CFG_ENABLED_BIT (1u << 8)

static inline uint32_t drag_threshold_pack_cfg(bool enabled, uint8_t threshold) {
    return (uint32_t)threshold | (enabled ? DRAG_THRESHOLD_CFG_ENABLED_BIT : 0u);
}

static inline void drag_threshold_unpack_cfg(uint32_t packed, bool *enabled, uint8_t *threshold) {
    *enabled = (packed & DRAG_THRESHOLD_CFG_ENABLED_BIT) != 0;
    *threshold = (uint8_t)(packed & 0xffu);
}

/*
 * Parse the saved {enabled, threshold} record. notified_len is the length the
 * settings subsystem announced, read_len what read_cb returned. Returns 0 and
 * fills the outputs, or -1 to keep the defaults.
 */
static inline int drag_threshold_parse_settings(size_t notified_len, int read_len,
                                                const uint8_t raw[2], bool *enabled,
                                                uint8_t *threshold) {
    if (notified_len != 2 || read_len != 2 || raw[0] > 1) {
        return -1;
    }
    *enabled = raw[0] == 1;
    *threshold = drag_threshold_normalize(raw[1]);
    return 0;
}

static inline void drag_threshold_reset_amounts(struct drag_threshold_state *s) {
    s->acc_x = s->acc_y = 0;
    s->carry_x = s->carry_y = 0;
}

/*
 * A mouse button changed. button is 0..4 (INPUT_BTN_TOUCH as 0), counted like
 * ZMK's zmk_hid_mouse_button_press/_release. Returns the session number when
 * an enabled session starts (the caller then asks the pointing driver for a
 * fence and reports the answer with drag_threshold_set_fence_expected()), or 0.
 */
static inline uint32_t drag_threshold_on_button(struct drag_threshold_state *s, int button,
                                                bool pressed, int64_t now_ms,
                                                struct drag_threshold_cfg cfg_now) {
    if (button < 0 || button >= DRAG_THRESHOLD_BUTTONS) {
        return 0;
    }
    int total_before = 0;
    for (int i = 0; i < DRAG_THRESHOLD_BUTTONS; i++) {
        total_before += s->button_count[i];
    }
    if (pressed) {
        s->button_count[button]++;
    } else if (s->button_count[button] > 0) {
        s->button_count[button]--;
    }
    int total_after = 0;
    for (int i = 0; i < DRAG_THRESHOLD_BUTTONS; i++) {
        total_after += s->button_count[i];
    }

    if (total_before == 0 && total_after > 0) {
        s->seq++;
        if (s->seq == 0) {
            s->seq = 1;
        }
        s->session_active = true;
        s->session_start_ms = now_ms;
        s->session_cfg = cfg_now;
        drag_threshold_reset_amounts(s);
        if (!cfg_now.enabled) {
            s->phase = DRAG_THRESHOLD_PHASE_PASS;
            return 0;
        }
        // Until the caller reports the driver's answer, use the fallback.
        s->phase = DRAG_THRESHOLD_PHASE_FIRST_PAIR;
        return s->seq;
    }
    if (total_before > 0 && total_after == 0) {
        s->session_active = false;
        s->phase = DRAG_THRESHOLD_PHASE_IDLE;
        drag_threshold_reset_amounts(s);
    }
    return 0;
}

// The pointing driver promised (true) or not (false) to send a fence for seq.
static inline void drag_threshold_set_fence_expected(struct drag_threshold_state *s, uint32_t seq,
                                                     bool expected) {
    if (!s->session_active || seq != s->seq) {
        return;
    }
    if (expected) {
        s->fence_wait = true;
        s->fence_seq = seq;
        s->fence_start_ms = s->session_start_ms;
        s->phase = DRAG_THRESHOLD_PHASE_HOLD;
    } else {
        s->phase = DRAG_THRESHOLD_PHASE_FIRST_PAIR;
    }
}

static inline bool drag_threshold_waiting_fence(struct drag_threshold_state *s, int64_t now_ms) {
    if (s->fence_wait && now_ms - s->fence_start_ms >= DRAG_THRESHOLD_FENCE_TIMEOUT_MS) {
        s->fence_wait = false;
    }
    return s->fence_wait;
}

static inline void drag_threshold_open_gate(struct drag_threshold_state *s) {
    s->phase = DRAG_THRESHOLD_PHASE_PASS;
    s->acc_x = s->acc_y = 0;
}

/*
 * Decide an X (also a virtual X of 0 before a lone Y). *value may be replaced
 * by the value to send. Virtual X never consumes the X carry.
 */
static inline enum drag_threshold_pair drag_threshold_decide_x(struct drag_threshold_state *s,
                                                               int32_t *value, int64_t now_ms,
                                                               bool is_virtual) {
    if (drag_threshold_waiting_fence(s, now_ms)) {
        return DRAG_THRESHOLD_PAIR_DROP;
    }
    bool held_long = now_ms - s->session_start_ms >= (int64_t)s->session_cfg.hold_ms;

    switch (s->phase) {
    case DRAG_THRESHOLD_PHASE_FIRST_PAIR:
        if (!held_long) {
            return DRAG_THRESHOLD_PAIR_DROP_FIRST;
        }
        drag_threshold_open_gate(s);
        return DRAG_THRESHOLD_PAIR_PASS;
    case DRAG_THRESHOLD_PHASE_HOLD: {
        if (held_long) {
            // Rule A-1: held long enough; drop what was held, pass from here on.
            drag_threshold_open_gate(s);
            s->carry_x = s->carry_y = 0;
            return DRAG_THRESHOLD_PAIR_PASS;
        }
        int32_t nx = s->acc_x + *value;
        if (drag_threshold_reached(nx, s->acc_y, s->session_cfg.threshold)) {
            // Rule A-2: reached the threshold; send what was held with this X.
            int32_t held_y = s->acc_y;
            drag_threshold_open_gate(s);
            s->carry_y = held_y;
            *value = drag_threshold_clamp16(nx);
            return DRAG_THRESHOLD_PAIR_PASS;
        }
        s->acc_x = nx;
        return DRAG_THRESHOLD_PAIR_HOLD;
    }
    case DRAG_THRESHOLD_PHASE_PASS:
        if (!is_virtual && s->carry_x != 0) {
            *value = drag_threshold_clamp16(*value + s->carry_x);
            s->carry_x = 0;
        }
        return DRAG_THRESHOLD_PAIR_PASS;
    case DRAG_THRESHOLD_PHASE_IDLE:
    default:
        return DRAG_THRESHOLD_PAIR_PASS;
    }
}

static inline void drag_threshold_open_pair(struct drag_threshold_state *s,
                                            enum drag_threshold_pair pair) {
    s->pair_open = true;
    s->pair = pair;
    s->pair_seq = s->seq;
    s->pair_in_session = s->session_active;
}

static inline enum drag_threshold_result drag_threshold_finish(struct drag_threshold_state *s,
                                                               bool pass, bool sync,
                                                               int32_t *value) {
    if (!pass && sync && s->listener_pending) {
        // Stopping this would leave the listener's unsynced event unsent.
        *value = 0;
        pass = true;
    }
    if (pass) {
        if (sync) {
            s->listener_pending = false;
        } else {
            s->listener_pending = true;
        }
        return DRAG_THRESHOLD_PASS;
    }
    return DRAG_THRESHOLD_STOP;
}

static inline enum drag_threshold_result drag_threshold_on_y(struct drag_threshold_state *s,
                                                             bool sync, int32_t *value,
                                                             int64_t now_ms) {
    if (!s->pair_open) {
        int32_t zero = 0;
        drag_threshold_open_pair(s, drag_threshold_decide_x(s, &zero, now_ms, true));
    }
    enum drag_threshold_pair pair = s->pair;
    bool same_session = s->pair_in_session && s->session_active && s->pair_seq == s->seq;
    s->pair_open = false;

    switch (pair) {
    case DRAG_THRESHOLD_PAIR_PASS:
        if (same_session && s->phase == DRAG_THRESHOLD_PHASE_PASS && s->carry_y != 0) {
            *value = drag_threshold_clamp16(*value + s->carry_y);
            s->carry_y = 0;
        }
        return drag_threshold_finish(s, true, sync, value);
    case DRAG_THRESHOLD_PAIR_DROP:
        return drag_threshold_finish(s, false, sync, value);
    case DRAG_THRESHOLD_PAIR_DROP_FIRST:
        if (same_session && s->phase == DRAG_THRESHOLD_PHASE_FIRST_PAIR) {
            s->phase = DRAG_THRESHOLD_PHASE_HOLD;
        }
        return drag_threshold_finish(s, false, sync, value);
    case DRAG_THRESHOLD_PAIR_HOLD:
    default: {
        int32_t in_listener = s->pair_x_in_listener;
        s->pair_x_in_listener = 0;
        if (!same_session || s->phase != DRAG_THRESHOLD_PHASE_HOLD) {
            // Rule B-3: the buttons were released between X and Y.
            if (in_listener != 0) {
                *value = -in_listener;
                return DRAG_THRESHOLD_REWRITE_X;
            }
            return drag_threshold_finish(s, false, sync, value);
        }
        int32_t ny = s->acc_y + *value;
        if (drag_threshold_reached(s->acc_x, ny, s->session_cfg.threshold)) {
            // Rule B-1: Y reached the threshold. The held X already waits in
            // the listener and goes out with this Y; any rest (a lone Y with
            // no X in the listener) goes with the next X.
            int32_t rest_x = s->acc_x - in_listener;
            drag_threshold_open_gate(s);
            s->carry_x = rest_x;
            *value = drag_threshold_clamp16(ny);
            return drag_threshold_finish(s, true, sync, value);
        }
        s->acc_y = ny;
        if (in_listener != 0) {
            // Cancel the held X in the listener; nothing is sent.
            *value = -in_listener;
            return DRAG_THRESHOLD_REWRITE_X;
        }
        return drag_threshold_finish(s, false, sync, value);
    }
    }
}

/*
 * Stage 1 (after the Auto Mouse Layer processor): decide one event.
 * *value may be changed. Fences reaching this stage are also consumed.
 */
static inline enum drag_threshold_result drag_threshold_on_event(struct drag_threshold_state *s,
                                                                 enum drag_threshold_ev ev,
                                                                 bool sync, int32_t *value,
                                                                 int64_t now_ms) {
    switch (ev) {
    case DRAG_THRESHOLD_EV_FENCE:
        if (s->fence_wait && (uint32_t)*value == s->fence_seq) {
            s->fence_wait = false;
        }
        return DRAG_THRESHOLD_STOP;
    case DRAG_THRESHOLD_EV_X: {
        s->pair_x_in_listener = 0;
        enum drag_threshold_pair pair = drag_threshold_decide_x(s, value, now_ms, false);
        drag_threshold_open_pair(s, pair);
        if (sync) {
            // An X-only report (no Y follows) completes the pair by itself.
            s->pair_open = false;
            if (pair == DRAG_THRESHOLD_PAIR_DROP_FIRST &&
                s->phase == DRAG_THRESHOLD_PHASE_FIRST_PAIR) {
                s->phase = DRAG_THRESHOLD_PHASE_HOLD;
            }
        } else if (pair == DRAG_THRESHOLD_PAIR_HOLD && s->acc_x != 0) {
            // Park the whole held X in the listener; Y sends or cancels it.
            *value = drag_threshold_clamp16(s->acc_x);
            s->pair_x_in_listener = *value;
            return DRAG_THRESHOLD_PASS;
        }
        return drag_threshold_finish(s, pair == DRAG_THRESHOLD_PAIR_PASS, sync, value);
    }
    case DRAG_THRESHOLD_EV_Y:
        return drag_threshold_on_y(s, sync, value, now_ms);
    case DRAG_THRESHOLD_EV_WHEEL:
        if (sync) {
            s->pair_open = false;
            s->pair_x_in_listener = 0; // The listener sent everything it held.
        }
        return drag_threshold_finish(s, true, sync, value);
    case DRAG_THRESHOLD_EV_OTHER:
    default:
        if (sync) {
            s->listener_pending = false;
            s->pair_x_in_listener = 0;
        }
        return DRAG_THRESHOLD_PASS;
    }
}

/*
 * One processor placed twice in the listener: stage 0 before the Auto Mouse
 * Layer processor only consumes fences (so a fence never extends the layer),
 * stage 1 after it decides movement (so held-back jitter still extends it).
 */
static inline enum drag_threshold_result
drag_threshold_stage_event(struct drag_threshold_state *s, uint32_t stage,
                           enum drag_threshold_ev ev, bool sync, int32_t *value, int64_t now_ms) {
    if (stage == 0) {
        if (ev != DRAG_THRESHOLD_EV_FENCE) {
            return DRAG_THRESHOLD_PASS;
        }
        return drag_threshold_on_event(s, ev, sync, value, now_ms);
    }
    return drag_threshold_on_event(s, ev, sync, value, now_ms);
}

#endif // ZMK_DRIVER_AZOTEQ_IQS5XX_DRAG_THRESHOLD_LOGIC_H_
