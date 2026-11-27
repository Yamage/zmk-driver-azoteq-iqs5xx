/*
 * Copyright (c) 2025 Mariano Uvalle
 * SPDX-License-Identifier: MIT
 *
 * Runtime control API and driver contract for the drag threshold input
 * processor (compatible "zmk,input-processor-drag-threshold"). While a mouse
 * button is held, cursor movement is held back until it reaches the threshold
 * or the button has been held for hold-ms, so a thumb resting on the trackpad
 * does not turn a click into a drag.
 */

#ifndef ZMK_DRIVER_AZOTEQ_IQS5XX_DRAG_THRESHOLD_H_
#define ZMK_DRIVER_AZOTEQ_IQS5XX_DRAG_THRESHOLD_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Code of the fence event: type INPUT_EV_VENDOR_START, value = the press
 * number passed to zmk_drag_threshold_on_press_start(), sync = false.
 */
#define ZMK_DRAG_THRESHOLD_FENCE 0x0d71

/*
 * Called once on the input thread when a press session (all buttons up ->
 * first button down) starts with the processor enabled. The default (weak)
 * definition returns false; the processor then drops only the first movement
 * pair after the press.
 *
 * A pointing driver may override it. It must not block or do heavy work here:
 * only queue work on its own work queue. Returning true promises that the
 * driver stops any movement produced before the press (glide, unsent
 * coalesced deltas), sends or drops it, and then reports exactly one fence
 * event carrying seq from its own device. Movement that reaches the processor
 * before that fence is treated as pre-press movement and dropped. If the fence
 * does not arrive within 500 ms the processor stops waiting.
 */
bool zmk_drag_threshold_on_press_start(uint32_t seq);

// Turn the processor on or off (persisted).
void zmk_drag_threshold_toggle(void);

// Change the threshold by delta counts, clamped to 2..30 and kept even (persisted).
void zmk_drag_threshold_adjust(int delta);

// Restore enabled and the devicetree threshold (persisted).
void zmk_drag_threshold_reset(void);

// Format a single-line summary, e.g. "[Drag] ON 10px 250ms\n".
int zmk_drag_threshold_format_status(char *buf, size_t size);

#ifdef __cplusplus
}
#endif

#endif // ZMK_DRIVER_AZOTEQ_IQS5XX_DRAG_THRESHOLD_H_
