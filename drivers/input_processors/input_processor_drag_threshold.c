/*
 * Copyright (c) 2025 Mariano Uvalle
 * SPDX-License-Identifier: MIT
 *
 * Input processor that holds cursor movement back while a mouse button is
 * pressed, so a thumb resting on the trackpad cannot turn a click into a
 * drag. The decisions live in drag_threshold_logic.h (tested on a PC); this
 * file connects them to Zephyr and ZMK: it watches mouse buttons of every
 * input device, routes the listener's events, asks the pointing driver for a
 * fence when a press starts, and keeps the runtime settings.
 *
 * Place it twice in the listener: `<&drag_threshold 0>` before the Auto Mouse
 * Layer processor (consumes fences only) and `<&drag_threshold 1>` after it
 * (decides movement).
 */

#define DT_DRV_COMPAT zmk_input_processor_drag_threshold

#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/input/input.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <drivers/input_processor.h>

#if IS_ENABLED(CONFIG_SETTINGS)
#include <zephyr/settings/settings.h>
#endif

#include <zmk_drag_threshold.h>

#include "drag_threshold_logic.h"

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1,
             "Exactly one zmk,input-processor-drag-threshold instance is supported");
// Button presses and trackpad movement must be handled in queue order on one thread.
BUILD_ASSERT(IS_ENABLED(CONFIG_INPUT_MODE_THREAD),
             "The drag threshold processor needs CONFIG_INPUT_MODE_THREAD");

#define DRAG_HOLD_MS DT_INST_PROP(0, hold_ms)
#define DRAG_DEFAULT_THRESHOLD                                                                     \
    (CLAMP(DT_INST_PROP(0, threshold), DRAG_THRESHOLD_MIN, DRAG_THRESHOLD_MAX) & ~1)
#define DRAG_DEFAULT_CFG (DRAG_DEFAULT_THRESHOLD | DRAG_THRESHOLD_CFG_ENABLED_BIT)

// Written by keymap actions (system work queue), read once per press on the input thread.
static atomic_t drag_cfg = ATOMIC_INIT(DRAG_DEFAULT_CFG);

// Only touched on the input thread.
static struct drag_threshold_state drag_state;

__weak bool zmk_drag_threshold_on_press_start(uint32_t seq) {
    ARG_UNUSED(seq);
    return false;
}

static void drag_threshold_button_cb(struct input_event *evt, void *user_data) {
    ARG_UNUSED(user_data);

    if (evt->type != INPUT_EV_KEY) {
        return;
    }
    int button;
    if (evt->code == INPUT_BTN_TOUCH) {
        button = 0; // ZMK's listener reports touch as button 0.
    } else if (evt->code >= INPUT_BTN_0 && evt->code < INPUT_BTN_0 + DRAG_THRESHOLD_BUTTONS) {
        button = evt->code - INPUT_BTN_0;
    } else {
        return;
    }

    struct drag_threshold_cfg cfg = {.hold_ms = DRAG_HOLD_MS};
    drag_threshold_unpack_cfg((uint32_t)atomic_get(&drag_cfg), &cfg.enabled, &cfg.threshold);
    uint32_t seq =
        drag_threshold_on_button(&drag_state, button, evt->value > 0, k_uptime_get(), cfg);
    if (seq != 0) {
        bool fence = zmk_drag_threshold_on_press_start(seq);
        drag_threshold_set_fence_expected(&drag_state, seq, fence);
    }
}

// NULL device: observe the buttons of every input device (click keys and trackpad).
INPUT_CALLBACK_DEFINE(NULL, drag_threshold_button_cb, NULL);

static enum drag_threshold_ev drag_threshold_classify(const struct input_event *evt) {
    if (evt->type == INPUT_EV_VENDOR_START && evt->code == ZMK_DRAG_THRESHOLD_FENCE) {
        return DRAG_THRESHOLD_EV_FENCE;
    }
    if (evt->type != INPUT_EV_REL) {
        return DRAG_THRESHOLD_EV_OTHER;
    }
    switch (evt->code) {
    case INPUT_REL_X:
        return DRAG_THRESHOLD_EV_X;
    case INPUT_REL_Y:
        return DRAG_THRESHOLD_EV_Y;
    case INPUT_REL_WHEEL:
    case INPUT_REL_HWHEEL:
        return DRAG_THRESHOLD_EV_WHEEL;
    default:
        return DRAG_THRESHOLD_EV_OTHER;
    }
}

static int drag_threshold_handle_event(const struct device *dev, struct input_event *event,
                                       uint32_t param1, uint32_t param2,
                                       struct zmk_input_processor_state *state) {
    ARG_UNUSED(dev);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);

    int32_t value = event->value;
    enum drag_threshold_result res =
        drag_threshold_stage_event(&drag_state, param1, drag_threshold_classify(event),
                                   event->sync, &value, k_uptime_get());
    event->value = value;

    if (res == DRAG_THRESHOLD_REWRITE_X) {
        // Cancel the held X the listener keeps: an unsynced X of -held sends nothing.
        event->type = INPUT_EV_REL;
        event->code = INPUT_REL_X;
        event->sync = 0;
        return ZMK_INPUT_PROC_CONTINUE;
    }
    return res == DRAG_THRESHOLD_STOP ? ZMK_INPUT_PROC_STOP : ZMK_INPUT_PROC_CONTINUE;
}

static struct zmk_input_processor_driver_api drag_threshold_driver_api = {
    .handle_event = drag_threshold_handle_event,
};

struct drag_threshold_record {
    uint8_t enabled;
    uint8_t threshold;
} __packed;

#if IS_ENABLED(CONFIG_SETTINGS)
static void drag_threshold_save_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    struct drag_threshold_record rec;
    bool enabled;
    drag_threshold_unpack_cfg((uint32_t)atomic_get(&drag_cfg), &enabled, &rec.threshold);
    rec.enabled = enabled ? 1 : 0;
    int rc = settings_save_one("iqs5xx_drag/state", &rec, sizeof(rec));
    if (rc) {
        LOG_WRN("Failed to save drag threshold settings: %d", rc);
    }
}

// Runs on the system workqueue so the flash write never stalls input processing.
static K_WORK_DELAYABLE_DEFINE(drag_threshold_save_work, drag_threshold_save_work_handler);

static int drag_threshold_settings_set(const char *name, size_t len, settings_read_cb read_cb,
                                       void *cb_arg) {
    if (!settings_name_steq(name, "state", NULL)) {
        return -ENOENT;
    }

    uint8_t raw[sizeof(struct drag_threshold_record)] = {0};
    int read_len = -EINVAL;
    if (len == sizeof(raw)) {
        read_len = read_cb(cb_arg, raw, sizeof(raw));
        if (read_len < 0) {
            return read_len;
        }
    }

    bool enabled;
    uint8_t threshold;
    if (drag_threshold_parse_settings(len, read_len, raw, &enabled, &threshold) != 0) {
        LOG_WRN("Ignoring saved drag threshold settings (len %d)", (int)len);
        return -EINVAL;
    }
    atomic_set(&drag_cfg, (atomic_val_t)drag_threshold_pack_cfg(enabled, threshold));
    return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(iqs5xx_drag, "iqs5xx_drag", NULL, drag_threshold_settings_set, NULL,
                               NULL);

static int drag_threshold_settings_load(void) { return settings_load_subtree("iqs5xx_drag"); }
SYS_INIT(drag_threshold_settings_load, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
#endif // CONFIG_SETTINGS

static void drag_threshold_schedule_save(void) {
#if IS_ENABLED(CONFIG_SETTINGS)
    k_work_reschedule(&drag_threshold_save_work, K_SECONDS(2));
#endif
}

void zmk_drag_threshold_toggle(void) {
    atomic_val_t old_val, new_val;
    bool enabled;
    uint8_t threshold;
    do {
        old_val = atomic_get(&drag_cfg);
        drag_threshold_unpack_cfg((uint32_t)old_val, &enabled, &threshold);
        new_val = (atomic_val_t)drag_threshold_pack_cfg(!enabled, threshold);
    } while (!atomic_cas(&drag_cfg, old_val, new_val));
    LOG_INF("Drag threshold %s", enabled ? "OFF" : "ON");
    drag_threshold_schedule_save();
}

void zmk_drag_threshold_adjust(int delta) {
    atomic_val_t old_val, new_val;
    bool enabled;
    uint8_t threshold;
    do {
        old_val = atomic_get(&drag_cfg);
        drag_threshold_unpack_cfg((uint32_t)old_val, &enabled, &threshold);
        threshold = drag_threshold_normalize((int)threshold + delta);
        new_val = (atomic_val_t)drag_threshold_pack_cfg(enabled, threshold);
    } while (!atomic_cas(&drag_cfg, old_val, new_val));
    LOG_INF("Drag threshold %u", (unsigned)threshold);
    drag_threshold_schedule_save();
}

void zmk_drag_threshold_reset(void) {
    atomic_set(&drag_cfg, (atomic_val_t)DRAG_DEFAULT_CFG);
    LOG_INF("Drag threshold reset");
    drag_threshold_schedule_save();
}

int zmk_drag_threshold_format_status(char *buf, size_t size) {
    bool enabled;
    uint8_t threshold;
    drag_threshold_unpack_cfg((uint32_t)atomic_get(&drag_cfg), &enabled, &threshold);
    return snprintf(buf, size, "[Drag] %s %upx %ums\n", enabled ? "ON" : "OFF",
                    (unsigned)threshold, (unsigned)DRAG_HOLD_MS);
}

#define DRAG_THRESHOLD_INST(n)                                                                     \
    DEVICE_DT_INST_DEFINE(n, NULL, NULL, NULL, NULL, POST_KERNEL,                                  \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &drag_threshold_driver_api);

DT_INST_FOREACH_STATUS_OKAY(DRAG_THRESHOLD_INST)
