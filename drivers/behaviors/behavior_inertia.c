/*
 * Copyright (c) 2024 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT zmk_behavior_inertia

#include <stdio.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/hci_vs.h>
#include <drivers/behavior.h>
#include <zephyr/logging/log.h>

#include <zmk/behavior.h>
#include <zmk/ble.h>
#include <zmk/battery.h>
#include <zmk/endpoints.h>
#include <zmk/event_manager.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/events/keycode_state_changed.h>
#include <zmk/events/layer_state_changed.h>
#include <zmk/split/central.h>

#include <iqs5xx_inertia.h>

#if IS_ENABLED(CONFIG_ZMK_CRASH_GUARD)
#include <zmk_crash_guard.h>
#endif

#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_SCROLL_SPEED)
#include <zmk_scroll_speed.h>
#endif

#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_DRAG_THRESHOLD)
#include <zmk_drag_threshold.h>
#endif

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

/* Action codes carried in the behavior binding parameter. */
#define INERTIA_TOGGLE 0
#define INERTIA_FRICTION_UP 1
#define INERTIA_FRICTION_DOWN 2
#define INERTIA_MIN_SPEED_UP 3
#define INERTIA_MIN_SPEED_DOWN 4
#define INERTIA_RESET 5
#define INERTIA_BLE_DIAG 6
#define INERTIA_KEYMAP_GUIDE 7
#define INERTIA_ROT_CW 8
#define INERTIA_ROT_CCW 9
#define INERTIA_SCALE_UP 10
#define INERTIA_SCALE_DOWN 11
#define INERTIA_X_SCALE_UP 12
#define INERTIA_X_SCALE_DOWN 13
#define INERTIA_RF_ROBUST_TOGGLE 14
#define INERTIA_SCROLL_SPEED_UP 15
#define INERTIA_SCROLL_SPEED_DOWN 16
#define INERTIA_RECALIBRATE 17
#define INERTIA_DRAG_THRESHOLD_TOGGLE 18
#define INERTIA_DRAG_THRESHOLD_UP 19
#define INERTIA_DRAG_THRESHOLD_DOWN 20
#define INERTIA_SCROLL_FREE 21

/* Tuning step sizes for the adjustable parameters. */
#define INERTIA_FRICTION_STEP 8
#define INERTIA_MIN_SPEED_STEP 2
#define INERTIA_ROT_STEP_DEG 5
#define INERTIA_SCALE_STEP_PCT 10
#define INERTIA_X_SCALE_STEP_PCT 10
#define INERTIA_SCROLL_SPEED_STEP_PCT 10
#define INERTIA_DRAG_THRESHOLD_STEP 2
#define DIAG_TYPE_STEP_MS 12

// Worst case of all diag lines (two BLE links, crash record, all scroll slots) is ~750 bytes.
static char diag_buf[1024];
static const char *diag_active_text;
static size_t diag_pos;
static uint32_t diag_active_keycode;
static bool diag_key_pressed;
static struct k_work_delayable diag_type_work;

static const char keymap_guide_ascii[] =
    "=== My Keyboard Keymap Guide ===\n"
    "Base\n"
    " +[ hold -> L1\n"
    " |  +} hold -> L3\n"
    " +] hold -> L2\n"
    " |  +{ hold -> L3\n"
    " |  +Q hold -> L6\n"
    " |     +R-top1 hold -> L7\n"
    " +Touchpad -> L4\n"
    "    +; hold -> L5 Scroll\n"
    "       +F hold before touch -> free scroll\n"
    ".. = transparent\n"
    "\n"
    "[Base]\n"
    "Q     W     E     R     T     CTRL  | SHFT  Y     U     I     O     P\n"
    "A     S     D     F     G     [/L1  | ]/L2  H     J     K     L     ;\n"
    "Z     X     C     V     B     SPC   | ENT   N     M/Win ,/Alt ./Ctl //Sft\n"
    "\n"
    "[L1 Sym/Num/Arrow]\n"
    "!     @     #     $     %     ..    | SHFT  ^     &     *     '     =\n"
    "1     2     3     4     5     ..    | }/L3  Left  Down  Up    Right :\n"
    "6/Sft 7/Ctl 8/Alt 9     0     ..    | ENT   -     +     (     )     ?\n"
    "\n"
    "[L2 Edit/NumPad/IME]\n"
    "->L6  ..    ..    ..    ..    CTRL  | ..    `     S+INS DEL   BSPC  ESC\n"
    "KP1   KP2   KP3   KP4   KP5   {/L3  | ..    ..    PgDn  PgUp  ..    Alt+`\n"
    "KP6/S KP7/C KP8/A KP9   KP0   TAB   | ..    '     ..    </Alt >/Ctl SHFT\n"
    "\n"
    "[L3 Fn/NumPad Ops]\n"
    "F11   F12   ..    ..    ..    ..    | ..    ~     ..    ..    ..    |\n"
    "F1    F2    F3    F4    F5    ..    | ..    ..    PgDn  PgUp  ..    ..\n"
    "F6    F7    F8    F9    F10   ..    | ..    KP-   KP+   ALT   KP.   \\\n"
    "\n"
    "[L4 Auto Mouse]\n"
    "..    ..    ..    ..    ..    ..    | ..    ..    ..    ..    ..    ..\n"
    "..    ..    ..    ..    ..    [/L1  | ]/L2  ..    ..    ..    ..    Scrl\n"
    "Z/Sft X/Ctl C/Alt ..    ..    ..    | ..    LClk  MClk  RClk  ..    ..\n"
    "\n"
    "[L6 BLE/Studio/Diag]\n"
    "..    ..    ..    ..    Diag  ..    | ->L7  BT0   BT1   BT2   BT3   BT4\n"
    "..    ..    ..    ..    ..    ..    | ..    ..    ..    Guide ..    ..\n"
    "..    ..    ..    ..    ..    ..    | ..    BTCLR OutTg Unlck RFMod ..\n"
    "\n"
    "[L7 Touchpad (Fric=glide, MSpd=flick, Recal=re-init, Rot=angle, Spd=speed, X=horiz%, Scr=scroll/host, Drg=drag threshold)]\n"
    "..    ..    ..    ..    ..    ..    | ..    Fric+ Fric- MSpd+ MSpd- Recal\n"
    "..    ..    Drg-  Drg+  DrgOn ..    | ..    Inert Rot+  Rot-  Spd+  Spd-\n"
    "..    ..    ..    ..    ..    ..    | ..    Reset X+    X-    Scr+  Scr-\n";

static uint32_t char_to_zmk_keycode(char c) {
    if (c >= 'a' && c <= 'z') {
        return ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_A + (c - 'a'));
    }
    if (c >= 'A' && c <= 'Z') {
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_A + (c - 'A')));
    }
    if (c >= '1' && c <= '9') {
        return ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_1_AND_EXCLAMATION + (c - '1'));
    }
    switch (c) {
    case '0':
        return ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_0_AND_RIGHT_PARENTHESIS);
    case ' ':
        return ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_SPACEBAR);
    case '\n':
        return ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_RETURN_ENTER);
    case '-':
        return ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_MINUS_AND_UNDERSCORE);
    case '_':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_MINUS_AND_UNDERSCORE));
    case '=':
        return ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_EQUAL_AND_PLUS);
    case '+':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_EQUAL_AND_PLUS));
    case '[':
        return ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_LEFT_BRACKET_AND_LEFT_BRACE);
    case '{':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_LEFT_BRACKET_AND_LEFT_BRACE));
    case ']':
        return ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_RIGHT_BRACKET_AND_RIGHT_BRACE);
    case '}':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_RIGHT_BRACKET_AND_RIGHT_BRACE));
    case '(':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_9_AND_LEFT_PARENTHESIS));
    case ')':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_0_AND_RIGHT_PARENTHESIS));
    case ':':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_SEMICOLON_AND_COLON));
    case ';':
        return ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_SEMICOLON_AND_COLON);
    case '\'':
        return ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_APOSTROPHE_AND_QUOTE);
    case '"':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_APOSTROPHE_AND_QUOTE));
    case '`':
        return ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_GRAVE_ACCENT_AND_TILDE);
    case '~':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_GRAVE_ACCENT_AND_TILDE));
    case '/':
        return ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_SLASH_AND_QUESTION_MARK);
    case '?':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_SLASH_AND_QUESTION_MARK));
    case '\\':
        return ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_BACKSLASH_AND_PIPE);
    case '|':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_BACKSLASH_AND_PIPE));
    case '%':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_5_AND_PERCENT));
    case '.':
        return ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_PERIOD_AND_GREATER_THAN);
    case '>':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_PERIOD_AND_GREATER_THAN));
    case ',':
        return ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_COMMA_AND_LESS_THAN);
    case '<':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_COMMA_AND_LESS_THAN));
    case '!':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_1_AND_EXCLAMATION));
    case '@':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_2_AND_AT));
    case '#':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_3_AND_HASH));
    case '$':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_4_AND_DOLLAR));
    case '^':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_6_AND_CARET));
    case '&':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_7_AND_AMPERSAND));
    case '*':
        return LS(ZMK_HID_USAGE(HID_USAGE_KEY, HID_USAGE_KEY_KEYBOARD_8_AND_ASTERISK));
    default:
        return 0;
    }
}

#if IS_ENABLED(CONFIG_BT)
static int read_conn_rssi(struct bt_conn *conn, int8_t *rssi_out) {
    uint16_t handle;
    int err = bt_hci_get_conn_handle(conn, &handle);
    if (err) {
        return err;
    }

    struct net_buf *buf =
        bt_hci_cmd_create(BT_HCI_OP_READ_RSSI, sizeof(struct bt_hci_cp_read_rssi));
    if (!buf) {
        return -ENOBUFS;
    }

    struct bt_hci_cp_read_rssi *cp = net_buf_add(buf, sizeof(*cp));
    cp->handle = sys_cpu_to_le16(handle);

    struct net_buf *rsp = NULL;
    err = bt_hci_cmd_send_sync(BT_HCI_OP_READ_RSSI, buf, &rsp);
    if (err) {
        return err;
    }

    struct bt_hci_rp_read_rssi *rp = (void *)rsp->data;
    int8_t rssi = rp->rssi;
    net_buf_unref(rsp);

    if (rssi == BT_HCI_LE_RSSI_NOT_AVAILABLE) {
        return -ENOENT;
    }

    *rssi_out = rssi;
    return 0;
}

static const char *rssi_quality_label(int8_t rssi) {
    if (rssi >= -60) {
        return "Good";
    }
    if (rssi >= -72) {
        return "Fair";
    }
    return "Weak";
}

static void find_split_conn_cb(struct bt_conn *conn, void *user_data) {
    struct bt_conn **out = user_data;
    if (*out != NULL) {
        return;
    }
    struct bt_conn_info info;
    if (bt_conn_get_info(conn, &info) == 0 && info.state == BT_CONN_STATE_CONNECTED &&
        info.role == BT_CONN_ROLE_CENTRAL) {
        *out = bt_conn_ref(conn);
    }
}

static int format_conn_line(char *buf, size_t size, const char *label, struct bt_conn *conn,
                            const char *disconn_note) {
    struct bt_conn_info info;
    if (conn == NULL || bt_conn_get_info(conn, &info) != 0 ||
        info.state != BT_CONN_STATE_CONNECTED) {
        return snprintf(buf, size, "[%s] DISCONNECTED (%s)\n", label, disconn_note);
    }

    uint16_t interval = info.le.interval;
    uint32_t int_x100 = (uint32_t)interval * 125;
    uint32_t hz = interval > 0 ? (800 + interval / 2) / interval : 0;
    uint32_t timeout_ms = (uint32_t)info.le.timeout * 10;

    int8_t rssi = 0;
    if (read_conn_rssi(conn, &rssi) == 0) {
        return snprintf(buf, size,
                        "[%s] RSSI:%ddBm (%s) | Int:%u.%02ums (%uHz, #%u) | Lat:%u | Tmo:%ums\n",
                        label, (int)rssi, rssi_quality_label(rssi), int_x100 / 100, int_x100 % 100,
                        hz, interval, info.le.latency, timeout_ms);
    }
    return snprintf(buf, size,
                    "[%s] RSSI:N/A | Int:%u.%02ums (%uHz, #%u) | Lat:%u | Tmo:%ums\n",
                    label, int_x100 / 100, int_x100 % 100, hz, interval, info.le.latency,
                    timeout_ms);
}

// Host PC link drops since boot, so a 4-5 s input stop can be told apart from a firmware stall.
static uint32_t host_disc_count;
static uint8_t host_disc_reason;
static uint32_t host_disc_uptime_s;

static void host_disc_conn_disconnected(struct bt_conn *conn, uint8_t reason) {
    struct bt_conn_info info;
    if (bt_conn_get_info(conn, &info) != 0 || info.role != BT_CONN_ROLE_PERIPHERAL) {
        return;
    }
    host_disc_count++;
    host_disc_reason = reason;
    host_disc_uptime_s = (uint32_t)(k_uptime_get() / MSEC_PER_SEC);
}

BT_CONN_CB_DEFINE(host_disc_conn_callbacks) = {
    .disconnected = host_disc_conn_disconnected,
};

static const char *host_disc_reason_label(uint8_t reason) {
    switch (reason) {
    case BT_HCI_ERR_CONN_TIMEOUT:
        return "RF timeout";
    case BT_HCI_ERR_REMOTE_USER_TERM_CONN:
        return "PC closed";
    case BT_HCI_ERR_LOCALHOST_TERM_CONN:
        return "KB closed";
    case BT_HCI_ERR_LL_RESP_TIMEOUT:
        return "LL timeout";
    default:
        return "Other";
    }
}

static int format_host_disc_line(char *buf, size_t size) {
    if (host_disc_count == 0) {
        return snprintf(buf, size, "[Host Disc] none since boot\n");
    }
    return snprintf(buf, size, "[Host Disc] n:%u | last:0x%02x (%s) at up:%us\n",
                    host_disc_count, host_disc_reason, host_disc_reason_label(host_disc_reason),
                    host_disc_uptime_s);
}
#endif

struct batt_drain_tracker {
    int64_t start_ms;
    uint8_t start_soc;
    uint8_t last_soc;
};

static struct batt_drain_tracker left_batt_tracker;
static struct batt_drain_tracker right_batt_tracker;

static void batt_tracker_update(struct batt_drain_tracker *t, uint8_t soc) {
    if (soc == 0 || soc > 100) {
        return;
    }
    int64_t now_ms = k_uptime_get();
    /*
     * Record the initial reading, or reset the baseline if the battery was
     * charged (a >= 2% jump over the previous reading or above the baseline;
     * a 1% bounce below start_soc from ADC jitter does not reset the timer).
     */
    if (t->start_soc == 0 || soc > t->start_soc || soc >= (uint8_t)(t->last_soc + 2)) {
        t->start_soc = soc;
        t->start_ms = now_ms;
    }
    t->last_soc = soc;
}

static void format_duration_short(char *buf, size_t size, uint32_t elapsed_s) {
    if (elapsed_s < 60) {
        snprintf(buf, size, "%us", elapsed_s);
    } else if (elapsed_s < 3600) {
        snprintf(buf, size, "%um", elapsed_s / 60);
    } else {
        snprintf(buf, size, "%uh%02um", elapsed_s / 3600, (elapsed_s % 3600) / 60);
    }
}

static void format_batt_entry(char *buf, size_t size, uint8_t soc,
                              const struct batt_drain_tracker *t, int64_t now_ms) {
    if (soc == 0) {
        snprintf(buf, size, "--%%");
        return;
    }
    if (t->start_soc == 0 || now_ms <= t->start_ms) {
        snprintf(buf, size, "%u%% (-0%%/0s)", soc);
        return;
    }
    uint32_t elapsed_s = (uint32_t)((now_ms - t->start_ms) / MSEC_PER_SEC);
    char dur[16];
    format_duration_short(dur, sizeof(dur), elapsed_s);

    if (soc >= t->start_soc || elapsed_s == 0) {
        snprintf(buf, size, "%u%% (-0%%/%s)", soc, dur);
        return;
    }

    uint8_t drop = t->start_soc - soc;
    uint32_t rate_x10 = ((uint32_t)drop * 36000U + elapsed_s / 2U) / elapsed_s;
    snprintf(buf, size, "%u%% (-%u%%/%s, %u.%u%%/h)", soc, drop, dur, rate_x10 / 10U,
             rate_x10 % 10U);
}

static void build_ble_diag_report(char *buf, size_t size) {
    bool is_ble = zmk_endpoint_get_selected().transport == ZMK_TRANSPORT_BLE;
    int profile = 0;
#if IS_ENABLED(CONFIG_ZMK_BLE)
    profile = zmk_ble_active_profile_index();
#endif
    uint8_t right_batt = 0;
#if IS_ENABLED(CONFIG_ZMK_BATTERY_REPORTING)
    right_batt = zmk_battery_state_of_charge();
    batt_tracker_update(&right_batt_tracker, right_batt);
#endif

    struct bt_conn *host_conn = NULL;
    struct bt_conn *split_conn = NULL;
#if IS_ENABLED(CONFIG_ZMK_BLE)
    host_conn = zmk_ble_active_profile_conn();
    bt_conn_foreach(BT_CONN_TYPE_LE, find_split_conn_cb, &split_conn);
#endif

    uint8_t left_batt = 0;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_BLE_CENTRAL_BATTERY_LEVEL_FETCHING)
    if (split_conn != NULL &&
        zmk_split_central_get_peripheral_battery_level(0, &left_batt) == 0 && left_batt > 0) {
        batt_tracker_update(&left_batt_tracker, left_batt);
    } else {
        left_batt = 0;
    }
#endif

    int64_t now_ms = k_uptime_get();
    char left_batt_str[36];
    char right_batt_str[36];
    format_batt_entry(left_batt_str, sizeof(left_batt_str), left_batt, &left_batt_tracker, now_ms);
    format_batt_entry(right_batt_str, sizeof(right_batt_str), right_batt, &right_batt_tracker,
                      now_ms);

    int off = snprintf(buf, size,
                       "=== My Keyboard Status ===\n"
                       "[Out] %s (Profile %d) | [Batt] L:%s / R:%s\n",
                       is_ble ? "BLE" : "USB", profile, left_batt_str, right_batt_str);

#if IS_ENABLED(CONFIG_BT)
    if (off > 0 && (size_t)off < size) {
        off += format_conn_line(buf + off, size - off, "Host PC", host_conn,
                                is_ble ? "No BLE conn" : "USB active");
    }
    if (off > 0 && (size_t)off < size) {
        off += format_conn_line(buf + off, size - off, "Left KB", split_conn, "Scanning!");
    }
    if (off > 0 && (size_t)off < size) {
        off += format_host_disc_line(buf + off, size - off);
    }
    if (host_conn != NULL) {
        bt_conn_unref(host_conn);
    }
    if (split_conn != NULL) {
        bt_conn_unref(split_conn);
    }
#endif

    if (off > 0 && (size_t)off < size) {
        off += iqs5xx_format_status(buf + off, size - off);
    }

#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_SCROLL_SPEED)
    if (off > 0 && (size_t)off < size) {
        off += zmk_scroll_speed_format_status(buf + off, size - off);
    }
#endif

#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_DRAG_THRESHOLD)
    if (off > 0 && (size_t)off < size) {
        off += zmk_drag_threshold_format_status(buf + off, size - off);
    }
#endif

#if IS_ENABLED(CONFIG_ZMK_CRASH_GUARD)
    if (off > 0 && (size_t)off < size) {
        off += zmk_crash_guard_format(buf + off, size - off);
    }
#endif
}

static bool stop_active_typing_if_running(void) {
    bool was_running = k_work_delayable_is_pending(&diag_type_work) || diag_key_pressed ||
                       (diag_active_text != NULL && diag_active_text[diag_pos] != '\0');
    k_work_cancel_delayable(&diag_type_work);
    if (diag_key_pressed) {
        raise_zmk_keycode_state_changed_from_encoded(diag_active_keycode, false, k_uptime_get());
        diag_key_pressed = false;
    }
    diag_active_text = NULL;
    diag_pos = 0;
    return was_running;
}

static void start_text_typing(const char *text) {
    if (stop_active_typing_if_running()) {
        return;
    }
    diag_active_text = text;
    diag_pos = 0;
    k_work_schedule(&diag_type_work, K_MSEC(80));
}

static void diag_type_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    if (diag_key_pressed) {
        raise_zmk_keycode_state_changed_from_encoded(diag_active_keycode, false, k_uptime_get());
        diag_key_pressed = false;
        if (diag_active_text == NULL || diag_active_text[diag_pos] == '\0') {
            diag_active_text = NULL;
            return;
        }
        k_work_schedule(&diag_type_work, K_MSEC(DIAG_TYPE_STEP_MS));
        return;
    }

    if (diag_active_text == NULL) {
        return;
    }

    while (diag_active_text[diag_pos] != '\0') {
        uint32_t kc = char_to_zmk_keycode(diag_active_text[diag_pos++]);
        if (kc == 0) {
            continue;
        }
        diag_active_keycode = kc;
        diag_key_pressed = true;
        raise_zmk_keycode_state_changed_from_encoded(kc, true, k_uptime_get());
        k_work_schedule(&diag_type_work, K_MSEC(DIAG_TYPE_STEP_MS));
        return;
    }
    diag_active_text = NULL;
}

static void start_ble_diag_typing(void) {
    if (stop_active_typing_if_running()) {
        return;
    }
    build_ble_diag_report(diag_buf, sizeof(diag_buf));
    diag_active_text = diag_buf;
    diag_pos = 0;
    k_work_schedule(&diag_type_work, K_MSEC(80));
}

static int on_keymap_binding_pressed(struct zmk_behavior_binding *binding,
                                     struct zmk_behavior_binding_event event) {
    switch (binding->param1) {
    case INERTIA_SCROLL_FREE:
        iqs5xx_scroll_free_set(true);
        break;
    case INERTIA_TOGGLE:
        iqs5xx_inertia_toggle();
        break;
    case INERTIA_FRICTION_UP:
        iqs5xx_inertia_adjust_friction(INERTIA_FRICTION_STEP);
        break;
    case INERTIA_FRICTION_DOWN:
        iqs5xx_inertia_adjust_friction(-INERTIA_FRICTION_STEP);
        break;
    case INERTIA_MIN_SPEED_UP:
        iqs5xx_inertia_adjust_min_speed(INERTIA_MIN_SPEED_STEP);
        break;
    case INERTIA_MIN_SPEED_DOWN:
        iqs5xx_inertia_adjust_min_speed(-INERTIA_MIN_SPEED_STEP);
        break;
    case INERTIA_RESET:
        iqs5xx_inertia_reset();
#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_SCROLL_SPEED)
        zmk_scroll_speed_reset_current();
#endif
#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_DRAG_THRESHOLD)
        zmk_drag_threshold_reset();
#endif
        break;
    case INERTIA_BLE_DIAG:
        start_ble_diag_typing();
        break;
    case INERTIA_KEYMAP_GUIDE:
        start_text_typing(keymap_guide_ascii);
        break;
    case INERTIA_ROT_CW:
        iqs5xx_adjust_rotation(INERTIA_ROT_STEP_DEG);
        break;
    case INERTIA_ROT_CCW:
        iqs5xx_adjust_rotation(-INERTIA_ROT_STEP_DEG);
        break;
    case INERTIA_SCALE_UP:
        iqs5xx_adjust_cursor_scale(INERTIA_SCALE_STEP_PCT);
        break;
    case INERTIA_SCALE_DOWN:
        iqs5xx_adjust_cursor_scale(-INERTIA_SCALE_STEP_PCT);
        break;
    case INERTIA_X_SCALE_UP:
        iqs5xx_adjust_x_scale(INERTIA_X_SCALE_STEP_PCT);
        break;
    case INERTIA_X_SCALE_DOWN:
        iqs5xx_adjust_x_scale(-INERTIA_X_SCALE_STEP_PCT);
        break;
    case INERTIA_RF_ROBUST_TOGGLE:
        iqs5xx_toggle_rf_robust_mode();
        break;
    case INERTIA_RECALIBRATE:
        iqs5xx_recalibrate();
        break;
#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_SCROLL_SPEED)
    case INERTIA_SCROLL_SPEED_UP:
        zmk_scroll_speed_adjust(INERTIA_SCROLL_SPEED_STEP_PCT);
        break;
    case INERTIA_SCROLL_SPEED_DOWN:
        zmk_scroll_speed_adjust(-INERTIA_SCROLL_SPEED_STEP_PCT);
        break;
#endif
#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_DRAG_THRESHOLD)
    case INERTIA_DRAG_THRESHOLD_TOGGLE:
        zmk_drag_threshold_toggle();
        break;
    case INERTIA_DRAG_THRESHOLD_UP:
        zmk_drag_threshold_adjust(INERTIA_DRAG_THRESHOLD_STEP);
        break;
    case INERTIA_DRAG_THRESHOLD_DOWN:
        zmk_drag_threshold_adjust(-INERTIA_DRAG_THRESHOLD_STEP);
        break;
#endif
    default:
        LOG_WRN("Unknown inertia action %d", binding->param1);
        return -ENOTSUP;
    }
    return ZMK_BEHAVIOR_OPAQUE;
}

static int on_keymap_binding_released(struct zmk_behavior_binding *binding,
                                      struct zmk_behavior_binding_event event) {
    if (binding->param1 == INERTIA_SCROLL_FREE) {
        iqs5xx_scroll_free_set(false);
    }
    return ZMK_BEHAVIOR_OPAQUE;
}

static const struct behavior_driver_api behavior_inertia_driver_api = {
    .binding_pressed = on_keymap_binding_pressed,
    .binding_released = on_keymap_binding_released,
};

static int behavior_inertia_init(const struct device *dev) {
    ARG_UNUSED(dev);
    k_work_init_delayable(&diag_type_work, diag_type_work_handler);
    return 0;
}

BEHAVIOR_DT_INST_DEFINE(0, behavior_inertia_init, NULL, NULL, NULL, POST_KERNEL,
                        CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &behavior_inertia_driver_api);

// A glide started under one layer (e.g. Scroll) must not carry on as another action
// (cursor movement) after that layer changes.
static int inertia_layer_state_listener(const zmk_event_t *eh) {
    const struct zmk_layer_state_changed *layer = as_zmk_layer_state_changed(eh);
    iqs5xx_scroll_layer_changed(layer->layer, layer->state);
    iqs5xx_inertia_stop();
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(behavior_inertia_layer, inertia_layer_state_listener);
ZMK_SUBSCRIPTION(behavior_inertia_layer, zmk_layer_state_changed);

#if IS_ENABLED(CONFIG_ZMK_BATTERY_REPORTING)
static int inertia_battery_state_listener(const zmk_event_t *eh) {
    const struct zmk_battery_state_changed *batt_ev = as_zmk_battery_state_changed(eh);
    if (batt_ev != NULL) {
        batt_tracker_update(&right_batt_tracker, batt_ev->state_of_charge);
        return ZMK_EV_EVENT_BUBBLE;
    }
#if IS_ENABLED(CONFIG_ZMK_SPLIT_BLE_CENTRAL_BATTERY_LEVEL_FETCHING)
    const struct zmk_peripheral_battery_state_changed *periph_ev =
        as_zmk_peripheral_battery_state_changed(eh);
    if (periph_ev != NULL && periph_ev->source == 0) {
        batt_tracker_update(&left_batt_tracker, periph_ev->state_of_charge);
        return ZMK_EV_EVENT_BUBBLE;
    }
#endif
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(behavior_inertia_battery, inertia_battery_state_listener);
ZMK_SUBSCRIPTION(behavior_inertia_battery, zmk_battery_state_changed);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_BLE_CENTRAL_BATTERY_LEVEL_FETCHING)
ZMK_SUBSCRIPTION(behavior_inertia_battery, zmk_peripheral_battery_state_changed);
#endif
#endif

bool iqs5xx_is_ble_transport(void) {
    return zmk_endpoint_get_selected().transport == ZMK_TRANSPORT_BLE;
}

#if IS_ENABLED(CONFIG_ZMK_BLE) && IS_ENABLED(CONFIG_ZMK_POINTING)
// Not in a ZMK header: defined non-static by K_MSGQ_DEFINE in zmk/app/src/hog.c (pinned revision).
extern struct k_msgq zmk_hog_mouse_msgq;

uint32_t iqs5xx_ble_mouse_queue_used(void) { return k_msgq_num_used_get(&zmk_hog_mouse_msgq); }

int iqs5xx_ble_conn_interval_ms(void) {
    struct bt_conn *conn = zmk_ble_active_profile_conn();
    if (conn == NULL) {
        return 0;
    }
    struct bt_conn_info info;
    int ms = 0;
    if (bt_conn_get_info(conn, &info) == 0 && info.state == BT_CONN_STATE_CONNECTED) {
        ms = DIV_ROUND_UP((int)info.le.interval * 5, 4);
    }
    bt_conn_unref(conn);
    return ms;
}
#endif

#if IS_ENABLED(CONFIG_BT) && defined(BT_HCI_OP_VS_WRITE_TX_POWER_LEVEL)
static void set_handle_tx_power(uint8_t handle_type, uint16_t handle, int8_t dbm) {
    struct net_buf *buf = bt_hci_cmd_create(BT_HCI_OP_VS_WRITE_TX_POWER_LEVEL,
                                            sizeof(struct bt_hci_cp_vs_write_tx_power_level));
    if (!buf) {
        return;
    }
    struct bt_hci_cp_vs_write_tx_power_level *cp = net_buf_add(buf, sizeof(*cp));
    cp->handle_type = handle_type;
    cp->handle = sys_cpu_to_le16(handle);
    cp->tx_power_level = dbm;

    struct net_buf *rsp = NULL;
    if (bt_hci_cmd_send_sync(BT_HCI_OP_VS_WRITE_TX_POWER_LEVEL, buf, &rsp) == 0 && rsp != NULL) {
        net_buf_unref(rsp);
    }
}

static void apply_conn_tx_power_cb(struct bt_conn *conn, void *user_data) {
    int8_t dbm = *(const int8_t *)user_data;
    struct bt_conn_info info;
    if (bt_conn_get_info(conn, &info) != 0 || info.state != BT_CONN_STATE_CONNECTED) {
        return;
    }
    uint16_t handle;
    if (bt_hci_get_conn_handle(conn, &handle) == 0) {
        set_handle_tx_power(BT_HCI_VS_LL_HANDLE_TYPE_CONN, handle, dbm);
    }
}

void iqs5xx_apply_rf_power(bool robust) {
    int8_t dbm = robust ? 8 : 4;
    set_handle_tx_power(BT_HCI_VS_LL_HANDLE_TYPE_ADV, 0, dbm);
    bt_conn_foreach(BT_CONN_TYPE_LE, apply_conn_tx_power_cb, &dbm);
}

static void rf_tx_power_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    iqs5xx_apply_rf_power(iqs5xx_is_rf_robust_mode());
}

static K_WORK_DEFINE(rf_tx_power_work, rf_tx_power_work_handler);

static void rf_conn_connected(struct bt_conn *conn, uint8_t err) {
    ARG_UNUSED(conn);
    if (err != 0) {
        return;
    }
    // Run the synchronous HCI TX power command on the system workqueue rather
    // than inside the BLE connection callback (BT RX thread).
    k_work_submit(&rf_tx_power_work);
}

BT_CONN_CB_DEFINE(rf_power_conn_callbacks) = {
    .connected = rf_conn_connected,
};
#else
void iqs5xx_apply_rf_power(bool robust) { ARG_UNUSED(robust); }
#endif

