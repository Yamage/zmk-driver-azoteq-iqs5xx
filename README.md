# ZMK driver for Azoteq IQS5XX trackpads

## Compatibility

This driver should work with any IQS5XX based trackpad. However, it has only been tested and known to work with the following models:

- TPS43 (Reached EOL)
- TPS65 (Reached EOL) per @Mac10goesBRRRT

Feel free to send a pull request if you test with any of the following models:

- TPR40
- TPR48
- TPR54
- TPE60
- TPE48
- TPS48

## Supported features

- Trackpad movement.
- Single finger tap: Reported as a left click.
- Two finger tap: Reported as a right click.
- Press and hold: Reported as a continuos left click (allows click and drag).
- Vertical scroll.
- Horizontal scroll.

## Crash guard (optional)

`CONFIG_ZMK_CRASH_GUARD=y` replaces Zephyr's default fatal error handler, which
halts the MCU forever (a split central then stops both halves until it is
power-cycled), with one that records the failure and reboots:

- **Fatal errors** (CPU fault, stack overflow, kernel oops such as a Bluetooth
  assert): reason, faulting thread, PC/LR, CFSR and fault address.
- **Hangs** (`CONFIG_ZMK_CRASH_GUARD_WATCHDOG`, default on): the system work
  queue and the trackpad work queue feed a task watchdog. A queue that does not
  run for `CONFIG_ZMK_CRASH_GUARD_WATCHDOG_TIMEOUT_MS` (5 s) is recorded with its
  state, the object it waits on, and the thread/PC that was running.
- **Blocked interrupts**: the hardware watchdog backs the task watchdog
  (`CONFIG_ZMK_CRASH_GUARD_HW_WATCHDOG`); such a reset is detected from the
  reset cause, without details.

The record is kept in RAM that survives the soft reset, then saved to settings
with a crash counter. `zmk_crash_guard_format()` prints it; the
`INERTIA_BLE_DIAG` behavior action appends it to its report, e.g.:

```
[Boot] Software reset (after crash)
[Crash] #1 Stack overflow in iqs5xx | up:1832s
  PC:0x00054c94 LR:0x00054c01 CFSR:0x00000000
```

Resolve PC/LR (and a hang's `wait:` address) with the matching `zmk.elf`, e.g.
`arm-zephyr-eabi-addr2line -f -e zmk.elf 0x00054c94` or `arm-zephyr-eabi-nm -n`.

If a bootloader runs between the reset and the application, keep the record out
of its RAM: reserve a block outside Zephyr's RAM and point the chosen
`zmk,crash-guard-ram` node at it (otherwise a `__noinit` variable is used):

```
/ {
    chosen { zmk,crash-guard-ram = &crash_guard_ram; };
    crash_guard_ram: crash-guard-ram@2003c000 { reg = <0x2003c000 0x100>; };
};
&sram0 { reg = <0x20000000 DT_SIZE_K(240)>; };
```

## Per-host scroll speed (optional)

The `zmk,input-processor-scroll-speed` input processor scales scroll events by a
percentage kept separately for USB and for each BLE profile (default 100%,
10% to 300%), so a host whose apps scroll a long way per wheel notch (e.g. a
phone on its own BLE profile) can be slowed down without affecting the others.
The values persist to flash. Adjust the active host with the
`zmk,behavior-inertia` actions `15` (+10%) and `16` (-10%); the reset action
(`5`) also restores the active host to 100%, and `INERTIA_BLE_DIAG` reports all
values.

```
/ {
    scroll_speed: scroll_speed {
        compatible = "zmk,input-processor-scroll-speed";
        #input-processor-cells = <0>;
        track-remainders;
    };
};

/* Put it after the processor that produces the scroll events. */
input-processors = <&zip_xy_to_scroll_mapper>, <&scroll_speed>;
```

## Drag threshold (optional)

With a thumb resting on the trackpad, pressing a click key often moves the
thumb a little, and the host turns the click into a drag (text selection,
dragged links or files). The `zmk,input-processor-drag-threshold` input
processor holds cursor movement back while any mouse button is pressed:

- When the movement held since the press reaches `threshold` counts
  (max of |X| and |Y|), it is sent together and later movement passes, so a
  deliberate drag ends where the thumb moved.
- When the button has been held for `hold-ms` first, the held movement is
  dropped and later movement passes (press, wait, then drag a few pixels).
- When all buttons are released before either, the held movement is dropped:
  the host sees a plain click.
- Scroll events always pass. A session covers all buttons, from the first
  press to the last release; settings changed during a press apply to the next.

Enable/disable and the threshold (2 to 30, step 2) persist to flash under
`iqs5xx_drag/state`. `zmk,behavior-inertia` actions: `18` toggles, `19` raises
and `20` lowers the threshold; the reset action (`5`) restores enabled and the
devicetree threshold; `INERTIA_BLE_DIAG` reports e.g. `[Drag] ON 10px 250ms`.

```
/ {
    drag_threshold: drag_threshold {
        compatible = "zmk,input-processor-drag-threshold";
        #input-processor-cells = <1>;
        threshold = <10>; /* counts after the scaler */
        hold-ms = <250>;
    };
};

/* Stage 0 before the Auto Mouse Layer processor, stage 1 after it. */
input-processors = <&zip_xy_scaler 1 4>, <&drag_threshold 0>,
                   <&zip_temp_layer 4 2000>, <&drag_threshold 1>;
```

Stage 0 only consumes the trackpad's fence events (below), so a fence never
extends the Auto Mouse Layer. Stage 1 decides the movement after the layer
processor, so held-back jitter still keeps the layer alive.

### Fence contract with the pointing driver

Movement produced before a press (a glide, or deltas this driver holds back for
the BLE connection interval) can reach the input thread after the press. When
an enabled press starts, the processor calls
`bool zmk_drag_threshold_on_press_start(uint32_t seq)` on the input thread
(declared in `include/zmk_drag_threshold.h`). The weak default returns `false`;
the processor then only drops the first movement pair after the press. This
driver overrides it: it queues work on the trackpad work queue that stops the
glide, drops the unsent coalesced deltas, and reports one fence event
(`INPUT_EV_VENDOR_START`, code `ZMK_DRAG_THRESHOLD_FENCE`, value `seq`). All
cursor output runs on that queue and the input queue is handled in order, so
every movement before the fence is pre-press movement and is dropped. Fences
with an old `seq` are ignored, and the processor stops waiting after 500 ms.
As a result, with the processor enabled a click also stops the glide.

Requires `CONFIG_INPUT_MODE_THREAD` (the Zephyr default).

## Scroll axis lock

For a ZMK layer that maps trackpad X/Y to wheel events, set
`scroll-axis-lock-layer` on the trackpad to that layer ID. The driver locks
each touch to one axis after a short initial movement, favoring vertical.
Bind `zmk,behavior-inertia` action `21` on the scroll layer to bypass the lock:
its held state is sampled when a touch begins, so changes during a touch only
affect the next one. This does not change regular cursor motion or the scroll
scaler. Leaving the property unset preserves the original two-axis behavior.

### Known limits

- While the movement is held, each X is passed into the listener unsynced
  (the listener keeps it) and the pair's Y either sends it together with Y
  when the gate opens, or is rewritten into an unsynced X of the opposite
  value that cancels it without a report. So a drag that first reaches the
  threshold vertically still ends where the thumb moved. Only pressing the
  scroll key between the X and Y of one report (microseconds) can let held
  movement out with the wheel.
- The press time is taken when the input thread handles the press; a stalled
  BLE send (up to 100 ms) delays it and lengthens the wait for a fine drag.
- The threshold is in counts after the scaler. With Windows pointer speed at
  the default (10/20) and "Enhance pointer precision" off, one count is one
  pixel.

### Design notes

- **Hold movement in an input processor, not in the driver or by lowering
  sensitivity.** Button presses and trackpad movement are handled in queue
  order on one input thread, so the processor knows exactly which movement
  came after a press, and it follows the scroll speed processor's pattern.
  Lowering sensitivity only makes misfires rarer (some apps react to 1 px) and
  slows normal use; separate click-only and drag keys would remove the
  press-and-drag gesture; deciding in the driver sees the press later than the
  input thread, so jitter right after it slips through.
- **Separate pre-press and post-press movement with a fence.** Dropping only
  the first pair after the press leaks when two or more pairs are already
  queued (glide, BLE hold-back); timestamping movement would need changes to
  Zephyr's input events. The fence relies only on queue order.
- **Stop the glide on click (when enabled).** Without it, a click during a
  glide receives several glide reports while held and becomes a drag. Undoing
  it later is costly because the fence contract spans the driver and the
  processor (and the keyboard config).

### Tests

The decision logic (`drivers/input_processors/drag_threshold_logic.h`) has no
Zephyr dependency and is tested on a PC with a small model of ZMK's input
listener:

```
gcc -Wall -Wextra -I drivers/input_processors tests/drag_threshold/drag_threshold_logic_test.c -o drag_threshold_test
./drag_threshold_test
```

## Usage

- Specify a node with the "azoteq,iqs5xx" compatible inside an i2c node in your keyboard overlay.
- Reference it from an input listener:

```
/ {
    tps43_input: tps43_input {
        compatible = "zmk,input-listener";
        device = <&tps43>;
    };
};

&arduino_i2c {
    status = "okay";
    tps43: iqs5xx@74 {
        status = "okay";
        compatible = "azoteq,iqs5xx";
        reg = <0x74>;

        reset-gpios = <&arduino_header 14 GPIO_ACTIVE_LOW>;
        rdy-gpios = <&arduino_header 15 GPIO_ACTIVE_HIGH>;

        /*
         * Potentially non-exhaustive list of configuration options.
         * See: dts/bindings/input/azoteq,iqs5xx-common.yaml for a full list.
         */
        one-finger-tap;
        press-and-hold;
        press-and-hold-time = <250>;
        two-finger-tap;

        scroll;
        natural-scroll-y;
        natural-scroll-x;

        bottom-beta = <5>;
        stationary-threshold = <5>;

        switch-xy;
    };
};
```

