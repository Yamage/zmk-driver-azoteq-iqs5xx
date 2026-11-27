/* SPDX-License-Identifier: MIT */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "scroll_axis.h"

static void check_motion(struct iqs5xx_scroll_axis *axis, int32_t x, int32_t y, int32_t expected_x,
                         int32_t expected_y) {
    iqs5xx_scroll_axis_filter(axis, &x, &y, 175);
    if (x != expected_x || y != expected_y) {
        fprintf(stderr, "expected (%ld, %ld), got (%ld, %ld)\n", (long)expected_x,
                (long)expected_y, (long)x, (long)y);
        exit(EXIT_FAILURE);
    }
}

int main(void) {
    struct iqs5xx_scroll_axis axis = {0};

    check_motion(&axis, 4, -7, 4, -7); // Outside Scroll.
    iqs5xx_scroll_axis_session(&axis, 1);
    check_motion(&axis, 4, -7, 0, 0);
    check_motion(&axis, 4, -8, 0, -15); // Keep the first vertical travel.
    check_motion(&axis, 60, 2, 0, 2);  // A curve does not unlock the stroke.
    check_motion(&axis, 0, 15, 0, 15); // Reversing along the same axis works.

    iqs5xx_scroll_axis_touch(&axis, false);
    check_motion(&axis, -20, 2, -20, 0); // Deliberate horizontal stroke.
    check_motion(&axis, 4, 22, 4, 0);

    iqs5xx_scroll_axis_touch(&axis, false);
    check_motion(&axis, 35, 18, 0, 18); // X boost does not bias the axis decision.

    iqs5xx_scroll_axis_touch(&axis, true);
    check_motion(&axis, 3, 5, 3, 5);   // Bypass even before the lock threshold.
    check_motion(&axis, -8, 17, -8, 17);
    iqs5xx_scroll_axis_touch(&axis, false);
    check_motion(&axis, 7, 7, 0, 0);
    iqs5xx_scroll_axis_touch(&axis, true);
    check_motion(&axis, 1, 3, 1, 3); // Never replay a prior undecided stroke.

    iqs5xx_scroll_axis_session(&axis, 2);
    check_motion(&axis, 3, 6, 3, 6);
    iqs5xx_scroll_axis_session(&axis, 3);
    check_motion(&axis, 10, 15, 0, 15); // New Scroll session starts locked.
    iqs5xx_scroll_axis_session(&axis, 5);
    check_motion(&axis, 40, 2, 40, 0); // Detect release/repress between motion reports.
    puts("Scroll axis tests passed");
    return 0;
}
