/* SPDX-License-Identifier: MIT */

#ifndef IQS5XX_SCROLL_AXIS_H_
#define IQS5XX_SCROLL_AXIS_H_

#include <stdbool.h>
#include <stdint.h>

enum iqs5xx_scroll_axis_mode {
    IQS5XX_SCROLL_AXIS_OFF,
    IQS5XX_SCROLL_AXIS_UNDECIDED,
    IQS5XX_SCROLL_AXIS_VERTICAL,
    IQS5XX_SCROLL_AXIS_HORIZONTAL,
    IQS5XX_SCROLL_AXIS_FREE,
};

struct iqs5xx_scroll_axis {
    uint32_t session;
    enum iqs5xx_scroll_axis_mode mode;
    int32_t x;
    int32_t y;
};

static inline void iqs5xx_scroll_axis_touch(struct iqs5xx_scroll_axis *axis, bool free) {
    axis->x = 0;
    axis->y = 0;
    if (axis->session & 1) {
        axis->mode = free ? IQS5XX_SCROLL_AXIS_FREE : IQS5XX_SCROLL_AXIS_UNDECIDED;
    } else {
        axis->mode = IQS5XX_SCROLL_AXIS_OFF;
    }
}

static inline bool iqs5xx_scroll_axis_session(struct iqs5xx_scroll_axis *axis, uint32_t session) {
    if (session == axis->session) {
        return false;
    }
    axis->session = session;
    iqs5xx_scroll_axis_touch(axis, false);
    return true;
}

static inline void iqs5xx_scroll_axis_filter(struct iqs5xx_scroll_axis *axis, int32_t *x, int32_t *y,
                                            uint16_t x_scale_pct) {
    if (axis->mode == IQS5XX_SCROLL_AXIS_UNDECIDED) {
        axis->x += *x;
        axis->y += *y;
        int32_t abs_x = axis->x < 0 ? -axis->x : axis->x;
        int32_t abs_y = axis->y < 0 ? -axis->y : axis->y;

        // Decide below one wheel notch so the initial movement can still count.
        if (abs_x < 12 && abs_y < 12) {
            *x = 0;
            *y = 0;
            return;
        }

        // Require 1.5:1 horizontal motion, before the user's X gain is applied.
        axis->mode = (int64_t)abs_x * 200 > (int64_t)abs_y * x_scale_pct * 3
                         ? IQS5XX_SCROLL_AXIS_HORIZONTAL
                         : IQS5XX_SCROLL_AXIS_VERTICAL;
        *x = axis->x;
        *y = axis->y;
    }
    if (axis->mode == IQS5XX_SCROLL_AXIS_VERTICAL) {
        *x = 0;
    } else if (axis->mode == IQS5XX_SCROLL_AXIS_HORIZONTAL) {
        *y = 0;
    }
}

#endif // IQS5XX_SCROLL_AXIS_H_
