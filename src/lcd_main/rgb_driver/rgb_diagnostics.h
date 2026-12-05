#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "esp_lcd_types.h"

#define RGB_DIAGNOSTICS_LIMIT_US (7LL * 60 * 1000000)

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t samples;
    uint32_t eof_expected;
    uint32_t eof_min;
    uint32_t eof_max;
    uint32_t eof_below;
    uint32_t eof_above;
    uint32_t bounce_realignments;
    uint32_t vsync_interval_min_us;
    uint32_t vsync_interval_max_us;
    uint32_t vsync_handler_max_us;
    int64_t last_eof_mismatch_us;
} rgb_diagnostics_t;

esp_err_t rgb_diagnostics_take(esp_lcd_panel_handle_t panel, rgb_diagnostics_t *out);

#ifdef __cplusplus
}
#endif
