#ifndef PROJECT_STARTUP_CONFIG_H
#define PROJECT_STARTUP_CONFIG_H
#include "board_config.h"
#define STARTUP_DEFAULT_ANGLE_SOURCE 3u
#define STARTUP_IF_ID_A 0.75f
#define STARTUP_IF_IQ_A 3.00f
#define STARTUP_IF_HANDOFF_RPM 90.0f
#define STARTUP_IF_ACCEL_RPM_S 600.0f /* Mechanical rpm per second. */
#define STARTUP_IF_STABLE_S 0.075f
#define STARTUP_IF_BLEND_S 0.050f /* Angle blend after the observer qualifies, in seconds. */
/* Mechanical speed difference allowed in REVUP and BLEND: fixed + fraction of |I/f speed|. */
#define STARTUP_IF_HSO_SPEED_DELTA_RPM 25.0f
#define STARTUP_IF_HSO_SPEED_DELTA_RATIO 0.15f
/* BLEND only. Zero hold time restores immediate fallback to I/f. */
#define STARTUP_IF_HSO_BLEND_MARGIN_RPM 3.0f
#define STARTUP_IF_HSO_BLEND_HOLD_MS 3.0f
#define STARTUP_IF_ID_RELEASE_A_PER_S 20.0f /* Post-blend Id slew. Zero selects immediate handoff. */
#define STARTUP_IF_TIMEOUT_S 8.5f
#define STARTUP_IF_EXTRA_WAIT_S 2.0f /* Extra plateau time after the normal HSO acquisition limit. */
#define STARTUP_DIRECTION 1 /* Fallback for Id-only command; Iq/speed sign otherwise selects direction. */
#define STARTUP_ALIGN_CURRENT_A 0.75f
#define STARTUP_ALIGN_RAMP_S 0.10f
#define STARTUP_ALIGN_MIN_S 0.20f
#define STARTUP_ALIGN_STABLE_S 0.08f
#define STARTUP_ALIGN_TIMEOUT_S 0.85f
#define STARTUP_ALIGN_TOLERANCE_A 0.40f
#define STARTUP_REVUP_CURRENT_RAMP_S 0.30f
#define STARTUP_LOSS_TIMEOUT_S 0.12f
#define STARTUP_BOOTSTRAP_MS BOARD_BOOTSTRAP_MS
#define STARTUP_OUTPUT_SETTLE_MS BOARD_OUTPUT_SETTLE_MS
#endif
