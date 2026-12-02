#pragma once
/* Peak probe voltage per stationary alpha/beta vector. */
#define RHFI_PROBE_V 0.55f
#define RHFI_ACQUIRE_SWEEPS 24u
#define RHFI_ACQUIRE_RETRIES 1u
/* Phase protection is supplied by the board profile. */
#define RHFI_BENCH_IQ_A 1.0f
#define RHFI_SPEED_START_IQ_A 0.25f
#define RHFI_SPEED_START_MAX_S 0.060f
#define RHFI_SPEED_HSO_MIN_RPM 20.0f
#define RHFI_SPEED_HSO_MIN_EMF_V 0.030f
#define RHFI_BENCH_DRIVE_MS 500u
#define RHFI_USE_D_PULSE 1
#define RHFI_POLARITY_A 1.5f
/* MN501-S, 2 milliohm board. Inverse-H gains, signed stator harmonics 1 and 3.
 * Fit once from the matchedB and pairedQ calibration series. */
#define RHFI_POLE_FIT { .q_weight=.18561f,.cross_weight=-.23280f, \
    .stator={1294.85f,-625.74f,-247.62f,-400.23f} }
#define RHFI_TRACK_BIAS_A 3.0f
#define RHFI_TRACK_BANDWIDTH_RAD_S 100.0f
#define RHFI_RUN_QUALIFY_WINDOWS 8u
/* Bench current-only operating limits. Speed is used for time projection. */
#define RHFI_RUN_MAX_RPM 100.0f
#define RHFI_RUN_MAX_IQ_A 1.0f
#ifdef CONTINUOUS_HFI
#define RHFI_TRACE_ROWS 128u
#else
#define RHFI_TRACE_ROWS 160u
#endif
#define RHFI_MAX_IQ_A 6.0f
#define RHFI_LOAD_BIAS_SETTLE_S 0.040f
#define RHFI_LOAD_START_IQ_A 1.0f
/* Bench adaptive start. Torque request grows only while the angle is qualified. */
/* Initial Iq, plateau before ramping, ramp rate and cap apply only to request 13. */
#define RHFI_ADAPT_INITIAL_A 0.0f
#define RHFI_ADAPT_INITIAL_HOLD_S 0.0f
#define RHFI_ADAPT_RAMP_A_PER_S 10.0f
#define RHFI_ADAPT_LIMIT_A 12.0f
#define RHFI_ADAPT_LIMIT_HOLD_S 0.150f
#define RHFI_ADAPT_TIMEOUT_S 1.500f
#define RHFI_ADAPT_CONFIRM_S 0.018f
#define RHFI_ADAPT_MIN_RPM 20.0f
#define RHFI_ADAPT_MIN_EMF_V 0.060f
#define RHFI_ADAPT_EMF_MAX_AGE_S 0.008f
/* Bench position hold. Gains use mechanical radians and output phase-peak A. */
#define RHFI_HOLD_KP_A_PER_RAD 28.0f
#define RHFI_HOLD_KI_A_PER_RAD_S 34.0f
#define RHFI_HOLD_KD_A_S_PER_RAD 0.12f
#define RHFI_HOLD_D_FILTER_S 0.018f
#define RHFI_HOLD_IQ_A 1.6f
#define RHFI_HOLD_TEST_MS 20000u
