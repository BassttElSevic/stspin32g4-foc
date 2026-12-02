#ifndef PROFILER_CONFIG_H
#define PROFILER_CONFIG_H
/* Square-board local service tool. Phase amperes, phase-peak volts, shaft rpm. */
#define PROFILE_LOW_CURRENT_A       0.35f
#define PROFILE_HIGH_CURRENT_A      0.75f
#define PROFILE_AC_BIAS_A           0.43f
#define PROFILE_AC_CURRENT_A        0.65f
#define PROFILE_AC_FEEDFORWARD_V    0.105f
#define PROFILE_STATIC_TRIP_A       1.50f
#define PROFILE_FLUX_SPEED_RPM      500.0f
#define PROFILE_BUTTON_HOLD_MS      5000u
#endif
