#ifndef TOOLS_SLIDING_SPEED_H
#define TOOLS_SLIDING_SPEED_H
#include <stdbool.h>

typedef struct {
    float switching_a, boundary_rad_s, lead_s, acceleration_filter_s;
    float load_rate_a_s, load_limit_a;
} SlidingSpeedConfig;

typedef struct {
    float previous_speed, acceleration, load_a, load_step_a, request_a, entry_offset_a;
    bool initialized;
} SlidingSpeed;

/* One context per regulator. Validate config and reset before the first update.
 * Speeds in rad/s, dt in seconds, output in amperes (NAN on invalid input). */
bool SlidingSpeed_ConfigValid(const SlidingSpeedConfig *config);
void SlidingSpeed_Reset(SlidingSpeed *state);
float SlidingSpeed_Update(SlidingSpeed *state, const SlidingSpeedConfig *config,
                          float reference, float measured, float dt_s);
/* After first Update, match the applied current for a bumpless handover. */
float SlidingSpeed_MatchOutput(SlidingSpeed *state, float applied_a);
void SlidingSpeed_Track(SlidingSpeed *state, float applied_a);
#endif
