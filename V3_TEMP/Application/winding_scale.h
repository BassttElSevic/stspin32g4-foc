#ifndef M3508_WINDING_SCALE_H
#define M3508_WINDING_SCALE_H

#include "board.h"
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* Equal high-side pulse widths apply a common-mode voltage to the three
 * motor terminals. Fit each divider's response to bus × duty on the host. */
enum {
    WIND_SCALE_STAGES = 3,
    WIND_SCALE_RECORDS = WIND_SCALE_STAGES * 2 * 2,
    WIND_SCALE_COUNT = 1024,
    WIND_SCALE_RAMP = 512
};

typedef struct {
    uint16_t count;
    float bus_sum, terminal_sum[3];
} WindingScaleBlock;

static WindingScaleBlock scale_blocks[WIND_SCALE_RECORDS];
static uint32_t scale_arr, scale_target_ccr[WIND_SCALE_STAGES];
static float scale_duty_per_count, scale_plateau[WIND_SCALE_STAGES];

static bool WindingScale_Reset(void)
{
    const BoardTiming_t *timing = Board_Timing();
    static const float targets[WIND_SCALE_STAGES] = {0.46f, 0.54f, 0.46f};
    memset(scale_blocks, 0, sizeof(scale_blocks));
    scale_arr = 0;
    if (!timing || !timing->pwm_arr) return false;

    const float duty_per_count = 1.0f / timing->pwm_arr;
    for (unsigned stage = 0; stage < WIND_SCALE_STAGES; ++stage) {
        const uint32_t ccr = (uint32_t)(targets[stage] * timing->pwm_arr + 0.5f);
        /* Pwm_Commit would silently shift a common vector above this limit. */
        if (!ccr || ccr > timing->max_phase_ccr) return false;
        scale_target_ccr[stage] = ccr;
        scale_plateau[stage] = ccr * duty_per_count;
    }
    if (scale_target_ccr[1] <= scale_target_ccr[0]) return false;
    scale_arr = timing->pwm_arr;
    scale_duty_per_count = duty_per_count;
    return true;
}

static float WindingScale_Duty(unsigned stage, unsigned position, unsigned stage_length)
{
    if (!scale_arr || stage >= WIND_SCALE_STAGES || position >= stage_length) return NAN;
    if (position >= WIND_SCALE_RAMP) return scale_plateau[stage];

    /* Pwm_Prepare hands over with all three compares at zero. Work in
     * compare counts so the reported duty agrees with TIM1 quantization. */
    const uint32_t start = stage ? scale_target_ccr[stage - 1u] : 0u;
    const uint32_t end = scale_target_ccr[stage];
    const uint32_t ccr = (start * (WIND_SCALE_RAMP - position) +
                          end * position + WIND_SCALE_RAMP / 2u) / WIND_SCALE_RAMP;
    return ccr * scale_duty_per_count;
}

static bool WindingScale_Accumulate(unsigned stage, unsigned half, unsigned grid,
                                    float actual_duty, float bus_v, const float terminal_v[3])
{
    if (!scale_arr || stage >= WIND_SCALE_STAGES || half > 1u || grid > 1u ||
        !terminal_v || actual_duty != scale_plateau[stage] ||
        !isfinite(bus_v) || bus_v <= 0.0f) return false;
    for (unsigned phase = 0; phase < 3; ++phase)
        if (!isfinite(terminal_v[phase])) return false;

    WindingScaleBlock *block = &scale_blocks[stage * 4u + half * 2u + grid];
    if (block->count >= WIND_SCALE_COUNT) return false;
    ++block->count;
    block->bus_sum += bus_v;
    for (unsigned phase = 0; phase < 3; ++phase)
        block->terminal_sum[phase] += terminal_v[phase];
    return true;
}

static size_t WindingScale_Result(unsigned index, bool stage_complete,
                                  uint8_t *dst, size_t capacity)
{
    _Static_assert(sizeof(float) == 4u, "MWK1 requires 32-bit floats");
    if (!scale_arr || !dst || capacity < 30u || !stage_complete || index >= WIND_SCALE_RECORDS)
        return 0u;
    const WindingScaleBlock *block = &scale_blocks[index];
    if (block->count != WIND_SCALE_COUNT) return 0u;
    const unsigned stage = index / 4u;
    const uint8_t header[8] = {'M', 'W', 'K', '1', (uint8_t)stage,
                               (uint8_t)((index / 2u) % 2u), (uint8_t)(index % 2u), 0};
    const float mean_scale = 1.0f / WIND_SCALE_COUNT;
    const float values[5] = {scale_plateau[stage], block->bus_sum * mean_scale,
                             block->terminal_sum[0] * mean_scale,
                             block->terminal_sum[1] * mean_scale,
                             block->terminal_sum[2] * mean_scale};
    memcpy(dst, header, sizeof(header));
    memcpy(dst + 8u, &block->count, sizeof(block->count));
    memcpy(dst + 10u, values, sizeof(values));
    return 30u;
}

#endif
