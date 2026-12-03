/* Native regression tests. Link with MotorControl/Functions/current_sensing.c. */
#include "current_sensing.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "Line %d failed: %s\n", __LINE__, #condition); exit(EXIT_FAILURE); \
} } while (0)

static const uint16_t zero[3] = {2048, 1984, 2112};
static const float trip_a = 1.5f;

static CurrentADCData_t zero_frame(void)
{
    CurrentADCData_t raw = {.valid_channel_mask = 7, .sampling_window_valid = true};
    for (unsigned i = 0; i < 3; ++i) raw.counts[i] = zero[i];
    return raw;
}

static CurrentSensing_t initialize(void)
{
    /* Binary-exact A/count lets us exercise equality at the trip boundary.
     * V has twice U's gain, hence half the ampere change per ADC count. */
    CurrentSamplingConfig_t config = {
        .channel_count = 3, .location = SENSE_LOW_SIDE, .adc_resolution_bits = 12,
        .adc_reference_v = 4095.0f / 512.0f, .shunt_ohm = {.125f,.125f,.125f},
        .amplifier_gain = {8,16,8}, .polarity = {-1,-1,1},
        .phase_for_channel = {PHASE_A, PHASE_B, PHASE_C},
        .adc_rail_margin_counts = 8, .phase_trip_a = 1.5f,
    };
    CurrentSensing_t sense;
    CHECK(CurrentSensing_Init(&sense, &config) == CURRENT_OK);
    return sense;
}

static void calibrate(CurrentSensing_t *sense, bool half_count_offset)
{
    CurrentADCData_t raw = zero_frame();
    bool done = false;
    CHECK(CurrentSensing_BeginCalibration(sense, 2) == CURRENT_OK);
    CHECK(CurrentSensing_AccumulateCenteredCalibration(sense, &raw, raw.counts[2], raw.counts[0], &done)
          == CURRENT_OK && !done);
    ++raw.sequence;
    if (half_count_offset) {
        for (unsigned i = 0; i < 3; ++i) ++raw.counts[i];
    }
    CHECK(CurrentSensing_AccumulateCenteredCalibration(sense, &raw, raw.counts[2], raw.counts[0], &done)
          == CURRENT_OK && done);
}

static void test_center_and_calibration(void)
{
    CurrentSensing_t sense = initialize();
    CurrentADCData_t raw = zero_frame();
    PhaseCurrent_t out;
    CHECK(CurrentSensing_UpdateCentered(&sense, &raw, zero[2], zero[0], trip_a, &out)
          == CURRENT_NOT_CALIBRATED);
    calibrate(&sense, false);
    CHECK(CurrentSensing_UpdateCentered(&sense, &raw, zero[2], zero[0], trip_a, &out) == CURRENT_OK);
    CHECK(out.ia == 0 && out.ib == 0 && out.ic == 0);

    /* A linear U ramp covers an odd number of ADC counts. V and W are
     * independent mid-rank samples. Early W is deliberately different. */
    raw.counts[0] -= 20;
    raw.counts[1] += 7;
    raw.counts[2] -= 3;
    CHECK(CurrentSensing_UpdateCentered(&sense, &raw, zero[2]+15, zero[0]+9, trip_a, &out)
          == CURRENT_OK);
    CHECK(out.ia == 5.5f/512 && out.ib == -7.0f/1024 && out.ic == -3.0f/512);

    calibrate(&sense, true);
    raw = zero_frame();
    CHECK(CurrentSensing_UpdateCentered(&sense, &raw, zero[2], zero[0]+1, trip_a, &out)
          == CURRENT_OK);
    CHECK(out.ia == 0 && out.ib == 0.5f/1024 && out.ic == -0.5f/512);
}

static void test_separate_aperture_zeros(void)
{
    CurrentSensing_t sense = initialize();
    CurrentADCData_t raw = zero_frame();
    uint16_t early_w_zero = zero[2]-65;
    uint16_t late_u_zero = zero[0]+37;
    bool done;
    PhaseCurrent_t out;
    CHECK(CurrentSensing_BeginCalibration(&sense, 2) == CURRENT_OK);
    CHECK(CurrentSensing_AccumulateCenteredCalibration(&sense, &raw, early_w_zero, late_u_zero, &done)
          == CURRENT_OK && !done);
    ++raw.sequence;
    CHECK(CurrentSensing_AccumulateCenteredCalibration(&sense, &raw, early_w_zero, late_u_zero, &done)
          == CURRENT_OK && done);
    CHECK(CurrentSensing_UpdateCentered(&sense, &raw, early_w_zero, late_u_zero, trip_a, &out)
          == CURRENT_OK);
    CHECK(out.ia == 0 && out.ib == 0 && out.ic == 0);
    CHECK(CurrentSensing_UpdateCentered(&sense, &raw, early_w_zero+767, late_u_zero-767, trip_a, &out)
          == CURRENT_OK);
    CHECK(out.ia == 383.5f/512 && out.ib == 0 && out.ic == 0);
    CHECK(CurrentSensing_UpdateCentered(&sense, &raw, early_w_zero+768, late_u_zero, trip_a, &out)
          == CURRENT_OVER_LIMIT);

    /* Recalibrating just the legacy ranks must invalidate the previous five-rank zero set. */
    CHECK(CurrentSensing_BeginCalibration(&sense, 2) == CURRENT_OK);
    CHECK(CurrentSensing_AccumulateCalibration(&sense, &raw, &done) == CURRENT_OK && !done);
    ++raw.sequence;
    CHECK(CurrentSensing_AccumulateCalibration(&sense, &raw, &done) == CURRENT_OK && done);
    CHECK(CurrentSensing_Update(&sense, &raw, &out) == CURRENT_OK);
    CHECK(CurrentSensing_UpdateCentered(&sense, &raw, early_w_zero, late_u_zero, trip_a, &out)
          == CURRENT_NOT_CALIBRATED);
}

static void test_calibration_rejections(void)
{
    CurrentSensing_t sense = initialize();
    CurrentADCData_t raw = zero_frame();
    bool done;
    CHECK(CurrentSensing_BeginCalibration(&sense, 2) == CURRENT_OK);
    CHECK(CurrentSensing_AccumulateCenteredCalibration(&sense, &raw, 8, zero[0], &done)
          == CURRENT_ADC_SATURATED && !done);
    CHECK(CurrentSensing_AccumulateCenteredCalibration(&sense, &raw, zero[2], 4087, &done)
          == CURRENT_ADC_SATURATED && !done);
    CHECK(CurrentSensing_AccumulateCenteredCalibration(&sense, &raw, zero[2], zero[0], &done)
          == CURRENT_OK && !done);
    CHECK(CurrentSensing_AccumulateCenteredCalibration(&sense, &raw, zero[2], zero[0], &done)
          == CURRENT_INVALID_FRAME && !done);
    ++raw.sequence;
    CHECK(CurrentSensing_AccumulateCenteredCalibration(&sense, &raw, zero[2], zero[0], &done)
          == CURRENT_OK && done);
}

static void test_all_apertures(void)
{
    CurrentSensing_t sense = initialize();
    calibrate(&sense, false);
    for (unsigned rank = 0; rank < 5; ++rank) {
        unsigned phase = rank == 3 ? 2 : rank == 4 ? 0 : rank;
        int limit_counts = phase == 1 ? 1536 : 768;
        for (int sign = -1; sign <= 1; sign += 2) {
            CurrentADCData_t raw = zero_frame();
            uint16_t early_w = zero[2], late_u = zero[0];
            uint16_t *samples[] = {&raw.counts[0], &raw.counts[1], &raw.counts[2], &early_w, &late_u};
            PhaseCurrent_t out;
            for (int delta = -1; delta <= 1; ++delta) {
                *samples[rank] = (uint16_t)(zero[phase] + sign*(limit_counts + delta));
                CurrentStatus_t status = CurrentSensing_UpdateCentered(&sense, &raw, early_w, late_u,
                                                                       trip_a, &out);
                CHECK(status == (delta < 0 ? CURRENT_OK : CURRENT_OVER_LIMIT));
            }
            *samples[rank] = sign < 0 ? 8 : 4087;
            CHECK(CurrentSensing_UpdateCentered(&sense, &raw, early_w, late_u, trip_a, &out)
                  == CURRENT_ADC_SATURATED);
        }
    }

    CurrentADCData_t raw = zero_frame();
    raw.counts[0] -= 800;
    PhaseCurrent_t out;
    CHECK(CurrentSensing_UpdateCentered(&sense, &raw, zero[2], zero[0]+800, trip_a, &out)
          == CURRENT_OVER_LIMIT);
    /* A rail fault takes precedence even if another channel exceeded 1.5 A. */
    CHECK(CurrentSensing_UpdateCentered(&sense, &raw, 4095, zero[0], trip_a, &out)
          == CURRENT_ADC_SATURATED);
}

static void test_adc_resolution(void)
{
    CurrentSensing_t sense = initialize();
    CurrentSamplingConfig_t config = sense.config;
    config.adc_resolution_bits = 16;
    config.adc_reference_v = 65535.0f / 8192.0f;
    CHECK(CurrentSensing_Init(&sense, &config) == CURRENT_OK);
    CurrentADCData_t raw = {
        .counts = {40000,40000,40000}, .valid_channel_mask = 7, .sampling_window_valid = true
    };
    bool done;
    CHECK(CurrentSensing_BeginCalibration(&sense, 2) == CURRENT_OK);
    CHECK(CurrentSensing_AccumulateCenteredCalibration(&sense, &raw, 40000, 40000, &done)
          == CURRENT_OK && !done);
    ++raw.sequence;
    CHECK(CurrentSensing_AccumulateCenteredCalibration(&sense, &raw, 40000, 40000, &done)
          == CURRENT_OK && done);
    PhaseCurrent_t out;
    raw.counts[0] = 40001;
    CHECK(CurrentSensing_UpdateCentered(&sense, &raw, 40000, 40002, trip_a, &out) == CURRENT_OK);
    CHECK(out.ia == -1.5f/8192 && out.ib == 0 && out.ic == 0);
    CHECK(CurrentSensing_UpdateCentered(&sense, &raw, 65527, 40002, trip_a, &out)
          == CURRENT_ADC_SATURATED);
}

static void test_invalid_inputs(void)
{
    CurrentSensing_t sense = initialize();
    calibrate(&sense, false);
    CurrentADCData_t raw = zero_frame();
    PhaseCurrent_t out;
    for (unsigned i = 0; i < 3; ++i) {
        raw.valid_channel_mask = (uint8_t)(7u ^ (1u << i));
        CHECK(CurrentSensing_UpdateCentered(&sense, &raw, zero[2], zero[0], trip_a, &out)
              == CURRENT_INVALID_FRAME);
    }
    raw = zero_frame();
    raw.sampling_window_valid = false;
    CHECK(CurrentSensing_UpdateCentered(&sense, &raw, zero[2], zero[0], trip_a, &out)
          == CURRENT_INVALID_FRAME);
    raw = zero_frame();
    CHECK(CurrentSensing_UpdateCentered(&sense, &raw, zero[2], zero[0], NAN, &out) != CURRENT_OK);
    CHECK(CurrentSensing_UpdateCentered(&sense, &raw, zero[2], zero[0], INFINITY, &out) != CURRENT_OK);
    CHECK(CurrentSensing_UpdateCentered(&sense, &raw, zero[2], zero[0], 0, &out) != CURRENT_OK);
    for (unsigned i = 0; i < 3; ++i) {
        CurrentSensing_t bad = sense;
        bad.amps_per_count[i] = NAN;
        CHECK(CurrentSensing_UpdateCentered(&bad, &raw, zero[2], zero[0], trip_a, &out) != CURRENT_OK);
        bad = sense;
        bad.config.zero_offset_counts[i] = INFINITY;
        CHECK(CurrentSensing_UpdateCentered(&bad, &raw, zero[2], zero[0], trip_a, &out) != CURRENT_OK);
    }
    CurrentSensing_t other_profile = sense;
    other_profile.config.location = SENSE_HIGH_SIDE;
    CHECK(CurrentSensing_UpdateCentered(&other_profile, &raw, zero[2], zero[0], trip_a, &out) != CURRENT_OK);
    other_profile = sense;
    other_profile.config.channel_count = 2;
    CHECK(CurrentSensing_UpdateCentered(&other_profile, &raw, zero[2], zero[0], trip_a, &out) != CURRENT_OK);
    other_profile = sense;
    other_profile.config.phase_for_channel[0] = PHASE_C;
    other_profile.config.phase_for_channel[2] = PHASE_A;
    CHECK(CurrentSensing_UpdateCentered(&other_profile, &raw, zero[2], zero[0], trip_a, &out) != CURRENT_OK);
}

static void test_legacy_updates(void)
{
    CurrentSensing_t sense = initialize();
    calibrate(&sense, false);
    CurrentADCData_t raw = zero_frame();
    PhaseCurrent_t out;
    raw.counts[0] += 64;
    raw.counts[1] += 256;
    raw.counts[2] += 32;
    CHECK(CurrentSensing_Update(&sense, &raw, &out) == CURRENT_OK);
    CHECK(out.ia == -0.125f && out.ib == -0.250f && out.ic == 0.0625f);
    raw.counts[0] = 4095;
    raw.valid_channel_mask = 6;
    CHECK(CurrentSensing_UpdatePair(&sense, &raw, 0, &out) == CURRENT_OK);
    CHECK(out.ia == 0.1875f && out.ib == -0.250f && out.ic == 0.0625f);
}

int main(void)
{
    test_center_and_calibration();
    test_separate_aperture_zeros();
    test_calibration_rejections();
    test_all_apertures();
    test_adc_resolution();
    test_invalid_inputs();
    test_legacy_updates();
    puts("Centered current and legacy acquisition checks passed");
    return EXIT_SUCCESS;
}
