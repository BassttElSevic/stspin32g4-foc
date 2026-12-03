#ifndef PROJECT_SAMPLING_CONFIG_H
#define PROJECT_SAMPLING_CONFIG_H
#include "board_config.h"
/* Intended destination: Application/Config/sampling_config.h. */
#define SAMPLING_LOCATION SENSE_LOW_SIDE
#define SAMPLING_ADC_REFERENCE_V BOARD_ADC_REFERENCE_V
/* U: R16, V: R15, W: R17. One shunt per half-bridge. */
#ifdef BOARD_R010
#define SAMPLING_SHUNT_OHM 0.010f
#else
#define SAMPLING_SHUNT_OHM 0.002f
#endif
#define SAMPLING_SHUNT_OHM_VALUES {SAMPLING_SHUNT_OHM,SAMPLING_SHUNT_OHM,SAMPLING_SHUNT_OHM}
/* R32/R33/R34 feed 30k-to-3V3 and 30k-to-GND bias networks.
 * Vin+ = 3.3/32 + (15/16)*Vshunt. At PGA +16/-15 with Vin-=GND:
 * Vadc = 1.65 + 15*Vshunt. These macros set the numerical conversion;
 * Board_Configure applies this same PGA gain using the IO0_BIAS connection.
 */
#define SAMPLING_SERIES_OHM 1000.0f
#define SAMPLING_BIAS_TOP_OHM 30000.0f
#define SAMPLING_BIAS_BOTTOM_OHM 30000.0f
#define SAMPLING_PGA_GAIN BOARD_CURRENT_PGA_GAIN
/* All three shunts are grounded at zero current. */
#define SAMPLING_ZERO_V (SAMPLING_ADC_REFERENCE_V*SAMPLING_PGA_GAIN/ \
    (1.0f+SAMPLING_BIAS_TOP_OHM/SAMPLING_SERIES_OHM+SAMPLING_BIAS_TOP_OHM/SAMPLING_BIAS_BOTTOM_OHM))
#define SAMPLING_BIAS_PARALLEL_OHM \
    (SAMPLING_BIAS_TOP_OHM*SAMPLING_BIAS_BOTTOM_OHM/(SAMPLING_BIAS_TOP_OHM+SAMPLING_BIAS_BOTTOM_OHM))
#define SAMPLING_EFFECTIVE_GAIN \
    (SAMPLING_PGA_GAIN*SAMPLING_BIAS_PARALLEL_OHM/(SAMPLING_SERIES_OHM+SAMPLING_BIAS_PARALLEL_OHM))
#define SAMPLING_GAIN_VALUES {SAMPLING_EFFECTIVE_GAIN,SAMPLING_EFFECTIVE_GAIN,SAMPLING_EFFECTIVE_GAIN}
/* Positive FOC current leaves the bridge for the motor. During all-low sampling
 * it flows from ground through the shunt to the winding: Vshunt is negative.
 */
#define SAMPLING_POLARITY_VALUES {-1,-1,-1}
#define SAMPLING_CALIBRATION_FRAMES 1024u
#define SAMPLING_ROTOR_MAX_AGE_US 500u
#define SAMPLING_FLYING_CURRENT_LIMIT_A 1.0f
/* The old 2 A projection was for the old inline amplifier board. */
#define SAMPLING_MAX_COMMON_OFFSET_A 0.0f
#endif
