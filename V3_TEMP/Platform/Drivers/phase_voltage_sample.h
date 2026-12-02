#ifndef PHASE_VOLTAGE_SAMPLE_H
#define PHASE_VOLTAGE_SAMPLE_H
#include <stdint.h>
#include <stdbool.h>
enum { ADC_VOLTAGE_FIXED_SLOT=255 };
typedef struct {
 uint16_t raw[3];                 /* ADC codes, rounded to the nearest count when averaged. */
 uint32_t sequence,reference_tick; /* PWM epoch and mean of three phase hold time in DWT ticks. */
 uint8_t slot;                     /* Averaged frame or single profiler sweep position. */
 bool valid;                       /* Every scheduled U/V/W set arrived without clipping. */
 float volts[3];                   /* Motor terminals relative to board GND. */
 float bus_mean_v;
} PhaseVoltageSample_t;
#endif
