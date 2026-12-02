#ifndef TELEMETRY_PROTOCOL_H
#define TELEMETRY_PROTOCOL_H
#include "math_tool.h"
enum { TELEMETRY_FRAME_BYTES = 24 };
/* Existing UART wire format: five target-native float32 values (IU, IV, IW
 * in A and reference/measured mechanical rev/s), then 00 00 80 7F. */
void Telemetry_Encode(uint8_t frame[TELEMETRY_FRAME_BYTES], PhaseCurrent_t current,
                      bool current_valid, float reference_rad_s, float measured_rad_s);
#endif
