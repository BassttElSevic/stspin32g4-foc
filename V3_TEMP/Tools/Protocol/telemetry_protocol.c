#include "telemetry_protocol.h"
#include <math.h>
#include <string.h>

void Telemetry_Encode(uint8_t frame[TELEMETRY_FRAME_BYTES], PhaseCurrent_t current,
                      bool current_valid, float reference_rad_s, float measured_rad_s)
{
    const float values[5] = {
        current_valid ? current.ia : NAN, current_valid ? current.ib : NAN,
        current_valid ? current.ic : NAN, reference_rad_s / 6.28318530718f, measured_rad_s / 6.28318530718f
    };
    static const uint8_t trailer[4] = {0, 0, 0x80, 0x7f};
    _Static_assert(sizeof(values) + sizeof(trailer) == TELEMETRY_FRAME_BYTES, "UART telemetry frame size");
    memcpy(frame, values, sizeof(values));
    memcpy(frame + sizeof(values), trailer, sizeof(trailer));
}
