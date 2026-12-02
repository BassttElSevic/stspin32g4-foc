#ifndef PROJECT_SYSTEM_CONFIG_H
#define PROJECT_SYSTEM_CONFIG_H
#include "motor_types.h"
#include "board.h"
/* Intended destination: Application/Config/system_config.h. */
#define SYSTEM_CAN_NODE_ID 4u
#define SYSTEM_CAN_CURRENT_TIMEOUT_MS 200u
#define SYSTEM_CAN_FEEDBACK_PERIOD_MS 10u
#define SYSTEM_BUS_MIN_V 8.0f
/* Measured DC-link overvoltage trip in volts. */
#if defined(BOARD_24V) && !defined(SWD_BENCH)
#define SYSTEM_BUS_MAX_V 28.0f
#elif defined(BOARD_24V)
#define SYSTEM_BUS_MAX_V 30.0f
#else
#define SYSTEM_BUS_MAX_V 26.0f
#endif
#define SYSTEM_TELEMETRY_PERIOD_MS 20u
#define SYSTEM_INIT_TIMEOUT_MS 1000u
/* Fixed period of the existing HAL 1 ms tick, not the PWM divider. */
#define SYSTEM_MEDIUM_PERIOD_S 0.001f
bool ProjectConfig_Make(const BoardTiming_t *timing,MotorControlConfig_t *out);
/* After CubeMX init, with PWM and ADC disabled. */
PlatformStatus_t ProjectConfig_Configure(BoardTiming_t *timing,MotorControlConfig_t *motor,TimingStatus_t *status);
#endif
