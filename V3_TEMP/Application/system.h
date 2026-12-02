#ifndef SYSTEM_H
#define SYSTEM_H
#include "motor_supervisor.h"
#include "adc_driver.h"
#include "timing_solver.h"
typedef struct {
    uint32_t adc_frames,control_steps,max_handler_ticks,rejected_can_commands,dropped_can_feedback;
    uint16_t raw_adc[4];
    float bus_voltage_v;
    PhaseCurrent_t current_a;
    PhaseVoltageSample_t phase_voltage;
    float speed_reference_rad_s,speed_rad_s,id_a,iq_a,electrical_angle_rad;
    float effective_modulation,available_voltage_v,pwm_hz,current_loop_hz;
    /* Configuration snapshot in the existing RAM diagnostics. */
    TimingStatus_t timing_status;
    float hso_hz;
    uint16_t current_trigger_ticks,voltage_first_ticks,voltage_stride_ticks;
    uint8_t control_carriers,hso_frames,voltage_scans;
    uint32_t control_feedback_tick;
    MotorStatus_t motor_status;
    MotorAngleSource_t angle_source;
    MotorPhase_t motor_phase;
    bool current_valid,control_feedback_valid,armed,electrical_angle_valid;
} SystemDiagnostics_t;
bool System_Init(void);
void System_ReadDiagnostics(SystemDiagnostics_t *out);
#endif
