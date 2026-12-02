#pragma once
#include "motor_modules.h"
typedef enum { ROLE_STARTUP, ROLE_OBSERVER, ROLE_RUN } ModuleRole_t;
typedef enum { ACTION_CONTINUE, HOLD_LAST_VALID_BOUNDED, RETRY_MODULE, ROLLBACK_TO_STARTUP,
               LIMIT_OUTPUT, STOP_COAST, LATCH_FAULT } FailureAction_t;
typedef struct {
    ModuleRole_t role;
    ModuleFailure_t failure;
    uint32_t states;
    FailureAction_t action;
    uint8_t max_retries;
    uint32_t max_hold_ticks,timeout_ticks;
} FailurePolicyRule_t;
typedef struct { const FailurePolicyRule_t *rules;unsigned count; } FailurePolicy_t;
typedef struct {
    uint32_t since;
    ModuleFailure_t failure;
    uint8_t retries;
    bool active;
} FailureBudget_t;
bool FailurePolicy_Valid(const FailurePolicy_t *policy);
FailureAction_t FailurePolicy_Decide(const FailurePolicy_t *policy,FailureBudget_t *budget,
    ModuleRole_t role,MotorSupervisorState_t state,ModuleResult_t result,uint32_t now);
