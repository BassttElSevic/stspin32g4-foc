#pragma once
#include "failure_policy.h"
/* The table is fixed after configuration; tick budgets use the same board
 * counter as the observer timestamps. Local acquisition timeouts bound STARTING. */
FailurePolicy_t ProjectConfig_FailurePolicy(uint32_t tick_hz,float maximum_age_s);
