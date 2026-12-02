#include "failure_config.h"
#define ST(s) (1u<<(s))
FailurePolicy_t ProjectConfig_FailurePolicy(uint32_t hz,float age)
{
    static FailurePolicyRule_t rules[]={
        {ROLE_OBSERVER,INPUT_INVALID,ST(STARTING),ACTION_CONTINUE,0,0,0},
        {ROLE_OBSERVER,ESTIMATE_INVALID,ST(STARTING),ACTION_CONTINUE,0,0,0},
        {ROLE_OBSERVER,HANDOVER_REJECTED,ST(HANDOVER),ROLLBACK_TO_STARTUP,0,0,0},
        {ROLE_OBSERVER,INPUT_INVALID,ST(RUN),HOLD_LAST_VALID_BOUNDED,0,0,0},
        {ROLE_OBSERVER,ESTIMATE_INVALID,ST(RUN)|ST(HANDOVER),HOLD_LAST_VALID_BOUNDED,0,0,0},
        {ROLE_OBSERVER,TRACKING_LOST,ST(RUN),LATCH_FAULT,0,0,0},
        {ROLE_OBSERVER,INPUT_STALE,ST(RUN),LATCH_FAULT,0,0,0},
        {ROLE_STARTUP,STARTUP_TIMEOUT,ST(STARTING)|ST(HANDOVER),LATCH_FAULT,0,0,0},
#ifdef CONTINUOUS_HFI
        {ROLE_OBSERVER,SOFT_OVERSPEED,ST(RUN),STOP_COAST,0,0,0},
#endif
        {ROLE_RUN,SOFT_OVERSPEED,ST(RUN),STOP_COAST,0,0,0}
    };
    uint32_t ticks=(uint32_t)(age*hz);
    for(unsigned i=0;i<sizeof rules/sizeof *rules;i++)
        if(rules[i].action==HOLD_LAST_VALID_BOUNDED)rules[i].max_hold_ticks=ticks;
    return (FailurePolicy_t){rules,sizeof rules/sizeof *rules};
}
