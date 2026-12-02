#include "failure_policy.h"
bool FailurePolicy_Valid(const FailurePolicy_t *p)
{
    if(!p||!p->rules||!p->count)return false;
    for(unsigned i=0;i<p->count;i++){
        const FailurePolicyRule_t *r=&p->rules[i];
        if((unsigned)r->role>ROLE_RUN || r->failure==FAILURE_NONE || (unsigned)r->failure>INTERNAL_FAILURE ||
           (r->states&~((1u<<(STOPPING+1))-1u)) || !r->states || (unsigned)r->action>LATCH_FAULT ||
           (r->action==HOLD_LAST_VALID_BOUNDED && !r->max_hold_ticks) ||
           (r->action==RETRY_MODULE && (!r->max_retries||!r->timeout_ticks)))return false;
    }
    return true;
}
FailureAction_t FailurePolicy_Decide(const FailurePolicy_t *p,FailureBudget_t *b,ModuleRole_t role,
                                     MotorSupervisorState_t state,ModuleResult_t result,uint32_t now)
{
    if(result.status==MODULE_OK){*b=(FailureBudget_t){0};return ACTION_CONTINUE;}
    if(result.failure==FAILURE_NONE && result.status==MODULE_WAITING)return ACTION_CONTINUE;
    for(unsigned i=0;i<p->count;i++){
        const FailurePolicyRule_t *r=&p->rules[i];
        if(r->role!=role || r->failure!=result.failure || !(r->states&(1u<<state)))continue;
        if(!b->active || b->failure!=r->failure)*b=(FailureBudget_t){.active=true,.failure=r->failure,.since=now};
        uint32_t age=now-b->since;
        if((r->timeout_ticks && age>=r->timeout_ticks) ||
           (r->action==HOLD_LAST_VALID_BOUNDED && age>=r->max_hold_ticks))return LATCH_FAULT;
        if(r->action==RETRY_MODULE){
            if(b->retries>=r->max_retries)return LATCH_FAULT;
            ++b->retries;
        }
        return r->action;
    }
    return LATCH_FAULT;
}
