#include "scheduler.h"
#include "control_tasks.h"
#include "stm32g4xx.h"

static uint32_t medium_due;

bool Scheduler_Due(uint32_t now,uint32_t period,uint32_t *last)
{
    if(!period || now-*last<period)return false;
    *last=now;
    return true;
}

void Scheduler_NotifyObserverReady(void)
{
    SCB->ICSR=SCB_ICSR_PENDSVSET_Msk;
}

void Scheduler_ReleaseMedium(void)
{
    if(__atomic_exchange_n(&medium_due,1u,__ATOMIC_ACQ_REL) && ControlTasks_Active())
        ControlTasks_Overrun();
    SCB->ICSR=SCB_ICSR_PENDSVSET_Msk;
}

void Scheduler_RunPendSV(void)
{
    bool ok=ControlTasks_ServiceObserver();
    if(__atomic_exchange_n(&medium_due,0u,__ATOMIC_ACQ_REL) && ok)ControlTasks_RunMedium();
    /* A publish or SysTick during this handler sets PendSV again in hardware. */
}
