#ifndef SCHEDULER_H
#define SCHEDULER_H
#include <stdbool.h>
#include <stdint.h>
bool Scheduler_Due(uint32_t now,uint32_t period,uint32_t *last);
void Scheduler_ReleaseMedium(void);
void Scheduler_NotifyObserverReady(void);
void Scheduler_RunPendSV(void);
#endif
