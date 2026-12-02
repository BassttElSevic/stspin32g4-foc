#ifndef CONTROL_TASKS_H
#define CONTROL_TASKS_H
#include <stdbool.h>
bool ControlTasks_ServiceObserver(void);
void ControlTasks_RunMedium(void);
bool ControlTasks_Active(void);
void ControlTasks_Overrun(void);
#endif
