#ifndef ADC_AUDIT_H
#define ADC_AUDIT_H
#ifdef M3508_ADC_AUDIT
#include "adc_driver.h"
#include "current_sensing.h"
#include <stddef.h>

void AdcAudit_OffFrame(const AdcFrame_t *frame);
void AdcAudit_Begin(void);
void AdcAudit_DriveFrame(unsigned stage,unsigned position,const AdcFrame_t *frame);
/* Caller verifies that acquisition ended and the bridge is off. */
size_t AdcAudit_Read(const char *command,const CurrentSensing_t *sense,
                     uint8_t *dst,size_t capacity);
#endif
#endif
