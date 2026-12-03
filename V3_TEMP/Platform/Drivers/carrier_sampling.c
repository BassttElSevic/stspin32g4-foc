#include "pwm_driver.h"
#include "adc_driver.h"
#include "carrier_clock.h"

/* Sole TIM1 update coordinator. Select JSQR before arming the edge; publish
 * the voltage bank only once the current trigger is ready. */
void Pwm_OnCarrierUpdate(void)
{
    CarrierEpoch_t epoch;
    PlatformStatus_t status=CarrierClock_Begin(&epoch);
    if(status==PLATFORM_BUSY)return;
    if(status!=PLATFORM_OK){
        Pwm_Disable();
        Board_EmergencyDisable();
#ifdef CARRIER_FAILURE_TRACE
        CarrierClock_RecordFailure(&epoch);
#endif
        return;
    }
    if(!Pwm_AdvanceBridge(epoch.sequence))return;
    bool ready=true;
#ifdef SWEEP_CENTERED_CURRENT
    ready=Adc_CenteredSequenceReady();
#elif BOARD_SELECT_CURRENT_PAIR
    ready=Adc_SelectCurrentPair(Pwm_PreferVW());
#endif
    if(!CarrierClock_ArmCurrent(ready)){Pwm_Disable();Board_EmergencyDisable();return;}
    Adc_PhaseVoltageOnEpoch(epoch.sample_tick,epoch.sequence);
}
