#include "gate_driver.h"
#include "board_config.h"
#include "i2c.h"
#include "tim.h"
#include <stddef.h>
#define GATE_ADDRESS (0x47u<<1)
enum { STARTUP_RETRY_MS = 20, STARTUP_MAX_RETRIES = 20 };
typedef struct { uint8_t reg,value; bool read; uint16_t wait_ms; } Operation;
static const Operation operations[]={
    {0x0b,0xf0,false,0},{0x01,BOARD_GATE_VCC_BITS,false,100},
    {0x02,BOARD_GATE_LOGIC_BITS,false,0},{0x08,0x7f,false,0},{0x07,0x0b,false,0},
    {0x01,BOARD_GATE_VCC_BITS,true,0},{0x02,BOARD_GATE_LOGIC_BITS,true,0},
    {0x08,0x7f,true,0},{0x07,0x0b,true,0},
    {0x09,0xff,false,0},{0x0b,0x00,false,0},{0x80,0,true,0}
};
static GateStatus_t cached;
static uint8_t step,buffer,startup_retries;
static bool initialized,pending,failed;
static uint32_t started_ms,next_ms,last_status_ms;
static PlatformStatus_t fail(void)
{ failed=true; pending=false; cached.valid=false; Board_EmergencyDisable(); return PLATFORM_IO_ERROR; }
static PlatformStatus_t retry_startup(uint32_t now)
{
    if (step!=0 || (TIM1->BDTR&TIM_BDTR_MOE) ||
        ++startup_retries>=STARTUP_MAX_RETRIES) return fail();
    pending=false;
    next_ms=now+STARTUP_RETRY_MS;
    return PLATFORM_BUSY;
}
PlatformStatus_t Gate_BeginInit(void)
{
    if (pending || (TIM1->BDTR&TIM_BDTR_MOE)) return PLATFORM_BUSY;
    cached=(GateStatus_t){0}; initialized=true; failed=false; step=0;
    startup_retries=0; next_ms=Board_NowMs()+STARTUP_RETRY_MS; return PLATFORM_OK;
}
PlatformStatus_t Gate_Poll(uint32_t now)
{
    if (!initialized || failed) return PLATFORM_IO_ERROR;
    if (pending) {
        uint32_t error=HAL_I2C_GetError(&hi2c3);
        if (error!=HAL_I2C_ERROR_NONE &&
            (step!=0 || (error!=HAL_I2C_ERROR_AF && error!=HAL_I2C_ERROR_ARLO)))
            return fail();
        if (HAL_I2C_GetState(&hi2c3)!=HAL_I2C_STATE_READY) {
            if ((uint32_t)(now-started_ms)>20u) return fail();
            return PLATFORM_BUSY;
        }
        /* The HAL may report NACK before the STOP IRQ restores READY. */
        if (error!=HAL_I2C_ERROR_NONE) return retry_startup(now);
        pending=false;
        if (step<11u) {
            if (operations[step].read && buffer!=operations[step].value) return fail();
            next_ms=now+operations[step].wait_ms; ++step;
        } else {
            GateStatus_t next={0};
            next.raw_status=buffer;
            next.ready=(GPIOE->IDR&GPIO_PIN_14)!=0;
            next.nfault_active=(GPIOE->IDR&GPIO_PIN_15)==0;
            next.registers_verified=true;
            next.valid=(buffer&0x8fu)==0x80u && next.ready && !next.nfault_active;
            next.sample_tick=Board_NowTicks(); next.sequence=cached.sequence+1u;
            uint32_t key=Board_EnterCritical(); cached=next; Board_ExitCritical(key);
            last_status_ms=now; step=12u;
            if (!next.valid) return fail();
            return PLATFORM_OK;
        }
    }
    if (step==0 && !(GPIOE->IDR&GPIO_PIN_14)) {
        /* Keep PWM disabled while waiting for the gate supply to become ready. */
        startup_retries=0;
        next_ms=now+STARTUP_RETRY_MS;
        return PLATFORM_NO_DATA;
    }
    if ((int32_t)(now-next_ms)<0) return PLATFORM_BUSY;
    if (step==12u) {
        if ((uint32_t)(now-last_status_ms)<10u) return PLATFORM_OK;
        step=11u;
    }
    const Operation *op=&operations[step];
    buffer=op->value; started_ms=now;
    HAL_StatusTypeDef result=op->read?
        HAL_I2C_Mem_Read_IT(&hi2c3,GATE_ADDRESS,op->reg,I2C_MEMADD_SIZE_8BIT,&buffer,1):
        HAL_I2C_Mem_Write_IT(&hi2c3,GATE_ADDRESS,op->reg,I2C_MEMADD_SIZE_8BIT,&buffer,1);
    if (result==HAL_BUSY) return retry_startup(now);
    if (result!=HAL_OK) return fail();
    pending=true; return PLATFORM_BUSY;
}
bool Gate_StatusFreshAt(uint32_t now,uint32_t maximum_age)
{
    /* The lower-priority publisher uses the same critical section for its snapshot. */
    uint32_t key=Board_EnterCritical();
    bool fresh=cached.valid && now-cached.sample_tick<=maximum_age;
    Board_ExitCritical(key);return fresh;
}
PlatformStatus_t Gate_ReadStatus(GateStatus_t *out)
{
    if (!out) return PLATFORM_BAD_CONFIG;
    uint32_t key=Board_EnterCritical(); *out=cached; Board_ExitCritical(key);
    return out->valid?PLATFORM_OK:PLATFORM_NO_DATA;
}
PlatformStatus_t Gate_ClearFault(void)
{
    if ((TIM1->BDTR&TIM_BDTR_MOE) || pending || HAL_I2C_GetState(&hi2c3)!=HAL_I2C_STATE_READY)
        return PLATFORM_BUSY;
    /* Reverify all configuration; one explicit request, no automatic retry loop. */
    return Gate_BeginInit();
}
