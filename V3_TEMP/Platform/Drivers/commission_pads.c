#include "commission_pads.h"

#ifdef COMMISSION_ADC
#include "adc.h"
#include "board.h"
#include "opamp.h"
#include "pwm_driver.h"

static bool start_opamp(void)
{
    if (HAL_OPAMP_Start(&hopamp1)!=HAL_OK) return false;
    const uint32_t enabled_at=Board_NowTicks();
    while (Board_NowTicks()-enabled_at<SystemCoreClock/50000u) {}
    return true;
}

static bool read_channel(uint32_t channel,uint16_t *count)
{
    ADC1->SQR1=channel<<ADC_SQR1_SQ1_Pos;
    for (unsigned sample=0; sample<2u; ++sample) {
        if (HAL_ADC_Start(&hadc1)!=HAL_OK ||
            HAL_ADC_PollForConversion(&hadc1,2u)!=HAL_OK) return false;
        *count=(uint16_t)HAL_ADC_GetValue(&hadc1);
    }
    return true;
}

bool Commission_ReadWPads(uint16_t result[4])
{
    if (!result || !Pwm_BridgeIsOff() || (TIM1->CR1 & TIM_CR1_CEN) ||
        (ADC1->CR & (ADC_CR_ADEN | ADC_CR_ADSTART | ADC_CR_JADSTART)) ||
        (OPAMP1->CSR & OPAMP_CSR_OPAMPxEN)) return false;

    const uint32_t internal=OPAMP1->CSR & OPAMP_CSR_OPAMPINTEN;
    if (!internal || !start_opamp()) return false;

    const uint32_t cfgr=ADC1->CFGR, sqr1=ADC1->SQR1;
    const uint32_t smpr1=ADC1->SMPR1, smpr2=ADC1->SMPR2;
    CLEAR_BIT(ADC1->CFGR,ADC_CFGR_EXTEN | ADC_CFGR_DMAEN);
    /* 640.5 cycles. Use identical aperture lengths for both external pins and
     * the internal PGA path; discard the first result after changing inputs. */
    ADC1->SMPR1=smpr1 | ADC_SMPR1_SMP2 | ADC_SMPR1_SMP3 | ADC_SMPR1_SMP4;
    ADC1->SMPR2=smpr2 | ADC_SMPR2_SMP13;

    uint16_t counts[4];
    bool ok=read_channel(2u,&counts[0]) && read_channel(4u,&counts[1]) &&
            read_channel(13u,&counts[2]);
    if (HAL_OPAMP_Stop(&hopamp1)!=HAL_OK) ok=false;
    if (ok) {
        /* PA2 is the unloaded OPAMP1 output pad on this board. Keep its
         * digital input, output and pulls disconnected during the probe. */
        const uint32_t pa2_mask=3u<<4;
        const uint32_t pa2_mode=GPIOA->MODER & pa2_mask;
        const uint32_t pa2_pull=GPIOA->PUPDR & pa2_mask;
        SET_BIT(GPIOA->MODER,pa2_mask);
        CLEAR_BIT(GPIOA->PUPDR,pa2_mask);
        CLEAR_BIT(OPAMP1->CSR,OPAMP_CSR_OPAMPINTEN);
        if (start_opamp()) {
            ok=read_channel(3u,&counts[3]);
            if (HAL_OPAMP_Stop(&hopamp1)!=HAL_OK) ok=false;
        } else ok=false;
        MODIFY_REG(OPAMP1->CSR,OPAMP_CSR_OPAMPINTEN,internal);
        MODIFY_REG(GPIOA->PUPDR,pa2_mask,pa2_pull);
        MODIFY_REG(GPIOA->MODER,pa2_mask,pa2_mode);
    }

    if (HAL_ADC_Stop(&hadc1)!=HAL_OK) ok=false;
    ADC1->SQR1=sqr1;
    ADC1->SMPR1=smpr1;
    ADC1->SMPR2=smpr2;
    ADC1->CFGR=cfgr;
    if (ok) for (unsigned i=0; i<4u; ++i) result[i]=counts[i];
    return ok;
}
#endif
