#ifdef M3508_WINDING
#include "winding_measurement.h"
#include "system_config.h"
#include "winding_adc_timing.h"
#include <string.h>

static int32_t centroid_delay[SLOTS];
static unsigned samples_per_slot, prior_slot;
static bool have_slot;
static uint8_t slot_counts[SLOTS];
/* Written and read by the same ADC IRQ. Never re-read a live DMA bank for
   the same frame after accepting its fixed and moving VM samples. */
static AdcVoltageBank_t verified_bank;
static uint32_t verified_epoch;
static bool bank_ready, entered_rotating;
static unsigned initial_fixed_frames;
typedef enum { VM_OK, VM_BANK_ERROR, VM_MODE_ERROR, VM_ANCHOR_MISMATCH,
               VM_MOVING_RANGE, VM_ANCHOR_RANGE } VmIssue;
static struct {
    uint8_t reason, stage, slot;
    uint16_t position, protection, anchor, moving, u, v, w;
    uint32_t epoch, tick;
} vm_witness;

void WindingVoltage_Reset(const BoardTiming_t *t, unsigned half_frames)
{
    samples_per_slot = half_frames / SLOTS;
    memset(slot_counts, 0, sizeof(slot_counts));
    have_slot = false;
    for (unsigned slot=0; slot<SLOTS; ++slot) {
        unsigned trigger = WindingAdc_MovingTrigger(t, slot);
        uint32_t center = Timing_VoltageCenterTicks(t, trigger, 1u);
        centroid_delay[slot] = (int32_t)center-(int32_t)t->control_ticks-(int32_t)t->current_reference_ticks;
    }
    memset(&vm_witness, 0, sizeof(vm_witness));
    bank_ready = entered_rotating = false;
    initial_fixed_frames = 0;
}

void WindingVoltage_PrepareTone(Tone *tone, unsigned cycles, unsigned half_frames, float dt)
{
    const float two_pi = 6.28318530718f;
    const BoardTiming_t *t = Board_Timing();
    float angle = two_pi*cycles/half_frames;
    tone->hz = cycles/(dt*half_frames);
    tone->step = rotation(angle);
    for (unsigned slot=0; slot<SLOTS; ++slot) {
        int32_t first = centroid_delay[slot]-(int32_t)(t->terminal_rank_ticks/3u);
        /* U, W sample on regular rank 1; V is one rank later. */
        float rad_per_tick = two_pi*tone->hz*t->seconds_per_tick;
        tone->rank_rotation[slot][0] = rotation(rad_per_tick*first);
        tone->rank_rotation[slot][1] = rotation(rad_per_tick*(first+(int32_t)t->terminal_rank_ticks));
    }
}

static bool record_issue(VmIssue why, const AdcFrame_t *frame, bool rotating, unsigned stage, unsigned position)
{
    if (!vm_witness.reason) {
        vm_witness.reason=(uint8_t)why;
        vm_witness.stage=(uint8_t)stage;
        vm_witness.position=(uint16_t)position;
        vm_witness.slot=rotating?verified_bank.group.slot:UINT8_MAX;
        vm_witness.protection=frame->raw[0];
        vm_witness.epoch=frame->control_epoch;
        vm_witness.tick=frame->reference_tick;
        if (rotating) {
            vm_witness.anchor=verified_bank.wb[WINDING_ADC_ANCHOR_OFFSET+1u];
            vm_witness.moving=verified_bank.wb[WINDING_ADC_MOVING_OFFSET+1u];
            vm_witness.u=verified_bank.uv[WINDING_ADC_MOVING_OFFSET];
            vm_witness.v=verified_bank.uv[WINDING_ADC_MOVING_OFFSET+1u];
            vm_witness.w=verified_bank.wb[WINDING_ADC_MOVING_OFFSET];
        }
    }
    return false;
}

static bool bus_in_range(uint16_t raw)
{
    float voltage=raw*Board_Timing()->vbus_volts_per_count;
    return raw>8u && raw<4087u && voltage>=SYSTEM_BUS_MIN_V && voltage<=SYSTEM_BUS_MAX_V;
}

bool WindingVoltage_CheckBus(const AdcFrame_t *frame, unsigned stage, unsigned position)
{
    bank_ready=false;
    if (!frame) return false;
    if (Adc_CapturePhaseBank(frame->control_epoch-1u,&verified_bank)!=PLATFORM_OK)
        return record_issue(VM_BANK_ERROR,frame,false,stage,position);
    if (verified_bank.group.scans==5u && verified_bank.group.slot==ADC_VOLTAGE_FIXED_SLOT) {
        if (entered_rotating || ++initial_fixed_frames>16u)
            return record_issue(VM_MODE_ERROR,frame,false,stage,position);
        return true;
    }
    if (verified_bank.group.scans!=WINDING_ADC_SCANS || verified_bank.group.slot>=SLOTS)
        return record_issue(VM_BANK_ERROR,frame,false,stage,position);
    entered_rotating=true;
    uint16_t anchor=verified_bank.wb[WINDING_ADC_ANCHOR_OFFSET+1u];
    if (!(frame->valid_rank_mask&ADC_VBUS_RANK_MASK) || anchor!=frame->raw[0])
        return record_issue(VM_ANCHOR_MISMATCH,frame,true,stage,position);
    if (!frame->bus_valid || !bus_in_range(anchor))
        return record_issue(VM_ANCHOR_RANGE,frame,true,stage,position);
    if (!bus_in_range(verified_bank.wb[WINDING_ADC_MOVING_OFFSET+1u]))
        return record_issue(VM_MOVING_RANGE,frame,true,stage,position);
    verified_epoch=frame->control_epoch;
    bank_ready=true;
    return true;
}

#ifdef M3508_AXIS_PROBE
bool WindingVoltage_PeekCoast(const AdcFrame_t *frame, uint16_t phase[3], uint32_t *center_tick)
{
    if (!bank_ready || verified_epoch!=frame->control_epoch) return false;
    unsigned slot=verified_bank.group.slot;
    int32_t delay=(int32_t)(verified_bank.group.tick-frame->reference_tick);
    int32_t residual=delay-centroid_delay[slot];
    int32_t tolerance=(int32_t)(Board_Timing()->tick_hz/500000u);
    if (residual < -tolerance || residual > tolerance) return false;
    /* The HFI acquisition owns slot_counts and its rail rejection. This read
       is observational: return the checked bank, including rail samples. */
    const unsigned m=WINDING_ADC_MOVING_OFFSET;
    phase[0]=verified_bank.uv[m];
    phase[1]=verified_bank.uv[m+1u];
    phase[2]=verified_bank.wb[m];
    *center_tick=verified_bank.group.tick;
    return true;
}
#endif

bool WindingVoltage_Read(const AdcFrame_t *frame, VoltageSample *sample)
{
    const BoardTiming_t *t = Board_Timing();
    if (!bank_ready || verified_epoch!=frame->control_epoch) return false;
    const AdcVoltageBank_t *bank=&verified_bank;
    unsigned slot = bank->group.slot;
    int32_t delay = (int32_t)(bank->group.tick-frame->reference_tick);
    int32_t tolerance = (int32_t)(t->tick_hz/500000u); /* 2 us */
    int32_t residual = delay-centroid_delay[slot];
    if (residual < -tolerance || residual > tolerance ||
        (have_slot && slot != (prior_slot+1u)%SLOTS) ||
        slot_counts[slot] >= samples_per_slot) return false;
    const unsigned m=WINDING_ADC_MOVING_OFFSET;
    uint16_t codes[3] = {bank->uv[m], bank->uv[m+1u], bank->wb[m]};
    for (unsigned i=0; i<3; ++i) {
        if (codes[i] <= 5u || codes[i] >= 4091u) return false;
        sample->phase[i] = codes[i]*t->terminal_volts_per_count;
    }
    sample->bus = frame->bus_voltage_v;
    sample->slot = slot;
    ++slot_counts[slot];
    have_slot = true;
    prior_slot = slot;
    return true;
}

bool WindingVoltage_FrameReady(const AdcFrame_t *frame, unsigned stage, unsigned position)
{
    if (bank_ready && verified_epoch == frame->control_epoch) return true;
    return record_issue(VM_MODE_ERROR, frame, false, stage, position);
}

bool WindingVoltage_NextWindow(bool require_full, bool next_stage)
{
    if (require_full) {
        for (unsigned slot=0; slot<SLOTS; ++slot)
            if (slot_counts[slot] != samples_per_slot) return false;
    }
    memset(slot_counts, 0, sizeof(slot_counts));
    if (next_stage) have_slot = false;
    return true;
}

size_t WindingVoltage_FaultRecord(unsigned index, uint8_t *dst, size_t capacity)
{
    if (index!=0u || capacity<30u) return 0;
    const uint8_t tag[8]={'M','W','E','1',vm_witness.reason,vm_witness.stage,vm_witness.slot,0};
    const uint16_t raw[7]={vm_witness.position,vm_witness.protection,vm_witness.anchor,
                           vm_witness.moving,vm_witness.u,vm_witness.v,vm_witness.w};
    const uint32_t time[2]={vm_witness.epoch,vm_witness.tick};
    memcpy(dst,tag,8u); memcpy(dst+8,raw,14u); memcpy(dst+22,time,8u);
    return 30u;
}
#endif
