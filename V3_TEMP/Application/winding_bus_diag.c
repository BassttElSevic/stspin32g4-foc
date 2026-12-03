#ifdef M3508_WINDING
#include "winding_bus_diag.h"
#include "pwm_driver.h"
#include "winding_adc_timing.h"
#include <string.h>

enum { SLOTS = ADC_VOLTAGE_SWEEP_SLOTS, RECORDS = SLOTS+2, TARGET = 256 };
_Static_assert(SLOTS==32, "MWV2 slots");
typedef enum { UNUSED, INITIALIZING, BASELINE, WAIT_ROTATION, ROTATING, RESTORE, READY } DiagPhase;
typedef enum { GOOD, BRIDGE_ACTIVE, TRANSITION_TIMEOUT, INVALID_BANK, SLOT_OR_EPOCH_GAP,
               BUS_DISAGREEMENT, DEADLINE } DiagIssue;
typedef struct {
    uint16_t count, min_vm, max_vm, u_at_max, v_at_max, w_at_max, latest_vm;
    uint32_t sum_vm;
    uint16_t min_moving, max_moving, vm_at_moving_max;
    uint32_t sum_moving;
} BusRecord;
static BusRecord records[RECORDS];
static volatile DiagPhase phase;
static volatile DiagIssue issue;
static uint32_t start_tick, transition_tick, last_epoch;
static unsigned rotating_frames, last_slot;
static bool have_epoch, have_slot;

static void note(DiagIssue problem)
{
    if (issue==GOOD) issue=problem;
}

static void restore(uint32_t now)
{
    Adc_SetPhaseVoltageSweep(false);
    transition_tick=now;
    phase=RESTORE;
}

static void finish(void)
{
    Adc_SetPhaseVoltageSweep(false);
    phase=READY;
}

bool WindingBus_Active(void)
{
    DiagPhase state=phase;
    if (state==UNUSED || state==READY) return false;
    if (state!=INITIALIZING && Board_NowTicks()-start_tick > 2u*Board_Timing()->tick_hz) {
        /* Also terminate if the ADC callbacks have stopped entirely. */
        uint32_t key=Board_EnterCritical();
        if (phase!=UNUSED && phase!=READY && phase!=INITIALIZING &&
            Board_NowTicks()-start_tick > 2u*Board_Timing()->tick_hz) {
            note(DEADLINE);
            finish();
        }
        Board_ExitCritical(key);
    }
    return phase!=READY && phase!=UNUSED;
}

bool WindingBus_Begin(void)
{
    const BoardTiming_t *t=Board_Timing();
    if (!t || !WindingAdc_GridValid(t)) return false;
    uint32_t key=Board_EnterCritical();
    if ((phase!=UNUSED && phase!=READY) || !Pwm_BridgeIsOff()) {
        Board_ExitCritical(key);
        return false;
    }
    phase=INITIALIZING;
    Board_ExitCritical(key);
    memset(records,0,sizeof(records));
    issue=GOOD;
    have_epoch=false;
    have_slot=false;
    rotating_frames=0;
    key=Board_EnterCritical();
    if (!Pwm_BridgeIsOff()) {
        note(BRIDGE_ACTIVE);
        finish();
        Board_ExitCritical(key);
        return false;
    }
    start_tick=transition_tick=Board_NowTicks();
    Adc_SetPhaseVoltageSweep(false);
    phase=BASELINE;
    Board_ExitCritical(key);
    return true;
}

static void add_sample(unsigned index, const AdcVoltageBank_t *bank, const AdcFrame_t *frame)
{
    const bool rolling=bank->group.slot!=ADC_VOLTAGE_FIXED_SLOT;
    const unsigned off=rolling?WINDING_ADC_ANCHOR_OFFSET:2u*(bank->group.scans-1u);
    const unsigned moving_offset=rolling?WINDING_ADC_MOVING_OFFSET:off;
    /* A fixed five-scan baseline supplies a single comparison value. In
       rotation, retain both the anchor VM and the independent moving VM. */
    const uint16_t vm=frame->raw[0];
    const uint16_t moving=bank->wb[moving_offset+1u];
    if (!(frame->valid_rank_mask&ADC_VBUS_RANK_MASK) || !frame->bus_valid ||
        bank->wb[off+1u]!=vm) note(BUS_DISAGREEMENT);
    BusRecord *r=&records[index];
    if (r->count>=TARGET) {
        note(SLOT_OR_EPOCH_GAP);
        return;
    }
    if (!r->count || vm<r->min_vm) r->min_vm=vm;
    if (!r->count || vm>r->max_vm) {
        r->max_vm=vm;
        r->u_at_max=bank->uv[off];
        r->v_at_max=bank->uv[off+1u];
        r->w_at_max=bank->wb[off];
    }
    if (!r->count || moving<r->min_moving) r->min_moving=moving;
    if (!r->count || moving>r->max_moving) {
        r->max_moving=moving;
        r->vm_at_moving_max=vm;
    }
    r->latest_vm=vm;
    r->sum_vm+=vm;
    r->sum_moving+=moving;
    ++r->count;
}

void WindingBus_Frame(const AdcFrame_t *frame)
{
    if (!frame || frame->carrier_complete || phase==UNUSED || phase==READY || phase==INITIALIZING) return;
    if (!Pwm_BridgeIsOff()) {
        note(BRIDGE_ACTIVE);
        finish();
        return;
    }
    uint32_t now=Board_NowTicks();
    if ((phase==WAIT_ROTATION || (phase==RESTORE && !records[RECORDS-1u].count) ||
         (phase==BASELINE && !records[0].count)) &&
        now-transition_tick > Board_Timing()->tick_hz/5u) {
        note(TRANSITION_TIMEOUT);
        if (phase==RESTORE) finish();
        else restore(now);
        return;
    }
    if (have_epoch && frame->control_epoch!=last_epoch+1u) note(SLOT_OR_EPOCH_GAP);
    last_epoch=frame->control_epoch;
    have_epoch=true;

    AdcVoltageBank_t bank;
    bool valid=Adc_CapturePhaseBank(frame->control_epoch-1u,&bank)==PLATFORM_OK;
    bool fixed=valid && bank.group.scans==5u && bank.group.slot==ADC_VOLTAGE_FIXED_SLOT;
    bool rotating=valid && bank.group.scans==WINDING_ADC_SCANS && bank.group.slot<SLOTS;
    if (!fixed && !rotating) note(INVALID_BANK);
    if (phase==BASELINE || phase==RESTORE) {
        unsigned row=phase==BASELINE?0u:RECORDS-1u;
        if (!fixed) {
            if (records[row].count) note(INVALID_BANK);
            return;
        }
        add_sample(row,&bank,frame);
        if (records[row].count==TARGET) {
            if (phase==BASELINE) {
                Adc_SetPhaseVoltageSweep(true);
                transition_tick=now;
                phase=WAIT_ROTATION;
            } else finish();
        }
        return;
    }
    if (phase==WAIT_ROTATION) {
        if (!rotating) return;
        phase=ROTATING;
    }
    if (rotating) {
        unsigned slot=bank.group.slot;
        if ((!have_slot && slot!=0u) || (have_slot && slot!=(last_slot+1u)%SLOTS))
            note(SLOT_OR_EPOCH_GAP);
        last_slot=slot;
        have_slot=true;
        add_sample(slot+1u,&bank,frame);
    } else note(INVALID_BANK);
    if (++rotating_frames==SLOTS*TARGET) {
        for (unsigned slot=0;slot<SLOTS;++slot)
            if (records[slot+1u].count!=TARGET) note(SLOT_OR_EPOCH_GAP);
        restore(now);
    }
}

size_t WindingBus_Result(unsigned index,uint8_t *dst,size_t capacity)
{
    if (!dst || index>=RECORDS || capacity<36u || WindingBus_Active() || phase!=READY) return 0;
    /* The foreground owns result requests and Begin; IRQs leave READY intact. */
    const BusRecord *r=&records[index];
    uint8_t tag[8]={'M','W','V','2',(uint8_t)index,issue==GOOD?1u:2u,(uint8_t)issue,0};
    const uint16_t values[7]={r->count,r->min_vm,r->max_vm,r->u_at_max,r->v_at_max,r->w_at_max,r->latest_vm};
    memcpy(dst,tag,sizeof(tag));
    memcpy(dst+8,values,sizeof(values));
    memcpy(dst+22,&r->sum_vm,4);
    const uint16_t moving[3]={r->min_moving,r->max_moving,r->vm_at_moving_max};
    memcpy(dst+26,moving,6u);
    memcpy(dst+32,&r->sum_moving,4u);
    return 36u;
}
#endif
