#include "if_field.h"
void IfField_Step(IfCommand_t *f,const IfRamp_t *law,bool ramping,float dt_s,float ramp_age_s)
{
    float fraction=1.0f;
    const float previous=f->speed_rad_s;
    if(ramping){
        const float step=dt_s*law->acceleration_rad_s2;
        f->speed_rad_s=step>0.0f?Math_SlewStep(previous,law->speed_target_rad_s,step):
                                  law->speed_target_rad_s;
        fraction=Math_Clamp(ramp_age_s/law->ramp_s,0.0f,1.0f);
    }
    f->angle_rad=Math_WrapRadians(f->angle_rad+0.5f*(previous+f->speed_rad_s)*law->pole_pairs*dt_s);
    f->current_a.d=law->alignment_a+(law->drive_d_a-law->alignment_a)*fraction;
    f->current_a.q=law->drive_q_a*fraction;
}
