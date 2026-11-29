#include"ProactiveCompliance.h"
#include"solution_def.h"
#include "GetOffGround.h"
#include "module_ins.h"
#include "kinematics.h"
#include"LQR_leg.h"

#define KF_ACCEL_AXIS  1
ProactiveCompliancePredict ExternalForce;
extern float theta_correct;

void ExternalForcePridict(uint8_t enable)
{
    float theta_stable_r=theta_correct;
    float theta_stable_l=theta_correct;
    const SupportForce *SF_LEFT = GetOffGround_left();
    const SupportForce *SF_RIGHT= GetOffGround_right();
    const Ins_t *ins  = Module_INS_get();    
    const fk    *ki_L = kinematics_get_left();
    const fk    *ki_R = kinematics_get_right();
    const LQR   *lqr  = LQR_get();
    if(!enable){
        ExternalForce.ExernalForce=0.0;
    }else{ 
         if(lqr->TL>-0.2&&lqr->TL<0.2&&lqr->Tpl<0.2&&lqr->Tpl>-0.2&&ki_L->theta<0.10&&ki_L->theta>-0.10){theta_stable_l=ki_L->theta;}
         if(lqr->TR>-0.2&&lqr->TR<0.2&&lqr->Tpr<0.2&&lqr->Tpr>-0.2&&ki_R->theta<0.10&&ki_R->theta>-0.10){theta_stable_r=ki_R->theta;}
        ExternalForce.ExernalForce=SF_LEFT->FN*arm_sin_f32(ki_L->theta-theta_stable_l)
                                    + SF_RIGHT->FN*arm_sin_f32(ki_R->theta-theta_stable_r)
                                    + ROBOT_MASS*ins->MotionAccel_b[KF_ACCEL_AXIS];
    }

}

const ProactiveCompliancePredict *GetExternalForce(void) {return &ExternalForce;}