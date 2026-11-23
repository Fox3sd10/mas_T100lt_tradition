#include"WheelCollisionForce.h"
#include "GetOffGround.h"
#include "kinematics.h"
#include "module_ins.h"
#include "solution_def.h"
#include "arm_math.h"
#include "gas_spring.h"
#include"observer.h"

WheelCollisionForce collision_wheel;
/* 机身前后加速度所在轴 (0/1/2), 需按实车安装确认 */
#define KF_ACCEL_AXIS  1
#define Wheel_R 0.006
#define Wheel_mass 0.3
void WheelCollisionForceCultive(DJI_Motor_t *M3508[]){

    const SupportForce *SF_LEFT = GetOffGround_left();
    const SupportForce *SF_RIGHT= GetOffGround_right();
    const fk    *ki_L = kinematics_get_left();
    const fk    *ki_R = kinematics_get_right();
    const Ins_t *ins  = Module_INS_get();
    const LegDiff *leg_diff_l =GetLegDiff_left();
    const LegDiff *leg_diff_r =GetLegDiff_right();

    collision_wheel.WheelAccelRight = -ins->MotionAccel_b[KF_ACCEL_AXIS] 
                                        + leg_diff_r->ddL0*arm_sin_f32(ki_R->theta) 
                                        + leg_diff_r->ddtheta*ki_R->L_0*arm_cos_f32(ki_R->theta);

    collision_wheel.WheelAccelLeft =  -ins->MotionAccel_b[KF_ACCEL_AXIS] 
                                        + leg_diff_l->ddL0*arm_sin_f32(ki_L->theta) 
                                        + leg_diff_l->ddtheta*ki_L->L_0*arm_cos_f32(ki_L->theta);

    collision_wheel.WheelForceRight = M3508[1]->measure.real_current*3.125e-4f*Wheel_R 
                                        - SF_RIGHT->FN*arm_sin_f32(ki_R->theta) 
                                        -SF_RIGHT->TP*ki_R->L_0*arm_cos_f32(ki_R->theta) 
                                        - Wheel_mass*collision_wheel.WheelAccelRight;
    collision_wheel.WheelForceLeft = M3508[0]->measure.real_current*3.125e-4f*Wheel_R 
                                        - SF_LEFT->FN*arm_sin_f32(ki_L->theta) 
                                        -SF_LEFT->TP*ki_L->L_0*arm_cos_f32(ki_L->theta) 
                                        - Wheel_mass*collision_wheel.WheelAccelLeft;

}

const WheelCollisionForce *GetCollisionForce(void){return &collision_wheel;}