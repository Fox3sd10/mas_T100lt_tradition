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
#define Wheel_R 0.06
#define Wheel_mass 1.0
/* 一阶低通: 新值权重 */
#define WHEEL_FORCE_LPF 0.3f

/*
 * 轮子水平方向受力平衡 (沿 x 正向为正):
 *     F_ext = tau/R  -  F*sin(theta)  +  TP/L0*cos(theta)  -  m*a_w
 * tau/R 为轮端驱动力, F 为摆杆轴向力(已含气弹簧), TP/L0 为髋扭矩等效横向力,
 * m*a_w 为轮心水平惯性力。轮子静止且无力矩时该和应为 0。
 * 左右两腿结构镜像, 只有电机电流符号不同(左 +, 右 -), 其余同构。
 */
void WheelCollisionForceCultive(DJI_Motor_t *M3508[]){

    const SupportForce *SF_LEFT = GetOffGround_left();
    const SupportForce *SF_RIGHT= GetOffGround_right();
    const fk    *ki_L = kinematics_get_left();
    const fk    *ki_R = kinematics_get_right();
    const Ins_t *ins  = Module_INS_get();
    const LegDiff *leg_diff_l =GetLegDiff_left();
    const LegDiff *leg_diff_r =GetLegDiff_right();

    /* 轮心水平加速度先算, vv4/lv4 用同一拍的值 */
    collision_wheel.WheelAccelRight = -ins->MotionAccel_b[KF_ACCEL_AXIS] 
                                        + leg_diff_r->ddL0*arm_sin_f32(ki_R->theta) 
                                        + leg_diff_r->ddtheta*ki_R->L_0*arm_cos_f32(ki_R->theta);

    collision_wheel.WheelAccelLeft =  -ins->MotionAccel_b[KF_ACCEL_AXIS] 
                                        + leg_diff_l->ddL0*arm_sin_f32(ki_L->theta) 
                                        + leg_diff_l->ddtheta*ki_L->L_0*arm_cos_f32(ki_L->theta);

    /* ---- 右腿 ---- */
    collision_wheel.vv1=(-M3508[1]->measure.real_current*3.125e-4f/Wheel_R)*WHEEL_FORCE_LPF
                        +collision_wheel.vv1*(1.0f-WHEEL_FORCE_LPF);
    collision_wheel.vv2=SF_RIGHT->F*arm_sin_f32(ki_R->theta);
    collision_wheel.vv3=SF_RIGHT->TP/ki_R->L_0*arm_cos_f32(ki_R->theta);
    collision_wheel.vv4=(Wheel_mass*collision_wheel.WheelAccelRight)*WHEEL_FORCE_LPF
                        +collision_wheel.vv4*(1.0f-WHEEL_FORCE_LPF);

    collision_wheel.WheelForceRight =  collision_wheel.vv1
                                        - collision_wheel.vv2
                                        + collision_wheel.vv3
                                        - collision_wheel.vv4;

    /* ---- 左腿 (镜像, 电流取正) ---- */
    collision_wheel.lv1=( M3508[0]->measure.real_current*3.125e-4f/Wheel_R)*WHEEL_FORCE_LPF
                        +collision_wheel.lv1*(1.0f-WHEEL_FORCE_LPF);
    collision_wheel.lv2=SF_LEFT->F*arm_sin_f32(ki_L->theta);
    collision_wheel.lv3=SF_LEFT->TP/ki_L->L_0*arm_cos_f32(ki_L->theta);
    collision_wheel.lv4=(Wheel_mass*collision_wheel.WheelAccelLeft)*WHEEL_FORCE_LPF
                        +collision_wheel.lv4*(1.0f-WHEEL_FORCE_LPF);

    collision_wheel.WheelForceLeft = collision_wheel.lv1
                                        - collision_wheel.lv2
                                        + collision_wheel.lv3
                                        - collision_wheel.lv4;
 
}
  
const WheelCollisionForce *GetCollisionForce(void){return &collision_wheel;}
