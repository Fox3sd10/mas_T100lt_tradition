#include"WheelCollisionForce.h"
#include "GetOffGround.h"
#include "kinematics.h"
#include "module_ins.h"
#include "solution_def.h"
#include "arm_math.h"
#include "gas_spring.h"
#include"observer.h"
#include <math.h>

WheelCollisionForce collision_wheel;
#define KF_ACCEL_AXIS  1
#define Wheel_R 0.06
#define Wheel_mass 1.0
#define WHEEL_FORCE_LPF 0.3f

/*
 * 碰撞冲击检测
 * 行走时 WheelForce 大部分都是建模不精确的静态的分量，考虑到我们只需要撞到东西时的瞬态冲击，故用两级一阶高通滤掉低频的准静态分量,
 * 撞到东西是 10~30 ms 的瞬态, 能量在 15 Hz 以上。两级一阶高通把它分开:
 * 抓包里两级 15 Hz 高通后运动段标准差从 14.0 N 降到 0.54 N。
 * 高通同时把 F/TP 准静态反解的建模误差(集中在低频)一起滤掉。
 */
#define HIT_HP_ALPHA  0.188f   /* 2*pi*15/500, 按 500 Hz 控制周期算 */
#define HIT_ON        10.0f    /* 进阈值 (N), 对 0.54 N 底噪约 18 sigma */
#define HIT_PEAK      15.0f    /* 单拍即触发的硬阈值 (N), 压掉单拍噪声毛刺 */
#define HIT_OFF        5.0f    /* 回滞出阈值 (N) */
#define HIT_CONFIRM    2u      /* 10~15 N 区间需连续超限拍数 */
#define HIT_HOLD      400u     /* 触发后保持 100 拍 = 200 ms */

static float    hit_lp1_R, hit_lp2_R, hit_lp1_L, hit_lp2_L;
static uint16_t hit_cnt_R,  hit_cnt_L;
static uint8_t  hit_run_R, hit_run_L;

/* 两级一阶高通（1-低通滤波） , 返回 15 Hz 以上的分量 */
static float hit_high_pass(float x, float *lp1, float *lp2)
{
    *lp1 += HIT_HP_ALPHA * (x - *lp1);
    float s1 = x - *lp1;
    *lp2 += HIT_HP_ALPHA * (s1 - *lp2);
    return s1 - *lp2;
}

/* 阈值 + 连续确认 + 回滞 + 保持, 返回 1 表示本拍判定为碰撞 */
static uint8_t hit_judge(float amp, uint16_t *cnt, uint8_t *run)
{
    float a = fabsf(amp);

    if (a > HIT_ON) {
        if (*run < HIT_CONFIRM) (*run)++;
    } else {
        *run = 0;
    }

    /* 超过硬阈值的单拍冲击直接触发, 10~15 N 要连续两拍 */
    if (a > HIT_PEAK || *run >= HIT_CONFIRM) {
        *cnt = HIT_HOLD;
    } else if (*cnt && a < HIT_OFF) {
        (*cnt)--;
    }
    return (*cnt > 0) ? 1u : 0u;
}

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

    /* ---- 碰撞冲击检测 (左右各一路) ---- */
    collision_wheel.hit_amp_R = hit_high_pass(collision_wheel.WheelForceRight,
                                              &hit_lp1_R, &hit_lp2_R);
    collision_wheel.hit_amp_L = hit_high_pass(collision_wheel.WheelForceLeft,
                                              &hit_lp1_L, &hit_lp2_L);
    collision_wheel.hit_R = hit_judge(collision_wheel.hit_amp_R, &hit_cnt_R, &hit_run_R);
    collision_wheel.hit_L = hit_judge(collision_wheel.hit_amp_L, &hit_cnt_L, &hit_run_L);
}
  
const WheelCollisionForce *GetCollisionForce(void){return &collision_wheel;}
