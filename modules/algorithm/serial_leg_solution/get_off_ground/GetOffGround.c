#include "GetOffGround.h"
#include "kinematics.h"
#include "module_ins.h"
#include "solution_def.h"
#include "arm_math.h"
#include "gas_spring.h"
/* 轮系质量 (kg) */
#define SUPPORT_WHEEL_MASS 0.5f
/* 重力加速度 (m/s^2) */
#define SUPPORT_G          9.8f
/* 与控制周期一致 (s), 仅用于二阶差分 */
#define SUPPORT_DT         0.002f
/* 二阶差分 EMA: 新值权重, 压差分噪声 (与原工程 0.7 一致) */
#define SUPPORT_DD_ALPHA   0.7f



static LegDiff      diff_L;
static LegDiff      diff_R;
static SupportForce support_L;
static SupportForce support_R;

/* 一阶量差分出二阶量, EMA 平滑 */
static void _leg_diff(LegDiff *d, float dL0, float dtheta)
{
    d->ddL0        = (dL0 - d->last_dL0) / SUPPORT_DT * SUPPORT_DD_ALPHA + d->ddL0 * (1.0f - SUPPORT_DD_ALPHA);
    d->ddtheta     = (dtheta - d->last_dtheta) / SUPPORT_DT * SUPPORT_DD_ALPHA + d->ddtheta * (1.0f - SUPPORT_DD_ALPHA);
    d->last_dL0    = dL0;
    d->last_dtheta = dtheta;
}

/*
 * VMC 逆解: 正向映射见 VMC.c
 *     T_1 = J_11 * F + J_21 * Tp
 *     T_2 = J_12 * F + J_22 * Tp
 * 即 [T_1; T_2] = [[J_11, J_21], [J_12, J_22]] * [F; Tp], 对其求逆。
 * 返回 0 表示雅可比奇异, 此时 F/TP 置 0。
 */
static uint8_t _vmc_inverse(const fk *k, float T1, float T2, float *F, float *TP)
{
    float det = k->J_11 * k->J_22 - k->J_21 * k->J_12;
    if (fabsf(det) < 1e-6f)
    { 
        *F  = 0.0f;
        *TP = 0.0f;
        return 0;
    }
    float inv_det = 1.0f / det;
    *F            = (k->J_22 * T1 - k->J_21 * T2) * inv_det;
    *TP           = (-k->J_12 * T1 + k->J_11 * T2) * inv_det;
    return 1;
}

/*
 * 取单腿两个关节的输出力矩, 符号折算到 VMC 的 T_1/T_2 约定:
 * [0]hip_4→T_2_L  [1]hip_3→-T_2_R  [2]hip_2→-T_1_R  [3]hip_1→T_1_L
 * 右腿两关节与左腿镜像安装, 故取反, 与 observer 里右腿角度取反一致。
 */
static void _leg_joint_torque(DM_Motor_t *motor_8009[], uint8_t is_left, float *T1, float *T2)
{
    if (is_left)
    {
        *T1 = motor_8009[3]->measure.torque; /* hip_1 */
        *T2 = motor_8009[0]->measure.torque; /* hip_4 */
    }
    else
    {
        *T1 = -motor_8009[2]->measure.torque; /* hip_2 */
        *T2 = -motor_8009[1]->measure.torque; /* hip_3 */
    }
}

/*
 * 单腿支撑力合成:
 *   z       = -L0*cos(theta)                    轮心相对机体的竖直位置
 *   Zw_dott = a_up + z''                        轮心竖直加速度, 其中
 *             z'' = -ddL0*cos + 2*dL0*dtheta*sin + L0*ddtheta*sin + L0*dtheta^2*cos
 *   P       = F*cos(theta) + TP/L0*sin(theta)   竖直方向支撑分力
 *   FN      = P + mw*g + mw*Zw_dott             轮心处地面支撑力
 * 注意: 原工程末项写成 theta*theta (角度平方, 量纲不是加速度), 已按 z'' 修正为 dtheta^2。
 */
static void _support_calc(const fk *k, const LegDiff *d, float a_up, float T1, float T2, SupportForce *out)
{
    float F, TP;
    _vmc_inverse(k, T1, T2, &F, &TP);

    float c   = arm_cos_f32(k->theta);
    float s   = arm_sin_f32(k->theta);
    float dth = k->dtheta;

    out->F       = F;
    out->TP      = TP;
    out->Zw_dott = a_up - d->ddL0 * c + 2.0f * k->dL_0 * dth * s + k->L_0 * d->ddtheta * s + k->L_0 * dth * dth * c;

    out->P  = F * c + TP / k->L_0 * s;
    out->FN = out->P + SUPPORT_WHEEL_MASS * SUPPORT_G + SUPPORT_WHEEL_MASS * out->Zw_dott;
}

void GetOffGround_calc(DM_Motor_t *motor_8009[])
{
    const fk    *ki_L = kinematics_get_left();
    const fk    *ki_R = kinematics_get_right();
    const Ins_t *ins  = Module_INS_get();
    const GasSpring *gs = gas_spring_get();

    if (ki_L == NULL || ki_R == NULL || ins == NULL) return;

    float T1, T2;
    float a_up = ins->MotionAccel_n[2]; /* 绝对系竖直加速度, 已去重力 */

    _leg_joint_torque(motor_8009, 1, &T1, &T2);
    _leg_diff(&diff_L, ki_L->dL_0, ki_L->dtheta);
    _support_calc(ki_L, &diff_L, a_up, T1, T2, &support_L);
    support_L.FN-=gs->Fs_L;

    _leg_joint_torque(motor_8009, 0, &T1, &T2);
    _leg_diff(&diff_R, ki_R->dL_0, ki_R->dtheta);
    _support_calc(ki_R, &diff_R, a_up, T1, T2, &support_R);
    support_R.FN-=gs->Fs_R;
}

const SupportForce *GetOffGround_left(void) { return &support_L; }

const SupportForce *GetOffGround_right(void) { return &support_R; }

const LegDiff *GetLegDiff_left(void) {return &diff_L;}

const LegDiff *GetLegDiff_right(void) {return &diff_R;}