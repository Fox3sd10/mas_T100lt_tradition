/*
 * @Author: 550wsleep 1329258004@qq.com
 * @Date: 2026-09-15 18:34:09
 * @LastEditors: 550wsleep 1329258004@qq.com
 * @LastEditTime: 2026-09-15 18:47:14
 * @FilePath: \mas_embedded_threadx\modules\algorithm\serial_leg_solution\gas_spring\gas_spring.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include "gas_spring.h"
#include "arm_math.h"
#include "observer.h"
#include "kinematics.h"

static GasSpring gs;
void gas_spring_init(void)
{
    gs.Fs_L = 0.0f;
    gs.Fs_R = 0.0f;
}

static float _fs_scale(float L_0)
{
    float k = -2.8196f * L_0 * L_0 + 0.2162f * L_0 + 1.0696f;

    if (k > 1.05f) k = 1.05f;
    if (k < 0.85f) k = 0.85f;
    return k;
}

static float _calc_Fs(float phi_2, float phi_1, float L_0)
{
    float curtine_phi2 = phi_2 + PI - phi_1 - curtine_theta2;

    float L4_sq = L3*L3 + L6*L6 - 2.0f*L3*L6*arm_cos_f32(curtine_phi2);
    if (L4_sq < 0.0f) L4_sq = 0.0f;
    float L4 = sqrtf(L4_sq);
    if (L4 < GAS_SPRING_L4_EPS) L4 = GAS_SPRING_L4_EPS;

    float sin_den = arm_sin_f32(curtine_phi2 + curtine_theta2);
    if (fabsf(sin_den) < GAS_SPRING_SIN_EPS)
        sin_den = (sin_den >= 0.0f) ? GAS_SPRING_SIN_EPS : -GAS_SPRING_SIN_EPS;

    float Fs_out = Fs*L3*L6*arm_sin_f32(curtine_phi2)*L_0/(L1*L2*sin_den*L4);

    return Fs_out;
}

void gas_spring_calc_left(uint8_t enable)
{
    const observer *obs = observer_get();
    const fk       *ki  = kinematics_get_left();
    if (obs == NULL || ki == NULL) return;
    if (!enable) {
        gs.Fs_L = 0.0f;
        return;
    }
    gs.Fs_L = _calc_Fs(ki->phi_2, obs->phi_1_L, ki->L_0) * _fs_scale(ki->L_0);
}

void gas_spring_calc_right(uint8_t enable)
{
    const observer *obs = observer_get();
    const fk       *ki  = kinematics_get_right();
    if (obs == NULL || ki == NULL) return;
    if (!enable) {
        gs.Fs_R = 0.0f;
        return;
    }
    gs.Fs_R = _calc_Fs(ki->phi_2, obs->phi_1_R, ki->L_0) * _fs_scale(ki->L_0);
}

void gas_spring_calc(uint8_t enable)
{
    gas_spring_calc_left(enable);
    gas_spring_calc_right(enable);
}

const GasSpring *gas_spring_get(void)
{
    return &gs;
}