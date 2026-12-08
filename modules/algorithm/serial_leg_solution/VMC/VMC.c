/*
 * @Author: 550wsleep 1329258004@qq.com
 * @Date: 2026-07-26 12:10:31
 * @LastEditors: 550wsleep 1329258004@qq.com
 * @LastEditTime: 2026-10-06 15:19:32
 * @FilePath: \mas_embedded_threadx\modules\algorithm\serial_leg_solution\VMC\VMC.c
 * @Description: VMC虚功解算
 */
#include "VMC.h"
#include "solution_def.h"
#include "length_control.h"
#include "observer.h"
#include "kinematics.h"
#include "LQR_leg.h"
#include "leg_coor.h"
#include "gas_spring.h"
#include "roll_control.h"
#include "arm_math.h"
#include "car_state.h"
#include "leg_swing.h"


static VMC VMC_ctrl;
// float F_L;
// float F_R;
// float Tp_L;
// float Tp_R;
//float FPIDL;
//float FPIDR;


    float F_L, F_R, Tp_L, Tp_R;
void  VMC_calc(ObsState *obs_state)
{
    const Length       *le   = Length_get();
    const fk           *ki_L = kinematics_get_left();
    const fk           *ki_R = kinematics_get_right();
    const LQR          *lqr  = LQR_get();
    const coordination *coor = leg_coor_get();
    const GasSpring    *gs   = gas_spring_get();
    const roll_compf   *rc   = roll_comf_get();
    const LegSwing     *lw   = leg_swing_get();


  //  float F_L, F_R, Tp_L, Tp_R;

    if ((obs_state->GetUpState&0x40))
    {
        // 正常平衡: 重力补偿 + 腿长PID + roll - 气弹簧, coor 全量
        F_L = ROBOT_MASS * 9.8f / 2.0f / arm_cos_f32(ki_L->theta) - rc->F_L_roll + le->F_L_pid - gs->Fs_L;
        F_R = ROBOT_MASS * 9.8f / 2.0f / arm_cos_f32(ki_R->theta) - rc->F_R_roll + le->F_R_pid - gs->Fs_R;
        Tp_L = lqr->Tpl + coor->Tp_L_coor; 
        Tp_R = lqr->Tpr + coor->Tp_R_coor;
        // Tp_L = lqr->Tpl; 
        // Tp_R = lqr->Tpr;

        // F_L =  - gs->Fs_L;
        // F_R =  - gs->Fs_R;
        // Tp_L = 0.0; 
        // Tp_R = 0.0; 
    }
    else 
    {
        F_L = le->F_L_pid - gs->Fs_L;
        F_R = le->F_R_pid - gs->Fs_R;
        Tp_L = lw->left_leg_swing_out; 
        Tp_R = lw->right_leg_swing_out; 
        
        // F_L =  - gs->Fs_L;
        // F_R =  - gs->Fs_R;
        // Tp_L = 0.0; 
        // Tp_R = 0.0; 
    }

    

    VMC_ctrl.T_1_L = ki_L->J_11 * F_L + ki_L->J_21 * Tp_L;
    VMC_ctrl.T_2_L = ki_L->J_12 * F_L + ki_L->J_22 * Tp_L;

    VMC_ctrl.T_1_R = ki_R->J_11 * F_R + ki_R->J_21 * Tp_R;
    VMC_ctrl.T_2_R = ki_R->J_12 * F_R + ki_R->J_22 * Tp_R;
}

const VMC *VMC_get()
{
    return &VMC_ctrl;
}
