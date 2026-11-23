/*
 * @Description: 支撑力解算 —— 由关节力矩反解摆杆推力 F/关节扭矩 TP,
 *               再合成轮心处的竖直支撑力 FN
 *               移植自 luntui2 工程的 inv_VMC + support_power_cultive_left/right
 */

#ifndef _GET_OFF_GROUND_H_
#define _GET_OFF_GROUND_H_

#include "solution_def.h"
#include "motor_damiao.h"
#include "solution_def.h"


/**
 * @brief  左右腿支撑力解算
 * @param  motor_8009: 四个髋关节电机, 下标映射与 observer/VMC 一致
 *                     [0]hip_4→T_2_L  [1]hip_3→T_2_R  [2]hip_2→T_1_R  [3]hip_1→T_1_L
 * @retval 无
 */
void GetOffGround_calc(DM_Motor_t *motor_8009[]);

const SupportForce *GetOffGround_left(void);

const SupportForce *GetOffGround_right(void);

const LegDiff *GetLegDiff_left(void);

const LegDiff *GetLegDiff_right(void);
#endif /* _GET_OFF_GROUND_H_ */
