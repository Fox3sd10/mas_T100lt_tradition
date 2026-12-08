/*
 * @Author: 550wsleep 1329258004@qq.com
 * @Date: 2026-07-26 12:10:31
 * @LastEditors: 550wsleep 1329258004@qq.com
 * @LastEditTime: 2026-07-27 13:38:15
 * @FilePath: \mas_embedded_threadx\modules\algorithm\serial_leg_solution\solution_def.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */

#ifndef _SOLUTION_DEF_H_
#define _SOLUTION_DEF_H_

#include <stdint.h>

#define WHEEL_R 0.06f
#define phi_1_offset 176.92f
#define phi_4_offset 3.08f

#define ROBOT_MASS 12.0f
extern float theta_correct;
//观测器
typedef struct
{
    float phi_1_L; 
    float phi_4_L;
    float phi_1_R;
    float phi_4_R;
    float dphi_1_L;
    float dphi_4_L;
    float dphi_1_R;
    float dphi_4_R;
    float x_L;
    float dx_L;
    float x_R;
    float dx_R;
    float x;
    float dx;
    float pitch;
    float pitch_deg;
    float dpitch;
    float roll;
    float droll;
    float yaw;
    float dyaw;
    uint8_t initialized;
} observer;

//运动学解算
typedef struct
{
    float L_0;
    float dL_0;
    float ddL_0;
    float phi_0;
    float dphi_0;
    float theta;
    float dtheta;
    float last_theta;
    float dtheta_lpf;
    int theta_circle;
    float phi_2;
    float J_11;
    float J_12;
    float J_21;
    float J_22;
    uint8_t initialized;
} fk;

//LQR解算
typedef struct
{
    float TL;
    float TR;
    float Tpl;
    float Tpr;
} LQR;

//VMC解算
typedef struct
{
    float T_1_L;   
    float T_2_L;
    float T_1_R;
    float T_2_R;
} VMC;    

//腿长控制
typedef struct
{
    float target_length_L;
    float target_length_R;
    float F_L_pid;
    float F_R_pid;//vmc解算之前再加和roll补偿和重力补偿，双腿协调同理
} Length;
typedef struct{
    float left_leg_swing_set;
    float right_leg_swing_set;
    float left_leg_swing_out;
    float right_leg_swing_out;
} LegSwing;
//roll补偿
typedef struct
{
    float F_L_roll;
    float F_R_roll;
} roll_compf;
 
//双腿协调
typedef struct
{
    float Tp_L_coor;
    float Tp_R_coor;
} coordination ;

//气弹簧等效力
typedef struct
{
    float Fs_L;
    float Fs_R;
} GasSpring;
typedef struct
{
    float body_target_dx; /* 前后速度命令 m/s, 上推为正, ±2.0 */
    float turn_cmd;       /* 转向设定角命令 (rad), CH4, 满推 ±0.15 (符号实车修正) */
    float body_target_dy_out;
    float turn_cmd_out;
    float march_displacement;
    float gimbal_pitch;
    uint8_t gimbal_ok;
    uint8_t SW1;
    uint8_t SW2;
    uint8_t SW3;
    uint8_t SW4;
    uint16_t VRA;
    uint16_t VRB;
}  Chassis_Ctrl_Cmd_t;

typedef struct{
    uint8_t GetUpState;
    uint8_t JumpState;
    uint8_t UpStairState;
    uint8_t  AllSwitchState;
}ObsState;


/* 单腿一阶量的 α-β 跟踪状态, 由此积分出 ddL0/ddtheta —— kinematics 只给一阶量 */
typedef struct{
    float dL0;      /* 跟踪后的摆杆速度 (m/s) */
    float ddL0;     /* 摆杆加速度 (m/s^2) */
    float dtheta;   /* 跟踪后的摆角速度 (rad/s) */
    float ddtheta;  /* 摆角加速度 (rad/s^2) */
    uint8_t init;   /* 首拍已对齐标志 */
} LegDiff;

typedef struct{
    float F;       /* 摆杆轴向推力 (N), 方向与 VMC_calc 的 F 一致 */
    float TP;      /* 摆杆关节扭矩 (N·m), 方向与 VMC_calc 的 Tp 一致 */
    float P;       /* 竖直方向支撑分力 (N) */
    float FN;      /* 轮心处地面支撑力 (N) */
    float Zw_dott; /* 轮心竖直加速度 (m/s^2) */
} SupportForce;

typedef struct{
     float WheelAccelRight;
     float WheelAccelLeft;
     float WheelForceRight;
     float WheelForceLeft;

    float vv1;  /* 右腿: 轮端驱动力 tau/R (N) */
    float vv2;  /* 右腿: 摆杆轴向力水平分量 F*sin(theta) (N) */
    float vv3;  /* 右腿: 髋扭矩等效力 TP/L0*cos(theta) (N) */
    float vv4;  /* 右腿: 轮心水平惯性力 m*a_w (N) */

    float lv1;  /* 左腿: 同 vv1 */
    float lv2;  /* 左腿: 同 vv2 */
    float lv3;  /* 左腿: 同 vv3 */
    float lv4;  /* 左腿: 同 vv4 */

    /* 碰撞冲击检测: WheelForce 两级高通后的幅值, 只保留 15 Hz 以上的突变,
     * 步态力(2 Hz 以下, 占 WheelForce 方差的 83%)被滤掉 */
    float hit_amp_R;
    float hit_amp_L;
    uint8_t hit_R;  /* 右轮撞到东西 */
    uint8_t hit_L;  /* 左轮撞到东西 */
} WheelCollisionForce;

typedef struct{
    float ExernalForce;
} ProactiveCompliancePredict;
#endif /* _SOLUTION_DEF_H_ */
