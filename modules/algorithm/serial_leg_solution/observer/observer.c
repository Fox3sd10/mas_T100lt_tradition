/*
 * @Author: error: error: git config user.name & please set dead value or install git && error: git config user.email & please set dead value or install git & please set dead value or install git
 * @Date: 2026-07-25 19:41:18
 * @LastEditors: 550wsleep 1329258004@qq.com
 * @LastEditTime: 2026-09-17 17:39:34
 * @FilePath: \mas_embedded_threadx\modules\algorithm\serial_leg_solution\observer\observer.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include "observer.h"
#include "module_ins.h"
#include "module_bmi088.h"
#include "solution_def.h"
#include "user_lib.h"
#include "motor_damiao.h"
#include "motor_dji.h"
#include "arm_math.h"  

static observer obs;  
const Ins_t           *ins = NULL;
const Bmi088_device_t *bmi = NULL;

/* ---- 卡尔曼滤波标定参数 ---- */
/* 未建模加速度标准差 (m/s^2), 含 IMU 噪声、LPF 滞后与腿摆动等模型误差 */
#define KF_ACC_NOISE   5.0f
/* 轮速量测方差 (m/s)^2, 约 (0.1 m/s)^2; 打滑由新息门控处理, 不再靠放大 R */
#define KF_V_MEAS_VAR  0.01f
/* 新息门限 (sigma 倍数), 超限判定轮子打滑/传感器异常, 该拍只预测不校正 */
#define KF_GATE_SIGMA  3.0f
/* 机身前后加速度所在轴 (0/1/2), 需按实车安装确认 */
#define KF_ACCEL_AXIS  1

Kalman_t KF;

void observer_init(DM_Motor_t *motor_8009[], DJI_Motor_t *motor_3508[])
{
    Kalman_Init(&KF,KF_STATE_DIM, KF_CTRL_DIM, KF_MEASURE_DIM);
    ins = Module_INS_get();
    bmi = Module_BMI088_get_device();
    obs.phi_1_L = motor_8009[3]->base.measure.single_round_angle+phi_1_offset*DEGREE_2_RAD;
    obs.dphi_1_L = motor_8009[3]->base.measure.speed_rad;
    obs.phi_4_L = motor_8009[0]->base.measure.single_round_angle+phi_4_offset*DEGREE_2_RAD;
    obs.dphi_4_L = motor_8009[0]->base.measure.speed_rad;
    obs.phi_1_R = - motor_8009[2]->base.measure.single_round_angle+phi_1_offset*DEGREE_2_RAD;
    obs.dphi_1_R = - motor_8009[2]->base.measure.speed_rad;
    obs.phi_4_R = - motor_8009[1]->base.measure.single_round_angle+phi_4_offset*DEGREE_2_RAD;
    obs.dphi_4_R = - motor_8009[1]->base.measure.speed_rad;
    /* 左轮反馈取负 (两轮镜像安装, 前进时左轮 3508 转速为负) 存疑待修改 */
    /* 3508 反馈为转子量, 轮子位移/速度需 ÷gear_ratio */
    obs.x_L     = -motor_3508[0]->base.measure.total_angle / motor_3508[0]->base.info.gear_ratio * WHEEL_R;
    obs.dx_L    = -motor_3508[0]->base.measure.speed_rad / motor_3508[0]->base.info.gear_ratio * WHEEL_R;
    obs.x_R     = motor_3508[1]->base.measure.total_angle / motor_3508[1]->base.info.gear_ratio * WHEEL_R;
    obs.dx_R    = motor_3508[1]->base.measure.speed_rad / motor_3508[1]->base.info.gear_ratio * WHEEL_R;


    // C板安装: gyro[0]=左, gyro[1]=后, gyro[2]=上
    // INS euler: euler_rad[0]=后, euler_rad[1]=左, euler_rad[2]=上
    // pitch=绕左转, roll=绕前转=-绕后转
    obs.pitch   = -ins->euler_rad[1];  /* 机体俯仰角 (绕左轴, 与 INS 约定相反) */
    obs.dpitch  = -bmi->gyro[0];       /* 机体俯仰角速度 */
    obs.roll    = -ins->euler_rad[0];
    obs.droll   = -bmi->gyro[1];
    obs.yaw     = ins->euler_rad[2];
    obs.initialized = 1;
}

void observer_update(DM_Motor_t *motor_8009[], DJI_Motor_t *motor_3508[])
{
    obs.phi_1_L = motor_8009[3]->base.measure.total_angle+phi_1_offset*DEGREE_2_RAD;
    obs.dphi_1_L = motor_8009[3]->base.measure.speed_rad;
    obs.phi_4_L = motor_8009[0]->base.measure.total_angle+phi_4_offset*DEGREE_2_RAD;
    obs.dphi_4_L = motor_8009[0]->base.measure.speed_rad;
    obs.phi_1_R = - motor_8009[2]->base.measure.total_angle+phi_1_offset*DEGREE_2_RAD;
    obs.dphi_1_R = - motor_8009[2]->base.measure.speed_rad;
    obs.phi_4_R = - motor_8009[1]->base.measure.total_angle+phi_4_offset*DEGREE_2_RAD;
    obs.dphi_4_R = - motor_8009[1]->base.measure.speed_rad;
    /* 左轮反馈取负 (两轮镜像安装, 前进时左轮 3508 转速为负) 存疑待修改 */
    /* 3508 反馈为转子量, 轮子位移/速度需 ÷gear_ratio */
    obs.x_L     = -motor_3508[0]->base.measure.total_angle / motor_3508[0]->base.info.gear_ratio * WHEEL_R;
    obs.dx_L    = -motor_3508[0]->base.measure.speed_rad / motor_3508[0]->base.info.gear_ratio * WHEEL_R;
    obs.x_R     = motor_3508[1]->base.measure.total_angle / motor_3508[1]->base.info.gear_ratio * WHEEL_R;
    obs.dx_R    = motor_3508[1]->base.measure.speed_rad / motor_3508[1]->base.info.gear_ratio * WHEEL_R;

    KF.MeasuredVector[0] = (obs.dx_L + obs.dx_R) * 0.5f;  // 轮心线速度
    KF.ControlVector[0]  = ins->MotionAccel_b[KF_ACCEL_AXIS];  // 机身前后加速度
    Kalman_Update(&KF);
    obs.x  = KF.FilteredValue[0];
    obs.dx = KF.FilteredValue[1];

    obs.pitch   = ins->euler_rad[1];  /* 机体俯仰角 (绕左轴, 与 INS 约定相反) */
    obs.dpitch  = bmi->gyro[0];       /* 机体俯仰角速度 */
    obs.roll    = ins->euler_rad[0];
    obs.droll   = bmi->gyro[1];
    obs.yaw     = ins->euler_rad[2];
    obs.dyaw    = bmi->gyro[2];
}

const observer *observer_get(void)
{
    if (obs.initialized)
        return &obs;
    return NULL;
}



/* 状态 x = [位置, 速度], 控制 u = 机体前后加速度, 量测 z = 轮心线速度 */

// 状态协方差矩阵 P [x, x_dot]
static float KF_P[KF_STATE_DIM * KF_STATE_DIM] = {
    1.0f,  0.0f,
    0.0f,  1.0f
};

// 状态转移矩阵 F (x(k) = F*x(k-1))
static float KF_F[KF_STATE_DIM * KF_STATE_DIM] = {
    1.0f,  DT,    // x(k)   = x(k-1)   + x_dot(k-1)*dt
    0.0f,  1.0f   // x_dot(k) = x_dot(k-1)
};

// 量测矩阵 H (z(k) = H*x(k))，只观测速度
static float KF_H[KF_MEASURE_DIM * KF_STATE_DIM] = {
    0.0f,  1.0f   // v_measure = x_dot
};

// 过程噪声协方差矩阵 Q（在 Kalman_Init 中按白噪声加速度模型离散化）
static float KF_Q[KF_STATE_DIM * KF_STATE_DIM] = {
    0.0f, 0.0f,
    0.0f, 0.0f
};

// 量测噪声协方差矩阵 R
static float KF_R[KF_MEASURE_DIM * KF_MEASURE_DIM] = {
    KF_V_MEAS_VAR
};




/**
 * @brief  卡尔曼滤波初始化
 * @param  kf: 卡尔曼滤波结构体指针
 * @param  state_dim: 状态维度 (本实现固定为 2)
 * @param  ctrl_dim: 控制维度 (本实现固定为 1)
 * @param  measure_dim: 量测维度 (本实现固定为 1)
 * @retval 无
 * @note   P 与 Q 在此重置, 重复初始化不会残留上一轮的协方差
 */
void Kalman_Init(Kalman_t* kf, uint8_t state_dim, uint8_t ctrl_dim, uint8_t measure_dim)
{
    // 初始化维度
    kf->StateDim = state_dim;
    kf->CtrlDim = ctrl_dim;
    kf->MeasureDim = measure_dim;

    // 绑定矩阵指针
    kf->P_data = KF_P;
    kf->F_data = KF_F;
    kf->H_data = KF_H;
    kf->Q_data = KF_Q;
    kf->R_data = KF_R;

    // 协方差重置为单位阵
    kf->P_data[0] = 1.0f; kf->P_data[1] = 0.0f;
    kf->P_data[2] = 0.0f; kf->P_data[3] = 1.0f;

    // Q 由白噪声加速度模型离散化: q*[dt^4/4, dt^3/2; dt^3/2, dt^2]
    const float q = KF_ACC_NOISE * KF_ACC_NOISE;
    kf->Q_data[0] = q * DT * DT * DT * DT / 4.0f;
    kf->Q_data[1] = q * DT * DT * DT / 2.0f;
    kf->Q_data[2] = kf->Q_data[1];
    kf->Q_data[3] = q * DT * DT;

    // 初始化滤波后状态值为0
    for(uint8_t i=0; i<state_dim; i++) {
        kf->FilteredValue[i] = 0.0f;
    }

    // 初始化量测向量为0
    for(uint8_t i=0; i<measure_dim; i++) {
        kf->MeasuredVector[i] = 0.0f;
    }

    // 初始化控制向量为0
    for(uint8_t i=0; i<ctrl_dim; i++) {
        kf->ControlVector[i] = 0.0f;
    }
}

/**
 * @brief  卡尔曼滤波更新（预测 + 新息门控校正）
 * @param  kf: 卡尔曼滤波结构体指针
 * @retval 无
 * @note   固定 2 状态 [x, x_dot] / 1 控制(加速度) / 1 量测(轮速)
 */
void Kalman_Update(Kalman_t* kf)
{
    const float u = kf->ControlVector[0];

    // 预测状态: x(k) = F*x(k-1) + B*u, B = [dt^2/2, dt]^T
    float x0 = kf->FilteredValue[0] + kf->FilteredValue[1]*DT + 0.5f*DT*DT*u;
    float x1 = kf->FilteredValue[1] + DT*u;

    // 预测协方差: P(k) = F*P(k-1)*F^T + Q, F = [1 dt; 0 1]
    const float p00 = kf->P_data[0], p01 = kf->P_data[1];
    const float p10 = kf->P_data[2], p11 = kf->P_data[3];
    float P00 = p00 + DT*(p10 + p01 + DT*p11) + kf->Q_data[0];
    float P01 = p01 + DT*p11 + kf->Q_data[1];
    float P10 = p10 + DT*p11 + kf->Q_data[2];
    float P11 = p11 + kf->Q_data[3];

    // 校正: z = v_wheel, H = [0 1]
    const float S  = P11 + kf->R_data[0];
    const float nu = kf->MeasuredVector[0] - x1;

    // 新息门控: 超出 KF_GATE_SIGMA*sigma 视为轮子打滑或传感器异常, 本拍只预测不校正
    // 连续拒绝时 P11 会增长并把 S 撑大, 门限随之放宽, 打滑结束后自动重新接受
    if (nu*nu <= KF_GATE_SIGMA*KF_GATE_SIGMA*S) {
        const float K0 = P01/S, K1 = P11/S;
        const float r  = kf->R_data[0];
        // Joseph 形式: P = (I-KH)*P*(I-KH)^T + K*R*K^T, 保持对称与半正定
        const float ap00 = P00 - K0*P10;
        const float ap01 = P01 - K0*P11;
        const float ap10 = (1.0f - K1)*P10;
        const float ap11 = (1.0f - K1)*P11;
        P00 = ap00 - K0*ap01 + r*K0*K0;
        P01 = ap01*(1.0f - K1) + r*K0*K1;
        P10 = ap10 - K0*ap11 + r*K0*K1;
        P11 = ap11*(1.0f - K1) + r*K1*K1;
        x0 += K0*nu;
        x1 += K1*nu;
    }

    kf->P_data[0] = P00;
    kf->P_data[1] = P01;
    kf->P_data[2] = P10;
    kf->P_data[3] = P11;
    kf->FilteredValue[0] = x0;
    kf->FilteredValue[1] = x1;
}

