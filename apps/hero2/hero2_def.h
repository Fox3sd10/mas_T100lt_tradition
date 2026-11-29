#ifndef _HERO2_DEF_H_
#define _HERO2_DEF_H_

#include <stdint.h>
#include "module_boardcomm.h"
#include "solution_def.h"


/* 板间通讯结构体 */
#pragma pack(push, 1)

typedef struct
{
    int8_t  vx;           /* CH2 前后速度 ±100 (CH2 偏移值 ±783 换算) */
    int8_t  vy;           /* bit0 = gimbal_ok 云台可用位; bit1~7 预留 */
    int8_t  wz;           /* 旋钮1(CH9) 低 8bit */
    int16_t offset_angle; /* 云台 yaw 编码器角 rad×1000 (达妙 single_round_angle, 未折 ±π) */
    uint8_t chassis_mode; /* CH5~CH8 三档打包: [1:0]=CH5 [3:2]=CH6 [5:4]=CH7 [7:6]=CH8, 0上/1中/2下 */
    int8_t  reserved[2];  /* [0] 低4=旋钮1[11:8], 高4=旋钮2[3:0]; [1]=旋钮2[11:4] */
} GimbalToChassis_cmd_t;
_Static_assert(sizeof(GimbalToChassis_cmd_t) == 8, "GimbalToChassis_cmd_t must be 8 bytes");

typedef struct
{
    uint8_t  robot_color;      /* 机器人颜色 (0=红,1=蓝) */
    uint8_t  game_progress;    /* 比赛阶段 */
    uint16_t current_hp;       /* 当前血量 */
    uint16_t bullet_allow;     /* 可发射17mm弹丸剩余量 */
    uint16_t shooter_heat_pct; /* 枪管热量% = heat/limit*100 */
} ChassisToGimbal_referee_t;
_Static_assert(sizeof(ChassisToGimbal_referee_t) == 8, "ChassisToGimbal_referee_t must be 8 bytes");

#pragma pack(pop)

#endif
