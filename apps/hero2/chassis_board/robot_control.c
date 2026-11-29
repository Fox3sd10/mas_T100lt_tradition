/*
 * @Author: error: error: git config user.name & please set dead value or install git && error: git config user.email & please set dead value or install git & please set dead value or install git
 * @Date: 2026-07-24 18:16:58
 * @LastEditors: 550wsleep 1329258004@qq.com
 * @LastEditTime: 2026-08-28 21:00:51
 * @FilePath: \mas_embedded_threadx\apps\hero2\chassis_board\robot_control.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
/*
 * @Author: error: error: git config user.name & please set dead value or install git && error: git config user.email & please set dead value or install git & please set dead value or install git
 * @Date: 2026-07-23 13:12:06
 * @LastEditors: error: error: git config user.name & please set dead value or install git && error: git config user.email & please set dead value or install git & please set dead value or install git
 * @LastEditTime: 2026-07-24 10:25:26
 * @FilePath: \mas_embedded_threadx\apps\infantrytest\single_board\robot_control.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include "robot_control.h"
#include "tx_api.h"
#include "bsp_def.h"
#include "chassis_func.h"
#include "hero2_def.h"
#include "robot_func.h"
#include "user_lib.h"
#include "module_offline.h"
#include "motor_base.h"
#include "module_boardcomm.h"
#include"bsp_dwt.h"
static TX_THREAD                  robot_control_thread;
APPS_STACK_SECTION static uint8_t robot_control_thread_stack[1024];
static Chassis_Ctrl_Cmd_t chassis_cmd;
GimbalToChassis_cmd_t rx_cmd;

#define T100lt_forward_speed 2.0f /* m/s */
#define T100lt_turn_speed    0.15f /* rad/s */

int start_enable=0;
uint64_t gettick;
uint64_t gettickout;
static void robot_control_task(ULONG thread_input)
{
    while (1)
    { 
        gettick= BSP_DWT_GetTimeline_us();
       // RemoteControlSet(&chassis_cmd);
    if (Module_BoardComm_Receive(&rx_cmd, sizeof(rx_cmd)))
    {
        chassis_cmd.body_target_dx = (float)rx_cmd.vx*T100lt_forward_speed / 100.0f;
        float turn = ((float)rx_cmd.offset_angle - 2629.0f) / 1000.0f;
        if (turn >  PI) turn -= 2.0f * PI;
        if (turn < -PI) turn += 2.0f * PI;
        chassis_cmd.turn_cmd = turn;

        // /* SW1~SW4: 三档开关打包在 chassis_mode 的 [1:0]/[3:2]/[5:4]/[7:6] */
        // chassis_cmd.SW1 = (uint8_t)(rx_cmd.chassis_mode & 0x03u);
        // chassis_cmd.SW2 = (uint8_t)((rx_cmd.chassis_mode >> 2) & 0x03u);
        // chassis_cmd.SW3 = (uint8_t)((rx_cmd.chassis_mode >> 4) & 0x03u);
        // chassis_cmd.SW4 = (uint8_t)((rx_cmd.chassis_mode >> 6) & 0x03u);

        /* 旋钮1(CH9) 11bit: [6] 低 8 位 | [7] bit2:0 高 3 位 */
        chassis_cmd.VRA = (uint16_t)((uint16_t)(uint8_t)rx_cmd.reserved[0]
                                     | ((uint16_t)((uint8_t)rx_cmd.reserved[1] & 0x07u) << 8));

        /* pitch: [1] 低字节 + [2] 高字节, 有符号 rad×1000
         * 必须先转 uint8_t 再拼, 否则 int8_t 会符号扩展成 0xFFxx 污染高字节 */
        chassis_cmd.gimbal_pitch = (float)(int16_t)(((uint16_t)(uint8_t)rx_cmd.wz << 8) |
                                                    ((uint16_t)(uint8_t)rx_cmd.vy)) * 0.001f;
        /* [7] bit6 = gimbal_ok */
        chassis_cmd.gimbal_ok    = (uint8_t)(((uint8_t)rx_cmd.reserved[1] >> 6) & 0x01u);



    }
    if(start_enable>1000){chassis_func(&chassis_cmd,&rx_cmd);}
        Motor_ControlAll(); 
        Motor_ApplyAll(); 
        start_enable++;
        if(start_enable>=1200){    start_enable=1200;}
        gettickout=BSP_DWT_GetTimeline_us()-gettick;
        tx_thread_sleep(2);
    }
}


int robot_control_init(void)
{
    UINT status;

    chassis_init(&chassis_cmd);

    status = tx_thread_create(&robot_control_thread, "robot_control_thread", robot_control_task, 0, robot_control_thread_stack, 1024, 30, 30,
                              TX_NO_TIME_SLICE, TX_AUTO_START);
    if (status != TX_SUCCESS)
    {
        return -1;
    }

    return 0;
}
