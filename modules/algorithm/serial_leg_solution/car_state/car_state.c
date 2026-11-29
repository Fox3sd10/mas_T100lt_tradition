#include "car_state.h"
#include "kinematics.h"
#include <math.h>
#include "observer.h"
#include"solution_def.h"

#define DECIDE_1_0 0.11

void ObsStateInit(ObsState *obs_state)
{
    //规定每个模块的最高位0为未完成/失能，1为完成/使能
    //AllSwitchState:默认全开 第1位为起立使能位，第2位为跳跃使能位，第3位为上楼使能位，剩余5位预留
    //GetUpState: 第8位为倒地自启标志位0为不用，1为用 ，第7位为起立完成标志位
        // 剩余6位，123分别为左腿的状态123，456分别为右腿的状态123
        //同时规定，12只能存在一个1，34只  nb 能存在一个1
        //第8位为倒地自启标志位为1时
            //先两个腿转到同一个角度，在同时转动使车体翻过来
    obs_state->GetUpState = 0;
    obs_state->JumpState = 0;
    obs_state->UpStairState = 0;
    obs_state->AllSwitchState = 0XFF;
}
void ErrorDetect(ObsState *obs_state,Chassis_Ctrl_Cmd_t *cmd){
        //规定状态1时，角度在20°~80°之间，状态2时，角度在-20°~-60°之间，状态3时，角度为剩余的在空中的角度
    const fk *l = kinematics_get_left();
    const fk *r = kinematics_get_right();
    
    if((obs_state->GetUpState&0x40)){//运行时，疯车失能
        if(l->theta >1.00||l->theta<-1.00||r->theta>1.00||r->theta<-1.00){
            obs_state->GetUpState = 0; 
            obs_state->JumpState = 0;
            obs_state->UpStairState = 0;
            obs_state->AllSwitchState = 0X00;
        }
    }
}
void GetUpUpdate(ObsState *obs_state)
{
    //规定状态1时，角度在20°~80°之间，状态2时，角度在-20°~-60°之间，状态3时，角度为剩余的在空中的角度
    const fk *l = kinematics_get_left();
    const fk *r = kinematics_get_right();
    const observer *obs = observer_get();
    if((obs_state->GetUpState&0x40)){//运行时，疯车失能
        if(l->theta >1.00||l->theta<-1.00||r->theta>1.00||r->theta<-1.00){
            obs_state->AllSwitchState=0x00;
        }
    } 
    if((obs_state->AllSwitchState & 0x01)&&(!(obs_state->GetUpState&0x40))) //起立使能位为1
    {
        if(obs->pitch>-1.0&&obs->pitch<1.0) //俯仰角在-60°~60°之间
        {
            obs_state->GetUpState&=0xC0;//清除从倒地自启带来的前6位的值

            if(l->theta<1.39&&l->theta>DECIDE_1_0){
                obs_state->GetUpState&=0x78;   //清左腿的状态顺带清倒地自救标志位
                obs_state->GetUpState |= 0x01; //左腿状态1
            }
            else if(l->theta<-0.30&&l->theta>-1.0){
                obs_state->GetUpState&=0x78;//清左腿的状态
                obs_state->GetUpState |= 0x02; //左腿状态2
            }
            else if(l->theta<DECIDE_1_0&&l->theta>-0.3){
                obs_state->GetUpState&=0x78;//清左腿的状态
            }
            else{ 
                obs_state->GetUpState&=0x78;//清左腿的状态
                obs_state->GetUpState |= 0x04; //左腿状态3
            }

            if(r->theta<1.39&&r->theta>DECIDE_1_0){
                obs_state->GetUpState&=0x47;   //清右腿的状态
                obs_state->GetUpState |= 0x08; //右腿状态1
            }
            else if(r->theta<-0.30&&r->theta>-1.0){
                obs_state->GetUpState&=0x47;//清右腿的状态
                obs_state->GetUpState |= 0x10; //右腿状态2
            }
            else if(r->theta<DECIDE_1_0&&r->theta>-0.3){
                obs_state->GetUpState&=0x47;//清右腿的状态
            }
            else{
                obs_state->GetUpState&=0x47;//清右腿的状态
                obs_state->GetUpState |= 0x20; //右腿状态3
            }

             if(l->theta<DECIDE_1_0&&l->theta>-0.3&&r->theta<DECIDE_1_0&&r->theta>-0.3){
                obs_state->GetUpState&=0x00; //清所有的标志位
                obs_state->GetUpState|=0x40; //起立完成标志位为1
             }
 
        }else{
            obs_state->GetUpState|=0x80; //倒地自救标志位为1
            if(l->theta-r->theta>0.2){
                obs_state->GetUpState|=0x07;
            }
            if(r->theta-l->theta>0.2){
                obs_state->GetUpState|=0x38;
            }
        }

        
    }
}

// void JumpUpdate(ObsState *obs_state,uint8_t jump_enable)
// {
//     if(jump_enable==0){
//         return ;
//     }else{
//         obs_state->JumpState|=0x80; //起跳标志位为1
//     }

//     //obs_state.JumpState的第1位为状态1：收腿  第二位为状态2：起跳  第三位为状态3：空中收腿 第8位为起跳标志位，第7为位为跳跃完成标志位
//     const fk *l = kinematics_get_left();
//     const fk *r = kinematics_get_right();
//     const observer *obs = observer_get();
//     if((obs_state->AllSwitchState & 0x02)&&(obs_state->JumpState&0x80)){
//         obs_state->JumpState|=0x01; //收腿标志位为1

//     }
// }