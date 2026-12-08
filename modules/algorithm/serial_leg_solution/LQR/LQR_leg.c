/*
 * @Author: 550wsleep 1329258004@qq.com
 * @Date: 2026-07-26 12:10:31
 * @LastEditors: 550wsleep 1329258004@qq.com
 * @LastEditTime: 2026-07-26 19:24:01
 * @FilePath: \mas_embedded_threadx\modules\algorithm\serial_leg_solution\LQR\LQR_leg.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include "LQR_leg.h"
#include "solution_def.h"
#include "observer.h"
#include "kinematics.h"
#include "car_state.h"
#include "GetOffGround.h"
static LQR LQR_ctrl;

// float K_p0[4] = {49.4497, 32.9892, -88.6024, 1.2490};    // K[0]
// float K_p1[4] = {46.7838, -40.9180, -2.2866, 0.1495};    // K[1]
// float K_p2[4] = {-124.1995, 172.1004, -80.9787, 3.7286}; // K[2]
// float K_p3[4] = {-54.7260, 87.8378, -49.9663, 2.1165};   // K[3]
// float K_p4[4] = {51.4053, 12.8363, -41.1310, 17.1957};   // K[4]
// float K_p5[4] = {-6.1781, 6.7417, -3.1872, 0.8723};      // K[5]
// float K_p6[4] = {865.2406, -816.2623, 254.3094, -6.3306};// K[6]
// float K_p7[4] = {24.4881, -43.6621, 25.6240, -0.8286};   // K[7]
// float K_p8[4] = {1258.4626, -1009.4580, 237.0215, -2.8866};// K[8]
// float K_p9[4] = {757.4736, -618.4545, 151.2204, -1.8544};// K[9]
// float K_p10[4] = {521.5005, -581.3964, 235.1001, 16.1606};// K[10]
// float K_p11[4] = {-8.5828, 1.9856, 2.1412, 1.0268};      // K[11]

//m=9 150 1 500 80 200 10          2.7 0.25
extern float theta_correct;
// 250 40 500 40 700 1  2.7 0.25
static const float K_p0[4] = {56.6462572f, 78.3941961f, -130.322669f, 5.1632516f};  // K[0]
static const float K_p1[4] = {32.4144297f, -14.9138876f, -17.7492684f, 1.0876843f};  // K[1]
static const float K_p2[4] = {-19.4408459f, 82.4656172f, -62.5915659f, 3.19423153f};  // K[2]
static const float K_p3[4] = {-17.1753751f, 62.1240807f, -48.6270155f, 2.21711234f};  // K[3]
static const float K_p4[4] = {30.1642315f, 12.0228443f, -35.1635921f, 15.38109f};  // K[4]
static const float K_p5[4] = {-0.221084543f, 1.77346889f, -1.94989491f, 0.851122728f};  // K[5]
static const float K_p6[4] = {1382.71908f, -1428.61533f, 469.060815f, -22.4029775f};  // K[6]
static const float K_p7[4] = {206.496773f, -226.702035f, 81.696023f, -3.85317158f};  // K[7]
static const float K_p8[4] = {785.697105f, -758.811648f, 226.36087f, -9.78899255f};  // K[8]
static const float K_p9[4] = {622.29825f, -597.580041f, 177.901115f, -7.42180305f};  // K[9]
static const float K_p10[4] = {311.306321f, -390.889827f, 180.061428f, 14.7903975f};  // K[10]
static const float K_p11[4] = {1.54184535f, -6.30283346f, 4.86831732f, 1.011039f};  // K[11]

// static const float K_p0[4] = {-142.563943f, 224.253249f, -142.964517f, 5.32774878f};  // K[0]
// static const float K_p1[4] = {-4.85678708f, 15.0787608f, -20.4071663f, 1.12292086f};  // K[1]
// static const float K_p2[4] = {-98.0709692f, 131.953503f, -63.8020476f, 3.03156351f};  // K[2]
// static const float K_p3[4] = {-79.8798669f, 103.044458f, -50.180853f, 2.1416496f};  // K[3]
// static const float K_p4[4] = {23.6837188f, 11.7247397f, -28.0222773f, 11.2122531f};  // K[4]
// static const float K_p5[4] = {1.16933578f, 0.907014606f, -1.8153352f, 0.796404115f};  // K[5]
// static const float K_p6[4] = {1553.15692f, -1448.29455f, 419.700242f, -16.9790358f};  // K[6]
// static const float K_p7[4] = {248.105131f, -239.139048f, 73.8294688f, -2.98393933f};  // K[7]
// static const float K_p8[4] = {786.345343f, -702.06175f, 188.901766f, -6.52537678f};  // K[8]
// static const float K_p9[4] = {623.966499f, -553.818259f, 148.087459f, -4.71583969f};  // K[9]
// static const float K_p10[4] = {266.701009f, -323.878973f, 142.337184f, 9.6552673f};  // K[10]
// static const float K_p11[4] = {5.52853844f, -10.5390267f, 6.24900422f, 0.807301474f};  // K[11]

void LQR_K_calc(float *K, float L_0)
{
    float L0_2 = L_0 * L_0;
    float L0_3 = L0_2 * L_0;
    
    K[0] = K_p0[0]*L0_3 + K_p0[1]*L0_2 + K_p0[2]*L_0 + K_p0[3];
    K[1] = K_p1[0]*L0_3 + K_p1[1]*L0_2 + K_p1[2]*L_0 + K_p1[3];
    K[2] = K_p2[0]*L0_3 + K_p2[1]*L0_2 + K_p2[2]*L_0 + K_p2[3];
    K[3] = K_p3[0]*L0_3 + K_p3[1]*L0_2 + K_p3[2]*L_0 + K_p3[3];
    K[4] = K_p4[0]*L0_3 + K_p4[1]*L0_2 + K_p4[2]*L_0 + K_p4[3];
    K[5] = K_p5[0]*L0_3 + K_p5[1]*L0_2 + K_p5[2]*L_0 + K_p5[3];
    K[6] = K_p6[0]*L0_3 + K_p6[1]*L0_2 + K_p6[2]*L_0 + K_p6[3];
    K[7] = K_p7[0]*L0_3 + K_p7[1]*L0_2 + K_p7[2]*L_0 + K_p7[3];
    K[8] = K_p8[0]*L0_3 + K_p8[1]*L0_2 + K_p8[2]*L_0 + K_p8[3];
    K[9] = K_p9[0]*L0_3 + K_p9[1]*L0_2 + K_p9[2]*L_0 + K_p9[3];
    K[10] =	K_p10[0]*L0_3 +	K_p10[1]*L0_2 +	K_p10[2]*L_0 +  K_p10[3];
   	K[11] =	K_p11[0]*L0_3 +	K_p11[1]*L0_2 +	K_p11[2]*L_0 +	K_p11[3];
}

void LQR_calc(float target_x, float target_dx,ObsState *obs_state)
{
    const fk *fk_left = kinematics_get_left();
    const fk *fk_right = kinematics_get_right();
    const observer *obs = observer_get();
    const SupportForce *SF_LEFT = GetOffGround_left();
    const SupportForce *SF_RIGHT= GetOffGround_right();
    // 计算自适应K矩阵
    float K_l[12], K_r[12];
    LQR_K_calc(K_l, fk_left->L_0);
    LQR_K_calc(K_r, fk_right->L_0);
    
    // 获取状态量并取反（配合 VMC 中 Tp 的加号组装）
    float theta_l = -fk_left->theta;
    float dtheta_l = -fk_left->dtheta;
    float theta_r = -fk_right->theta;
    float dtheta_r = -fk_right->dtheta;
    float x = -obs->x;
    float dx = -obs->dx;

    if ((obs_state->GetUpState&0x40))
    {
        // ========== 正常平衡: 全量 6 状态反馈 ==========
        float Pitch  = -obs->pitch;
        float dPitch = -obs->dpitch;

        // 左腿控制（TL再取反正回来，Tp保持反的）
        LQR_ctrl.TL  = -(K_l[0]*(theta_l+theta_correct) + K_l[1]*dtheta_l + K_l[2]*(x-target_x) + K_l[3]*(dx-target_dx) + K_l[4]*(Pitch) + K_l[5]*dPitch);
        LQR_ctrl.Tpl = K_l[6]*(theta_l+theta_correct) + K_l[7]*dtheta_l + K_l[8]*(x-target_x) + K_l[9]*(dx-target_dx)+ K_l[10]*(Pitch)  + K_l[11]*dPitch;
 
        // 右腿控制（TL再取反正回来，Tp保持反的）
        LQR_ctrl.TR  = -(K_r[0]*(theta_r+theta_correct) + K_r[1]*dtheta_r + K_r[2]*(x-target_x) + K_r[3]*(dx-target_dx) + K_r[4]*(Pitch) + K_r[5]*dPitch);
        LQR_ctrl.Tpr = K_r[6]*(theta_r+theta_correct) + K_r[7]*dtheta_r + K_r[8]*(x-target_x) + K_r[9]*(dx-target_dx) + K_r[10]*(Pitch) + K_r[11]*dPitch ;

        // if(SF_LEFT->FN<30){
        //     LQR_ctrl.TL  = -( K_l[2]*(x-target_x) + K_l[3]*(dx-target_dx));
        //      LQR_ctrl.Tpl = K_l[6]*(theta_l+theta_correct+ K_l[7]*dtheta_l) ;
        // }
        // if(SF_RIGHT->FN<30){
        //     LQR_ctrl.TR  = -( K_r[2]*(x-target_x) + K_r[3]*(dx-target_dx));
        //     LQR_ctrl.Tpr = K_r[6]*(theta_r+theta_correct) + K_r[7]*dtheta_r ;
        // }
    } 
    else
    {
        LQR_ctrl.TL=0;
        LQR_ctrl.Tpl=0;
        LQR_ctrl.Tpr=0;
        LQR_ctrl.TR=0;
    }
}

const LQR *LQR_get(void)
{
    return &LQR_ctrl;
}

