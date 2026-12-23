#include "include.h"

/*==============================================================================
 * 文件：pid.c
 * 作用：平衡车串级 PID —— 按 go1 工程 Hardware/PID.c 原样移植
 *
 * go1 原文（Three loops）：
 *   int Vertical(float Med,float Angle,float gyro_Y)   直立环 PD
 *   int Velocity(int Target,int encoder_left,int encoder_right)  速度环 PI
 *   int Turn(float gyro_Z)                               转向环 P
 *   int Xunji(void)                                    循迹（本车没有循迹传感器，不移植）
 *
 * 串级关系（go1 的 main.c 里那段）：
 *   Vertical_out = Vertical(Velocity_out + Med_Angle, Roll, gyrox);
 *   Velocity_out = Velocity(Target_Speed, Encoder_Left, Encoder_Right);
 *   Turn_out     = Turn(gyroz);
 *   PWN_out      = Vertical_out - Vertical_Kp * Velocity_out;
 *   MOTO_L       = PWN_out - Turn_out;
 *   MOTO_R       = PWN_out + Turn_out;
 *   limit(&MOTO_L, &MOTO_R, 2500, -2500);
 * ============================================================================
 * 和 go1 唯一的不同：三项增益的数值不写死在 .c 里，改成从 upright_config.h 取，
 * 变量名、公式、语句顺序、限幅值全部保持 go1 原样。
 * ============================================================================
 * 增益说明（go1 里的原始数值，仅供对照，不能直接用在本车上）：
 *   go1: Vertical_Kp=330, Vertical_Kd=-1.56, Velocity_Kp=-2.8, Velocity_Ki=-0.014, Turn_Kp=-1.6
 *   原因：go1 的 PWM 满量程是 7200，本车 CFG_PWM_LIMIT 只有 250（25% 占空比），
 *         量纲差 28 倍左右，所以本工程用 180 / 1.0 / 0.045 / 0.015 这一组。
 * =============================================================================*/

/*------------------------------------------------------------------------------
 * 全局变量（go1 里就定义在 PID.c 顶部）
 *---------------------------------------------------------------------------*/

int Encoder_Left;  /* 左轮速度，单位：脉冲/控制周期，由 balance.c 每个周期写入 */
int Encoder_Right; /* 右轮速度，单位：脉冲/控制周期 */

/* 机械中值。go1 写死 10.7；本工程由 balance.c 从 CFG_BALANCE_ANGLE 换算成真实俯仰角后
 * 通过 PID_Init() 写进来，所以初值给 0 就行 */
float Med_Angle = 0.0f;

int Vertical_out; /* 直立环输出 */
int Velocity_out; /* 速度环输出（角度修正量，单位：度） */
int Turn_out;     /* 转向环输出 */

/* 三个环的增益，名字和 go1 一样，数值来自参数表 */
float Vertical_Kp = CFG_VERTICAL_KP; /* 直立环比例系数 */
float Vertical_Kd = CFG_VERTICAL_KD; /* 直立环微分系数 */
float Velocity_Kp = CFG_VELOCITY_KP; /* 速度环比例系数 */
float Velocity_Ki = CFG_VELOCITY_KI; /* 速度环积分系数 */
float Turn_Kp     = CFG_TURN_KP;     /* 转向环比例系数 */

/* 速度环的两个历史状态。
 * go1 是写在 Velocity() 函数体里的 static 变量；这里提到文件作用域，
 * 唯一目的是让 PID_Reset() 能统一清零（停机时要用），算法本身一个字没改 */
static int Encoder_S;           /* 速度偏差的积分累计（go1 的 Encoder_S） */
static int EnC_Err_Lowout_last; /* 上一次的低通输出（go1 的 EnC_Err_Lowout_last） */

/*------------------------------------------------------------------------------
 * 初始化：把机械中值交给 PID，并清掉历史状态
 *---------------------------------------------------------------------------*/
void PID_Init(float med_angle)
{
    Med_Angle = med_angle; /* 机械中值：车身能自己站住的角度 */
    PID_Reset();           /* 顺手清一次历史状态，保证上电从干净状态开始 */
}

/*------------------------------------------------------------------------------
 * 清掉速度环的积分和低通记忆
 * 不清的后果：停机前攒下的积分会在下次启动时立刻作用到目标角度上，车会被“顶”一下
 *---------------------------------------------------------------------------*/
void PID_Reset(void)
{
    Encoder_S           = 0; /* 积分清零 */
    EnC_Err_Lowout_last = 0; /* 低通记忆清零 */
}

/*------------------------------------------------------------------------------
 * 直立环 PD：Kp*Ek + Kd*Ek_D
 * 入口：期望角度 Med、真实角度 Angle、真实角速度 gyro_Y
 * 出口：PWM 输出
 *
 * 只有比例和微分：
 *   比例项负责“硬”，把车身往平衡点拉；
 *   微分项负责“稳”，用角速度做阻尼，抑制摇摆；
 *   不加积分，否则会拖慢最内环的响应速度。
 *---------------------------------------------------------------------------*/
int Vertical(float Med, float Angle, float gyro_Y)
{
    int PWM_out; /* 本环输出 */

    /* 期望角度减真实角度得到误差，乘 Kp；角速度直接乘 Kd 当阻尼。
     * 注意 gyro_Y 是角速度不是角度，所以 Kd 的量纲是 千分比/(度/秒) */
    PWM_out = Vertical_Kp * (Med - Angle) + Vertical_Kd * gyro_Y;

    return PWM_out; /* 返回 PWM 量，交给总装去限幅分配 */
}

/*------------------------------------------------------------------------------
 * 速度环 PI：Kp*Ek + Ki*Ek_S（积分）
 * 入口：目标速度 Target、左右编码器值
 * 出口：角度修正量（单位：度），串到直立环的目标角度上
 *
 * go1 原注释写得很清楚，四步走：
 *   1. 算速度偏差
 *   2. 对偏差做一阶低通，滤掉高频干扰，防止速度突变
 *   3. 对偏差积分，积分出来就是“位移”
 *   4. 积分限幅，防止积分饱和
 *   5. 算 PI 输出
 *---------------------------------------------------------------------------*/
int Velocity(int Target, int encoder_left, int encoder_right)
{
    int PWM_out;                  /* 本环输出（角度修正量） */
    int Encoder_Err;              /* 本次速度偏差 */
    int EnC_Err_Lowout;           /* 低通后的速度偏差 */
    float a = CFG_VELOCITY_LPF_A; /* 低通系数，go1 写死 0.7，本工程默认值也是 0.7 */

    /* 1. 计算速度偏差：左右轮速度之和减目标速度。
     * go1 原注释：舍去误差——能让速度为“0”的角度，就是机械中值 */
    Encoder_Err = ((encoder_left + encoder_right) - Target);

    /* 2. 对速度偏差做一阶低通：low_out = (1-a)*本次偏差 + a*上次低通输出。
     * 作用是让波形更平滑，滤掉高频干扰，防止速度突变把车身带得一冲一冲 */
    EnC_Err_Lowout = (1 - a) * Encoder_Err + a * EnC_Err_Lowout_last;

    /* 记住本次结果，下一周期当“上次输出”用 */
    EnC_Err_Lowout_last = EnC_Err_Lowout;

    /* 3. 对低通后的偏差积分，积分出来就是位移 */
    Encoder_S += EnC_Err_Lowout;

    /* 4. 积分限幅：夹在 ±10000（go1 原样）。
     * 不限的话长时间单向偏差会把积分顶到很大，等车想回来时积分还在推，
     * 就会出现“冲到另一边再冲回来”的大幅摆动 */
    Encoder_S = Encoder_S > 10000 ? 10000 : (Encoder_S < (-10000) ? (-10000) : Encoder_S);

    /* 5. 速度环控制输出：比例管“现在差多少”，积分管“历史差了多少” */
    PWM_out = Velocity_Kp * EnC_Err_Lowout + Velocity_Ki * Encoder_S;

    return PWM_out; /* 返回角度修正量（度） */
}

/*------------------------------------------------------------------------------
 * 转向环 P：系数 × Z 轴角速度
 * 入口：偏航角速度 gyro_Z
 * 出口：差速量
 *
 * 车头一旦开始转，就用左右轮差速把它“拧”回来。
 * 只有比例项：转向要的就是“立刻反应”，加积分/微分反而会拖泥带水。
 *---------------------------------------------------------------------------*/
int Turn(float gyro_Z)
{
    int PWM_out; /* 本环输出 */

    /* go1 原注释：-0.5 可以多试试几个（指 Turn_Kp 的取值） */
    PWM_out = Turn_Kp * gyro_Z;

    return PWM_out; /* 返回差速量，交给总装做 MOTO_L/MOTO_R 的加减 */
}
