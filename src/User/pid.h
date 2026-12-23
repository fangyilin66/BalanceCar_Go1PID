#ifndef __PID_H__
#define __PID_H__

#include "include.h"
#include "upright_config.h"

/*==============================================================================
 * 文件：pid.h
 * 作用：串级 PID 对外接口
 * 来源：按 go1 工程 Hardware/PID.c 的写法移植
 *       直立环 Vertical()、速度环 Velocity()、转向环 Turn() 三个函数
 *       直立与速度算法保持原样；Turn 输入改为 float，保留慢速偏航的小数
 *============================================================================*/

/* 三个环的输出量（go1 里就是这三个全局变量，名字不改，方便对着原代码看） */
extern int Vertical_out; /* 直立环输出，单位：PWM 千分比 */
extern int Velocity_out; /* 速度环输出，单位：度（串到直立环目标角度上） */
extern int Turn_out;     /* 转向环输出，单位：PWM 千分比 */

/* 编码器速度（go1 里也在 PID.c 顶部定义，每个控制周期更新一次） */
extern int Encoder_Left;  /* 左轮速度，单位：脉冲/控制周期 */
extern int Encoder_Right; /* 右轮速度，单位：脉冲/控制周期 */

/* 机械中值：车身能自己站住的那个角度，不一定为 0 */
extern float Med_Angle;

/* 三个环的增益（go1 里直接写死在 PID.c 开头，这里数值改从 upright_config.h 取，
 * 变量名和 go1 保持一致） */
extern float Vertical_Kp; /* 直立环比例 */
extern float Vertical_Kd; /* 直立环微分 */
extern float Velocity_Kp; /* 速度环比例 */
extern float Velocity_Ki; /* 速度环积分 */
extern float Turn_Kp;     /* 转向环比例 */

/* 初始化：把机械中值写进 Med_Angle，并把三个环的历史状态清零 */
void PID_Init(float med_angle);

/* 清掉速度环的积分和低通记忆（停机、重新使能时调用，避免旧积分顶一下车） */
void PID_Reset(void);

/* 直立环（PD）：入口 期望角度、真实角度、真实角速度，出口 PWM 输出 */
int Vertical(float Med, float Angle, float gyro_Y);

/* 速度环（PI）：入口 目标速度、左右编码器，出口 角度修正量（度） */
int Velocity(int Target, int encoder_left, int encoder_right);

/* 转向环（P）：入口 Z 轴角速度，出口 差速量 */
int Turn(float gyro_Z);

#endif
