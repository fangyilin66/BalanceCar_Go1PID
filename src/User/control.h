#ifndef __CONTROL_H__
#define __CONTROL_H__

#include "include.h"
#include "upright_config.h"

/*==============================================================================
 * 文件：control.h
 * 作用：电机 PWM 驱动层接口（FTM0 四通道 → 两路 H 桥）
 * 分工：本层只管“把 -250..250 的命令变成占空比”，不做任何算法
 *============================================================================*/

/* 实际写进通道比较寄存器的左右轮占空比（已含方向极性）。
 * 由 PWM 中断更新，主循环只读来显示，所以是 volatile */
extern volatile int32 MOTOR_Duty_Left;

extern volatile int32 MOTOR_Duty_Right;

void MOTOR_Init(void); /* 初始化 FTM0 为 10 kHz 边沿对齐 PWM，4 个通道全开 */

void MOTOR_Control(int32 left, int32 right); /* 下发左右轮命令，单位：PWM 千分比（-250..250） */

void MOTOR_Stop(void); /* 两轮命令清零（内部就是 MOTOR_Control(0, 0)） */

void Motor_PWM_Interrupt(void); /* FTM0 溢出中断服务：在这里更新四路比较值 */

/* 双轮一起限幅（go1 里的 limit(&MOTO_L,&MOTO_R,max,min)）：
 * 两个值各自夹到 [min, max] 之间，超了就直接压到边界 */
void limit(int *a, int *b, int max, int min);

#endif
