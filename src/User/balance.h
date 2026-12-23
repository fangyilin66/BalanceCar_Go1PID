#ifndef __BALANCE_H__
#define __BALANCE_H__

#include "include.h"
#include "upright_config.h"

/*==============================================================================
 * 文件：balance.h
 * 作用：平衡车的状态定义与对外接口
 * 分工：
 *   balance.c —— 管“数据”：读 MPU6050、读编码器、姿态融合、零偏校准、故障保护
 *   pid.c     —— 管“算法”：直立环、速度环、转向环怎么算
 *   这样硬件和算法拆开，调 PID 的时候不用碰传感器代码
 *============================================================================*/

/* 运行状态机：
 * U_CAL   ：刚上电，正在测陀螺仪零偏（约 0.5 s，要扶稳）
 * U_OFF   ：校准完了，但 C8 没打开，电机不输出（待机）
 * U_READY ：预留状态（C8 已开但还没进入闭环时的过渡态）
 * U_RUN   ：闭环运行，正在自动直立
 * U_FAULT ：故障停机，必须断电或重新校准才能恢复 */
typedef enum {
    U_CAL = 0, /* 0：零偏校准中 */
    U_OFF,     /* 1：待机（C8 关闭） */
    U_READY,   /* 2：过渡 */
    U_RUN,     /* 3：闭环运行 */
    U_FAULT    /* 4：故障 */
} UprightState;

/* 故障码：LCD 第一行显示的 E:x 就是这里的值，方便现场判断问题 */
typedef enum {
    E_NONE = 0,  /* 0：正常 */
    E_IMU_INIT,  /* 1：MPU6050 初始化/配置失败（接线、供电、芯片坏） */
    E_IIC,       /* 2：IIC 读数据没应答（线松、干扰） */
    E_ACCEL,     /* 3：加速度数据异常（模长离谱，或投影太小算不出角度） */
    E_FALL,      /* 4：倾斜超过 CFG_FALL_DEG，判定倒了 */
    E_TIMING,    /* 5：控制周期超时（中断里执行太久，100 Hz 跑不满） */
    E_ENCODER,   /* 6：编码器增量异常（超 CFG_ENCODER_MAX_DELTA） */
    E_CAL_MOVING /* 7：开机校准期间车身在晃，零偏测不准 */
} UprightFault;

/* 给 LCD 和调试器看的状态快照。
 * 中断每 10 ms 更新一次，主循环 50 ms 读一次，用 volatile 防止被优化掉 */
typedef struct
{
    uint32 tick_ms;   /* 控制节拍（毫秒），由 PIT 累加，用来算显示刷新和超时 */
    float angle;      /* 当前俯仰角，**屏幕刻度**（= 180*sin(真实角度)），给 LCD 用 */
    float rate;       /* 滤波后的俯仰角速度，单位：度/秒 */
    float target;     /* 直立环目标角度，同样是屏幕刻度 */
    float speed;      /* 编码器速度，单位：脉冲/控制周期（10 ms） */
    int32 left;       /* 左轮实际下发的 PWM 千分比 */
    int32 right;      /* 右轮实际下发的 PWM 千分比 */
    uint16 cal_count; /* 零偏采样进度，0~CFG_CAL_SAMPLES */
    uint8 state;      /* UprightState 之一 */
    uint8 fault;      /* UprightFault 之一 */
    uint8 speed_on;   /* CCD 纠偏是否已使能（C9 开启并消抖后为 1） */
} UprightStatus;

/* 全局状态快照，中断写、主循环读 */
extern volatile UprightStatus upright;

/* 控制节拍计数（毫秒），PIT 中断里加 CFG_PERIOD_MS */
extern volatile uint32 control_ms;

void Balance_Init(void);        /* 初始化：IIC、MPU6050 配置、编码器基准、清 PID */
void Balance_Control(void);     /* 控制入口：由 PIT1 中断每 10 ms 调用一次 */
void Balance_TimingFault(void); /* 控制周期超时时由 PIT 调用，进入故障停机 */

#endif
