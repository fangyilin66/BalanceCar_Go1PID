#include "include.h"

/*==============================================================================
 * 文件：PIT.c
 * 作用：周期中断定时器（PIT）初始化与中断服务
 * 只用到一个通道：PIT1 每 10 ms 触发一次平衡控制，是整个系统的“心跳”
 * 其他通道（PIT0/2/3）保留空实现，因为中断向量表里已经占位了
 *============================================================================*/

/* 控制节拍，单位 ms。上电从 0 开始累加，主循环靠它做非阻塞延时 */
volatile uint32 control_ms = 0;

/*------------------------------------------------------------------------------
 * 初始化指定 PIT 通道
 *   n  ：通道号，PIT0 ~ PIT3
 *   ms ：定时周期，单位毫秒
 *---------------------------------------------------------------------------*/
void PIT_Init(PITn n, u32 ms)
{
    SIM_SCGC6 |= SIM_SCGC6_PIT_MASK; /* 打开 PIT 模块时钟 */

    /* MCR：FRZ=1 表示调试器暂停 CPU 时定时器也停，
     * 否则单步调试时中断会一直堆积，一恢复运行就连续触发把车吓一跳 */
    PIT_MCR = PIT_MCR_FRZ_MASK;

    PIT_TCTRL(n) = 0; /* 先关掉通道，配置期间不能在跑 */

    /* 装载值 = 周期(ms) × 总线频率(MHz) × 1000 - 1。
     * bus_clk 单位是 MHz，乘 1000 换成 kHz，正好和 ms 相乘得到计数值。
     * 减 1 是因为计数器从 0 计到 LDVAL 共 LDVAL+1 个数 */
    PIT_LDVAL(n) = ms * (uint32)bus_clk * 1000UL - 1UL;

    PIT_TFLG(n) = PIT_TFLG_TIF_MASK; /* 先清一次可能存在的旧标志，避免一开就立刻进中断 */

    set_irq_priority(68 + n, 2); /* PIT 通道 n 的中断号是 68+n；优先级 2，低于 PWM 的 0 */
    enable_irq(68 + n);          /* 打开该通道中断 */

    /* TEN=1 启动计数，TIE=1 允许溢出中断 */
    PIT_TCTRL(n) = PIT_TCTRL_TEN_MASK | PIT_TCTRL_TIE_MASK;
}

/* PIT0 中断：本工程没用到，进来只清标志，防止意外挂死 */
void PIT0_Interrupt(void)
{
    PIT_TFLG(PIT0) = PIT_TFLG_TIF_MASK; /* 写 1 清标志 */
}

/*------------------------------------------------------------------------------
 * PIT1 中断：平衡控制主循环，每 CFG_PERIOD_MS（10 ms）进来一次
 *---------------------------------------------------------------------------*/
void PIT1_Interrupt(void)
{
    PIT_TFLG(PIT1) = PIT_TFLG_TIF_MASK; /* 先清标志，再干活 */

    control_ms += CFG_PERIOD_MS; /* 节拍累加，主循环用它算 50 ms 刷新 */

    Balance_Control(); /* 一趟完整的读取 → 解算 → PID → 输出 */

    /* 如果刚干完活又发现溢出标志被置起来了，说明这一帧花了超过 10 ms，
     * 100 Hz 的控制周期已经保证不了。这时必须报故障停机：
     * 周期一旦乱，微分项和积分项都会算错，车会直接失控 */
    if (PIT_TFLG(PIT1) & PIT_TFLG_TIF_MASK) {
        Balance_TimingFault();              /* 报 E:5 并停机 */
        PIT_TFLG(PIT1) = PIT_TFLG_TIF_MASK; /* 把多出来的那次溢出清掉，避免反复进中断 */
    }
}

/* PIT2 中断：未使用，只清标志 */
void PIT2_Interrupt(void)
{
    PIT_TFLG(PIT2) = PIT_TFLG_TIF_MASK; /* 写 1 清标志 */
}

/* PIT3 中断：未使用，只清标志 */
void PIT3_Interrupt(void)
{
    PIT_TFLG(PIT3) = PIT_TFLG_TIF_MASK; /* 写 1 清标志 */
}
