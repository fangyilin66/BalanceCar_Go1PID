#include "include.h"
#include <intrinsics.h>

/*==============================================================================
 * 文件：control.c
 * 作用：电机 PWM 驱动层。把“-250 ~ +250 的千分比命令”变成 FTM0 四个通道的占空比
 *
 * 硬件关系（龙丘 K60 平衡车底板）：
 *   FTM0_CH0 (PTC1) → 左电机 IN1
 *   FTM0_CH1 (PTC2) → 左电机 IN2
 *   FTM0_CH2 (PTC3) → 右电机 IN1
 *   FTM0_CH3 (PTC4) → 右电机 IN2
 *   IN1 出 PWM、IN2 拉低 → 正转；IN1 拉低、IN2 出 PWM → 反转
 *
 * 三个关键设计（都是为了防止电机被“半桥直通”烧掉）：
 *   1. 命令由控制中断写入，但比较寄存器只在 PWM 溢出时更新 → 四路一定是同一周期生效
 *   2. 换向时先两路全低一个完整周期，再反向 → 避免上下管瞬间同时导通
 *   3. 控制中断超过 30 ms 没更新命令 → 自动把占空比降到 0（失联保护）
 *============================================================================*/

/* 实际下发到引脚的左右轮占空比（已含方向极性），主循环读它显示 */
volatile int32 MOTOR_Duty_Left  = 0;
volatile int32 MOTOR_Duty_Right = 0; /* 右轮实际占空比，主循环读来显示 */

/* 控制中断“想要”的左右轮命令（已含方向极性）。
 * 用 request 和 Duty 分开，是为了让写入和生效解耦，做到周期边界更新 */
static volatile int32 request_left, request_right;

/* 心跳计数：控制中断每下发一次命令就 +1，PWM 中断靠它判断控制是否还活着 */
static volatile uint16 heartbeat;

/* PWM 中断上次看到的心跳值 */
static uint16 seen_heartbeat;

/* 心跳连续没变化的次数（单位：PWM 周期），超过阈值就判失联 */
static uint16 stale_ticks;

/* 上一次的输出方向（-1 / 0 / +1），换向空档用 */
static int8 last_left_sign, last_right_sign;

/* 一个 PWM 周期的计数值（MOD + 1），初始化时算好，中断里直接用 */
static uint16 pwm_period;

/* 整数限幅：把 duty 夹在 [min, max] 之间。
 * 放在驱动层是因为“PWM 千分比不能超过硬件上限”属于驱动层的职责，
 * 算法层（pid.c）给多疯的值，这里都要兜住 */
static int32 range_protect(int32 duty, int32 min, int32 max)
{
    if (duty > max) /* 超过上限 */
        return max; /* 顶到上限 */
    if (duty < min) /* 低于下限 */
        return min; /* 顶到下限 */
    return duty;    /* 范围内原样返回 */
}

/*------------------------------------------------------------------------------
 * 初始化：把 FTM0 配成 4 路 10 kHz 边沿对齐 PWM
 *---------------------------------------------------------------------------*/
void MOTOR_Init(void)
{
    uint8 ch; /* 通道循环变量，0~3 */

    SIM_SCGC6 |= SIM_SCGC6_FTM0_MASK; /* 打开 FTM0 模块时钟，不开时钟写寄存器无效 */
    FTM0_MODE |= FTM_MODE_WPDIS_MASK; /* 关闭写保护，否则下面的配置写不进去 */
    FTM0_SC = 0;                      /* 先停掉计数器，配置期间不能在跑 */

    /* 清 FTMEN 位 = 用 TPM 兼容模式（边沿对齐 PWM），比增强模式简单可靠 */
    FTM0_MODE &= ~FTM_MODE_FTMEN_MASK;
    FTM0_COMBINE = 0; /* 不用通道组合，4 个通道各自独立输出 */
    FTM0_POL     = 0; /* 极性不反转：计数值小于 CnV 时输出高电平 */
    FTM0_CNTIN   = 0; /* 计数器从 0 开始计 */

    /* 一个周期的计数值 = 总线时钟(Hz) / PWM 频率。
     * bus_clk 单位是 MHz，先乘 1e6 换成 Hz 再除，避免整数除法丢精度 */
    pwm_period = (uint16)(((uint32)bus_clk * 1000000UL) / CFG_PWM_HZ);
    FTM0_MOD   = pwm_period - 1U; /* MOD 是“计到这个值就归零”，所以减 1 */
    FTM0_CNT   = 0;               /* 计数值清零，从确定状态开始 */

    /* 四个引脚复用成 FTM0 通道输出（MUX=4 是 FTM 的 ALT4 功能） */
    PORTC_PCR1 = PORT_PCR_MUX(4); /* PTC1 → FTM0_CH0 → 左电机 IN1 */
    PORTC_PCR2 = PORT_PCR_MUX(4); /* PTC2 → FTM0_CH1 → 左电机 IN2 */
    PORTC_PCR3 = PORT_PCR_MUX(4); /* PTC3 → FTM0_CH2 → 右电机 IN1 */
    PORTC_PCR4 = PORT_PCR_MUX(4); /* PTC4 → FTM0_CH3 → 右电机 IN2 */

    for (ch = 0; ch < 4; ch++) /* 逐个通道配置 */
    {
        /* MSB=1、ELSB=1 → 边沿对齐 PWM，高电平有效（计数值 < CnV 时输出高） */
        FTM_CnSC_REG(FTM0_BASE_PTR, ch) = FTM_CnSC_MSB_MASK | FTM_CnSC_ELSB_MASK;
        FTM_CnV_REG(FTM0_BASE_PTR, ch)  = 0; /* 比较值先给 0 = 占空比 0 = 电机不转 */
    }

    set_irq_priority(62, 0); /* FTM0 中断号 62，优先级 0（最高）：PWM 时序不能被拖 */
    enable_irq(62);          /* 打开 FTM0 中断 */

    /* 启动计数器：CLKS=1 选总线时钟，PS=0 不分频，TOIE=1 允许溢出中断 */
    FTM0_SC = FTM_SC_CLKS(1) | FTM_SC_PS(0) | FTM_SC_TOIE_MASK;
}

/*------------------------------------------------------------------------------
 * 下发命令（只由控制中断调用，10 ms 一次）
 *---------------------------------------------------------------------------*/
void MOTOR_Control(int32 left, int32 right)
{
    /* 读中断允许状态并关中断，保证下面两个变量的更新是原子的。
     * 否则 PWM 中断可能正好在“左轮写了、右轮没写”之间插进来，
     * 采到一对不成套的命令，车会瞬间扭一下 */
    uint32 saved = __get_PRIMASK();
    DisableInterrupts; /* 关中断，保证下面两条命令成对写入 */

    /* 先限幅再加方向极性：限幅保证不会超过 25% 占空比（硬件安全上限） */
    request_left  = range_protect(left, -CFG_PWM_LIMIT, CFG_PWM_LIMIT) * CFG_LEFT_POLARITY;   /* 左轮：限幅 + 方向 */
    request_right = range_protect(right, -CFG_PWM_LIMIT, CFG_PWM_LIMIT) * CFG_RIGHT_POLARITY; /* 右轮：限幅 + 方向 */

    heartbeat++; /* 心跳 +1，告诉 PWM 中断“控制还活着” */

    __set_PRIMASK(saved); /* 恢复原来的中断状态（不要无条件开中断） */
}

/* 停机：两轮命令清零。所有故障分支最终都落到这里 */
void MOTOR_Stop(void)
{
    MOTOR_Control(0, 0); /* 复用同一条下发通道，保证和正常运行走一样的路径 */
}

/*------------------------------------------------------------------------------
 * 换向空档：命令方向反了，先输出 0 一个完整周期，再反向
 *   cmd       ：本次想输出的值
 *   old_sign  ：上一次的方向，会被本函数更新
 * 返回：本周期真正应该输出的值
 *---------------------------------------------------------------------------*/
static int32 commutate(int32 cmd, int8 *old_sign)
{
    int8 sign = (cmd > 0) ? 1 : ((cmd < 0) ? -1 : 0); /* 本次命令的方向 */

    if (sign && *old_sign && sign != *old_sign) /* 有方向、上次也有方向、而且方向反了 */
    {
        *old_sign = 0; /* 记成“零输出”状态 */
        return 0;      /* 本周期两路全低，让 H 桥彻底关断一下 */
    }

    *old_sign = sign; /* 记住本次方向 */
    return cmd;       /* 正常输出 */
}

/*------------------------------------------------------------------------------
 * FTM0 溢出中断：每个 PWM 周期进一次，在这里更新四路比较值
 * 为什么必须在这里更新：只有计数器回到 0 的瞬间改比较值，
 * 四路才会在同一个周期的同一起点生效，否则会出现“半周期换相”，
 * 表现为电机啸叫、电流尖峰，严重时炸管
 *---------------------------------------------------------------------------*/
void Motor_PWM_Interrupt(void)
{
    int32 left, right; /* 本周期要输出的左右轮值（含极性） */
    uint16 lc, rc, h;  /* 左右轮的比较值、心跳临时变量 */

    /* 必须先读 SC 再清 TOF，这是 K60 外设的手册要求（先读后写） */
    FTM0_SC &= ~FTM_SC_TOF_MASK;

    /* 如果进中断时计数器已经走过半周期，说明这次中断来晚了。
     * 此时再改比较值会跨过加载边界，宁可这一周期沿用上一组值 */
    if (FTM0_CNT > pwm_period / 2U)
        return; /* 本周期不更新，等下一个溢出点再写 */

    /* 心跳检测：控制中断还活着就刷新计数，不活就累加 */
    h = heartbeat;
    if (h != seen_heartbeat) /* 心跳变了，说明控制还在跑 */
    {
        seen_heartbeat = h;         /* 记住新心跳 */
        stale_ticks    = 0;         /* 失联计数清零 */
    } else if (stale_ticks < 1000U) /* 心跳没变 */
    {
        stale_ticks++; /* 失联计数累加 */
    }

    left  = request_left;  /* 取一份完整命令 */
    right = request_right; /* 取一份完整命令 */

    /* 超过 30 ms 没有新命令（10 kHz × 30 ms = 300 个周期），
     * 说明控制中断卡死或跑飞了，立刻把输出降到 0，防止电机按旧命令一直转 */
    if (stale_ticks >= (CFG_PWM_HZ * 30UL / 1000UL)) {
        left  = 0; /* 左轮停 */
        right = 0; /* 右轮停 */
    }

    left  = commutate(left, &last_left_sign);   /* 左轮换向空档处理 */
    right = commutate(right, &last_right_sign); /* 右轮换向空档处理 */

    /* 命令值（千分比）→ 比较值（计数值）：|cmd| * period / 1000 */
    lc = (uint16)((uint32)(left < 0 ? -left : left) * pwm_period / 1000UL);
    rc = (uint16)((uint32)(right < 0 ? -right : right) * pwm_period / 1000UL); /* 右轮同上 */

    /* 正转：IN1 出 PWM、IN2 给 0；反转：IN1 给 0、IN2 出 PWM。
     * 任何时刻同一路 H 桥只有一个输入在动，这是防直通的核心 */
    FTM0_C0V = left < 0 ? lc : 0;  /* 左 IN1：反转时出 PWM */
    FTM0_C1V = left > 0 ? lc : 0;  /* 左 IN2：正转时出 PWM */
    FTM0_C2V = right < 0 ? rc : 0; /* 右 IN1：反转时出 PWM */
    FTM0_C3V = right > 0 ? rc : 0; /* 右 IN2：正转时出 PWM */

    /* 对外显示用“逻辑值”：再乘一次极性，把硬件方向换算回用户看到的命令方向 */
    MOTOR_Duty_Left  = left * CFG_LEFT_POLARITY;
    MOTOR_Duty_Right = right * CFG_RIGHT_POLARITY; /* 右轮换算回逻辑方向 */
}

/*------------------------------------------------------------------------------
 * 双轮联立限幅 —— 对应 go1 的 limit(&MOTO_L, &MOTO_R, 2500, -2500)
 * 参数都是指针，直接改调用者的变量，用法和 go1 完全一样
 *   a、b ：要限幅的两个值（左轮、右轮）
 *   max  ：上限
 *   min  ：下限（是个负数）
 * 为什么两轮要一起限：分开限会让“一个到了上限、另一个还在涨”，
 * 差速被破坏，车会突然偏一下
 *---------------------------------------------------------------------------*/
void limit(int *a, int *b, int max, int min)
{
    if (*a > max) /* 左轮超上限 */
        *a = max; /* 压到上限 */
    if (*a < min) /* 左轮超下限 */
        *a = min; /* 压到下限 */
    if (*b > max) /* 右轮超上限 */
        *b = max; /* 压到上限 */
    if (*b < min) /* 右轮超下限 */
        *b = min; /* 压到下限 */
}
