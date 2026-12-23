#include "include.h"
#include <intrinsics.h>

/*==============================================================================
 * 文件：main.c
 * 作用：主函数 + 液晶显示
 * 设计原则：
 *   1. 控制全在中断里做，主循环只负责“看”和“显示”，永远不碰 IIC 总线
 *   2. 显示用“每 50 ms 只刷一行”的轮询方式，避免整屏重画导致闪烁
 *   3. 不依赖 printf 的浮点格式化（IAR 精简库经常没开浮点支持），
 *      角度自己算整数 + 小数点拼接
 *============================================================================*/

/* 状态机名字表，索引就是 UprightState 的值，LCD 第一行显示用 */
static const char *states[] = {"INIT ", "OFF  ", "READY", "RUN  ", "FAULT"};

/*------------------------------------------------------------------------------
 * 在指定行打印一个保留 1 位小数的数值
 *   row   ：LCD 行号（0~7）
 *   value ：要显示的数值，比如 127.3
 * 原理：先把值放大 10 倍取整（四舍五入），再手动拼成 "-127.3" 的形式。
 *       这样完全不依赖浮点 printf，代码小、也避免没开浮点库时打印出乱码
 *---------------------------------------------------------------------------*/
static void decimal_one(uint8 row, float value)
{
    char number[16];           /* 拼好的字符串，例如 "-127.3" */
    char field[8] = "       "; /* 定长 7 字符的显示区，右侧补空格盖住旧内容 */
    int scaled;                /* 放大 10 倍后的整数，如 -1273 */
    int magnitude;             /* scaled 的绝对值，用来取各位数字 */
    uint8 n;                   /* 字符串实际长度 */

    /* 防呆：NaN 或数值过大都显示 ERR，避免显示溢出成乱码 */
    if (value != value || value > 9999.0f || value < -9999.0f) {
        LCD_P6x8Str(80, row, (u8 *)"ERR    "); /* 直接在数值区写 ERR */
        return;                                /* 结束 */
    }

    /* 放大 10 倍并四舍五入：正数加 0.5，负数减 0.5，再截断取整 */
    scaled    = (int)(value * 10.0f + (value < 0 ? -0.5f : 0.5f));
    magnitude = scaled < 0 ? -scaled : scaled; /* 取绝对值，符号单独处理 */

    /* 拼字符串：符号（正数不写）+ 整数部分 + 小数点 + 一位小数 */
    sprintf(number, "%s%d.%d", scaled < 0 ? "-" : "", magnitude / 10, magnitude % 10);

    n = (uint8)strlen(number); /* 求长度 */
    if (n > 7U)                /* 超过 7 个字符就截断，防止写穿 field */
        n = 7U; /* 最多拷 7 个字符 */
    memcpy(field, number, n); /* 拷到定长缓冲区，剩下的位置还是空格 */

    LCD_P6x8Str(80, row, (u8 *)field); /* x=80 是数值区起点，和标签对齐 */
}

/*------------------------------------------------------------------------------
 * 刷新屏幕的一行
 *   row：本次要刷新的行号
 * 每次只刷一行，8 行轮一圈 400 ms，人眼看不出延迟，但 CPU 占用极低
 *---------------------------------------------------------------------------*/
static void screen(uint8 row)
{
    UprightStatus s;                /* 状态快照的本地副本 */
    int32 left, right;              /* 左右轮 PWM 本地副本 */
    int track_error, track_turn;
    u16 track_q, track_w;
    u8 track_mode;
    char text[24];                  /* 拼字符串用的缓冲区 */
    uint32 saved = __get_PRIMASK(); /* 先存下当前中断允许状态 */

    /* 关中断把状态整体拷出来：upright 在中断里逐字段更新，
     * 如果边拷边被改，会显示“上半帧旧值、下半帧新值”的错乱组合 */
    DisableInterrupts;
    s     = upright;          /* 结构体整体拷贝 */
    left  = MOTOR_Duty_Left;  /* 左轮实际占空比 */
    right = MOTOR_Duty_Right; /* 右轮实际占空比 */
    track_error = (int)Radius;
    track_turn = ccd_turn;
    track_mode = lane_valid;
    track_q = ccd_contrast;
    track_w = ccd_width;
    __set_PRIMASK(saved);     /* 恢复原来的中断状态 */

    /* 角度是核心观测量，每次调用都刷（50 ms 一次），保证随时能读 */
    LCD_P6x8Str(0, 1, (u8 *)"Angle:"); /* 标签写在左边，只写一次也不会闪 */
    decimal_one(1, s.angle);           /* 数值写在 x=80 */

    switch (row) /* 按行号决定这一轮刷哪一行 */
    {
        case 0: /* 第 1 行：状态 + 故障码 */
            /* 状态名左对齐 5 位 + 故障码，后面补空格盖住上次更长的内容 */
            sprintf(text, "%-5s E:%u MAX:25%%   ", states[s.state], s.fault);
            LCD_P6x8Str(0, 0, (u8 *)text); /* 从 x=0 开始写，覆盖整行 */
            break;                         /* 本行刷完，退出 switch */

        case 2: /* 第 3 行：直立环目标角度 */
            if (s.state != U_RUN) {
                /* 没在闭环跑（C8 松开 / 故障 / 校准中）时，目标角根本没有意义：
                 * 这一行不会更新，留一个数字反而让人以为“卡死了”。直接显示 --- */
                LCD_P6x8Str(80, 2, (u8 *)"  ---  ");
            } else {
                decimal_one(2, s.target); /* 和角度同一套格式化方法 */
            }
            break; /* 本行刷完，退出 switch */

        case 3:                               /* 第 4 行：左轮实际 PWM */
            sprintf(text, "%6d ", (int)left); /* 右对齐 6 位，读数更整齐 */
            LCD_P6x8Str(80, 3, (u8 *)text);   /* 只写数值区 */
            break;                            /* 本行刷完，退出 switch */

        case 4: /* 第 5 行：右轮实际 PWM */
            sprintf(text, "%6d ", (int)right); /* 右对齐 6 位 */
            LCD_P6x8Str(80, 4, (u8 *)text);   /* 只写数值区 */
            break;                            /* 本行刷完，退出 switch */

        case 5: /* 第 6 行：单轮平均编码器速度（脉冲 / 10 ms） */
            sprintf(text, "%6d ", (int)s.speed); /* 右对齐 6 位 */
            LCD_P6x8Str(80, 5, (u8 *)text);   /* 只写数值区 */
            break;                            /* 本行刷完，退出 switch */

        case 6: /* 第 7 行：三个开关/标志的实时状态 */
            /* C8 运行；C9 CCD 开关；CCD:0 丢线、1 双边、2 单边 */
            sprintf(text, "C8:%u C9:%u CCD:%u     ", !GPIO_Get(PTC8), !GPIO_Get(PTC9), track_mode);
            LCD_P6x8Str(0, 6, (u8 *)text); /* 整行覆盖写 */
            break;                         /* 本行刷完，退出 switch */

        default: /* 第 8 行：校准进度或 CCD 误差/输出/对比度/宽度 */
            if (s.state == U_CAL) {
                /* 校准进度的总数跟随配置，不再写死 100 */
                sprintf(text, "Init:%3u/%u       ", s.cal_count, (unsigned)CFG_CAL_SAMPLES);
            } else {
                /* 正常运行时：显示 go1 里的 Velocity_out（速度环给的角度修正量，单位 度）。
                 * 调速度环就看这个值：它不再恒为 0，说明速度环在参与计算 */
                if (CFG_CCD_ENABLE && (s.speed_on || s.state != U_RUN)) {
                    sprintf(text, "E%+3d T%+3d Q%3u W%3u", track_error, track_turn, track_q, track_w);
                } else {
                    sprintf(text, "Vout:%4d             ", Velocity_out);
                }
            }
            LCD_P6x8Str(0, 7, (u8 *)text); /* 写最后一行 */
            break;                         /* 本行刷完，退出 switch */
    }
}

/*------------------------------------------------------------------------------
 * 主函数
 *---------------------------------------------------------------------------*/
void main(void)
{
    uint32 last = 0; /* 上次刷屏时的控制节拍，用来做 50 ms 非阻塞延时 */
    uint8 row   = 0; /* 当前要刷新的行号 */

    DisableInterrupts; /* 初始化期间关中断，防止半初始化状态被中断用到 */

    /* MK60DN512Zxxx10 额定主频 100 MHz（原工程写 180 MHz 属于超频），
     * 这里按芯片额定值配置，跑得稳比跑得快重要 */
    PLL_Init(PLL100);

    /* C8、C9 是拨码输入：GPIO 输入方向，并打开内部上拉（PE=1、PS=1）。
     * 上拉很关键，否则按键松开时引脚悬空，读数会乱跳 */
    GPIO_Init(PORTC, 8, GPI, 1);                       /* PTC8 → 使能键 C8 */
    PORTC_PCR8 |= PORT_PCR_PE_MASK | PORT_PCR_PS_MASK; /* 打开上拉 */
    GPIO_Init(PORTC, 9, GPI, 1);                       /* PTC9 → CCD 纠偏开关 C9 */
    PORTC_PCR9 |= PORT_PCR_PE_MASK | PORT_PCR_PS_MASK; /* 打开上拉 */

    System_Init(); /* 电机、编码器、LCD、传感器、PIT 全部初始化 */

    EnableInterrupts; /* 初始化完毕，开中断，PIT1 开始每 10 ms 调度控制 */

    screen(0); /* 先刷一次第一行，屏幕上立刻有内容，不是空白 */

    while (1) /* 主循环：只负责显示，绝不参与控制 */
    {
        CCD_Service(); /* 可被 10 ms 平衡中断和 PWM 中断抢占 */

        /* 用节拍差做非阻塞延时：满足 50 ms 才刷一次，
         * 不用 delay() 空转，CPU 可以随时响应中断 */
        if ((uint32)(control_ms - last) >= 50UL) {
            last = control_ms; /* 记下本次刷屏时刻 */

            screen(row); /* 刷当前这一行（内部会顺带刷角度行） */

            if (++row == 1U) /* 行 1 是角度行，已经在 screen() 里刷过了 */
                row = 2;     /* 跳过它，直接刷第 2 行 */

            if (row > 7U) /* 刷完最后一行 */
            {
                row = 0;             /* 回到第一行，开始下一轮 */
                LED_Ctrl(LED0, RVS); /* 指示灯翻转一次，说明程序还活着 */
            }
        }
    }
}
