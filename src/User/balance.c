#include "include.h"

/*==============================================================================
 * 文件：balance.c
 * 作用：平衡车的“数据层”——传感器读取、姿态融合、状态机、故障保护
 *       以及按 go1 原文顺序调用的三个 PID 环
 * 说明：PID 算法本身在 pid.c，本文件只负责喂数据、按 go1 的顺序调用、把结果下发
 * 调用节奏：
 *   PIT1 每 10 ms → Balance_Control()
 *   每个周期都做：读 MPU6050 → 算姿态 → 读编码器 → 三个环 → 差速混合 → 输出
 *   （go1 是把这三环放在 10 ms 的 TIM3 中断里一次性跑完，本工程周期同样是 10 ms，
 *     MPU6050 也配成 100 Hz 输出，一个控制周期正好一帧新数据）
 *============================================================================*/

/*------------------------------------------------------------------------------
 * 全局状态快照（声明在 balance.h，中断写、主循环读）
 *---------------------------------------------------------------------------*/
volatile UprightStatus upright;

/*------------------------------------------------------------------------------
 * 总装用的中间变量（go1 里定义在 main.c，本工程放在这里）
 *---------------------------------------------------------------------------*/
int PWN_out; /* 两轮共模输出（就是直立环输出，速度环通过目标角度进来） */
int MOTO_L;  /* 左轮最终 PWM */
int MOTO_R;  /* 右轮最终 PWM */

/*------------------------------------------------------------------------------
 * 本文件私有的状态变量（外部不可见）
 *---------------------------------------------------------------------------*/
static float s_med_angle;        /* 机械平衡点的真实俯仰角，单位：度（由 CFG_BALANCE_ANGLE 换算） */
static float s_pitch;            /* 融合后的俯仰角，单位：度，范围 (-90, 90) */
static float s_rate;             /* 滤波后的俯仰角速度，单位：度/秒 */
static float s_yaw_rate;         /* 滤波后的偏航角速度，单位：度/秒 */
static float s_raw_pitch_rate;   /* 未减零偏的俯仰角速度，单位：度/秒，校准用 */
static float s_raw_yaw_rate;     /* 未减零偏的偏航角速度，单位：度/秒，校准用 */
static float s_bias_pitch;       /* 俯仰轴陀螺仪零偏，单位：度/秒 */
static float s_bias_yaw;         /* 偏航轴陀螺仪零偏，单位：度/秒 */
static float s_cal_sum_pitch;    /* 校准期间俯仰角速度累加（求均值用） */
static float s_cal_sum_pitch2;   /* 校准期间俯仰角速度平方累加（求方差用） */
static float s_cal_sum_yaw;      /* 校准期间偏航角速度累加（求均值用） */
static uint16 s_cal_count;       /* 校准已采样点数 */
static uint16 s_enc_last_l;      /* 左编码器上一次的计数值（用来取增量） */
static uint16 s_enc_last_r;      /* 右编码器上一次的计数值 */
static uint8 s_imu_ok;           /* 1 = MPU6050 已配置好，可以读数据 */

/* 斜坡处理后的目标速度（脉冲/周期）。每周期朝本拍 requested_speed 靠近
 * CFG_VELOCITY_RAMP 个单位，把“目标阶跃”变成“目标斜坡”，起步不会被满油门踹 */
static int s_target_ramp;
static uint8 s_attitude_started; /* 1 = 姿态已经用加速度角起过头 */
static uint8 s_calibrated;       /* 1 = 陀螺仪零偏已测完 */
static uint8 s_c9_count;         /* C9 消抖计数，连续 4 帧读到按下才算真按下 */
static uint8 s_off_count;        /* C8 关闭后的持续计数，用于退回待机态 */

/*------------------------------------------------------------------------------
 * 前置声明：这几个函数定义在文件后半部分，但 Balance_Init 要用到前两个
 *---------------------------------------------------------------------------*/
static void cal_reset(void);
static void calibrate(float gyro_pitch, float gyro_yaw);
static uint8 imu_update(float *acc_angle, uint8 *acc_trust);

/*------------------------------------------------------------------------------
 * 小工具函数
 *---------------------------------------------------------------------------*/

/* 限幅：把 x 夹在 [lo, hi] 之间 */
static float clampf(float x, float lo, float hi)
{
    if (x < lo)    /* 低于下限 */
        return lo; /* 顶到下限 */
    if (x > hi)    /* 高于上限 */
        return hi; /* 顶到上限 */
    return x;      /* 在范围内就原样返回 */
}

/* 把角度折算到 (-180, 180]。
 * 互补滤波里 s_pitch 一直累加角速度，正常有加速度修正拉着不会跑远，
 * 但传感器异常时可能累加到几百上千度，这里兜底，避免数值失去物理意义 */
static float wrap(float a)
{
    while (a > 180.0f)  /* 超过 +180 度 */
        a -= 360.0f;    /* 减一整圈 */
    while (a < -180.0f) /* 低于 -180 度 */
        a += 360.0f;    /* 加一整圈 */
    return a;           /* 返回折算后的角度 */
}

/* 把两个字节按“高字节在前”拼成有符号 16 位整数。
 * MPU6050 的输出寄存器就是大端顺序（0x3B 是高字节、0x3C 是低字节） */
static int16 word(const uint8 *p)
{
    return (int16)(((uint16)p[0] << 8) | p[1]); /* 高字节左移 8 位，再或上低字节 */
}

/* 往 MPU6050 写一个字节。0xD0 = 7 位地址 0x68 左移一位（AD0 接地） */
static uint8 reg_write(uint8 reg, uint8 value)
{
    return IIC_WriteByteToSlave(0xD0, reg, value); /* 返回 0 表示从机应答了 */
}

/* 从 MPU6050 读一个字节，用于回读配置、验证写入是否真的生效 */
static uint8 reg_read(uint8 reg, uint8 *value)
{
    return IIC_ReadByteFromSlave(0xD0, reg, value); /* 返回 0 表示读取成功 */
}

/* 立刻停机：PWM 清零，并把 PID 里攒的历史状态清掉。
 * 所有异常分支都必须走这里，保证“一出错就没力气” */
static void balance_stop(void)
{
    upright.target = CFG_BALANCE_ANGLE; /* 目标角复位到平衡点，避免停机后屏幕留残值 */
    MOTOR_Stop();      /* 交给 control.c 清零占空比（内部含换向空档处理） */
    upright.left  = 0; /* 快照里也记 0，LCD 显示才不误导 */
    upright.right = 0; /* 同上 */
    CCD_ResetControl(); /* 停机时清除 CCD 滤波/差速，重启不带旧转向 */
    PID_Reset();       /* 清掉速度环积分，避免下次启动带着旧积分顶一下车 */
    s_target_ramp = 0; /* 斜坡也归零，下次使能从 0 重新爬，不会带着上次的目标 */

    /* 目标角也复位到平衡点。
     * 不停机时这一项每 10 ms 都由第 8 步重算；一旦停机（C8 松开 / 故障 / 校准中），
     * 第 8 步不会执行，target 就会把停机前最后那一帧的值一直留在屏幕上 ——
     * 表现出来就是“Target 卡死，怎么动车都不变”。这里复位，屏幕就不会留怪值 */
}

/* 进入故障态：记录原因、停机、复位计数。
 * 故障不会自愈，必须断电重启，或把 C8 关掉重新走一遍校准 */
static void fault(uint8 why)
{
    upright.state = U_FAULT; /* 状态机切到故障 */
    upright.fault = why;     /* 记下故障码，LCD 第一行显示 E:x */
    s_off_count   = 0;       /* C8 关闭计数清零 */
    balance_stop();          /* 立即停机 */
}

/* 控制周期超时：PIT 发现上一个中断还没执行完又进了一次，由 PIT.c 调用 */
void Balance_TimingFault(void)
{
    fault(E_TIMING); /* 复用统一的故障流程，报 E:5 */
}

/*------------------------------------------------------------------------------
 * 陀螺仪零偏校准
 *---------------------------------------------------------------------------*/

/* 清零校准用的累加器和进度显示 */
static void cal_reset(void)
{
    s_cal_count       = 0;    /* 已采样点数归零 */
    s_cal_sum_pitch   = 0.0f; /* 俯仰轴累加归零 */
    s_cal_sum_pitch2  = 0.0f; /* 俯仰轴平方累加归零 */
    s_cal_sum_yaw     = 0.0f; /* 偏航轴累加归零 */
    upright.cal_count = 0;    /* LCD 显示进度归零 */
}

/* 采一个点；攒够 CFG_CAL_SAMPLES 个就结算出零偏。
 * 两个入参都是**未减零偏**的原始角速度，单位：度/秒 */
static void calibrate(float gyro_pitch, float gyro_yaw)
{
    float mean;     /* 俯仰轴零偏均值 */
    float variance; /* 俯仰轴方差，用来判断采样期间有没有晃动 */

    s_cal_sum_pitch += gyro_pitch;               /* 累加，为了求均值 */
    s_cal_sum_pitch2 += gyro_pitch * gyro_pitch; /* 累加平方，为了求方差 */
    s_cal_sum_yaw += gyro_yaw;                   /* 偏航轴也累加，转向环要用 */
    s_cal_count++;                               /* 采样点 +1 */
    upright.cal_count = s_cal_count;             /* 同步进度给 LCD */

    if (s_cal_count < CFG_CAL_SAMPLES) /* 还没攒够 */
        return;                        /* 本帧结束，下一帧接着攒 */

    /* 攒够了。理想静止时陀螺仪输出就只有零偏，所以均值就是零偏 */
    mean = s_cal_sum_pitch / (float)CFG_CAL_SAMPLES;

    /* 方差 = 均方值 - 均值的平方。
     * 方差大说明采样期间车身在动，算出来的“零偏”混进了真实角速度；
     * 用它补偿会让车永远往一个方向偏，所以宁可报错重来一遍 */
    variance = s_cal_sum_pitch2 / (float)CFG_CAL_SAMPLES - mean * mean;

    /* 两个条件任一成立都不认这次校准：方差太大 = 采样时晃了；零偏太大 = 传感器异常 */
    if (variance > CFG_CAL_VARIANCE_MAX || fabsf(mean) > CFG_CAL_BIAS_MAX) {
        s_bias_pitch = 0.0f; /* 数据不可信，先按 0 处理 */
        cal_reset();         /* 重新开始采 */
        fault(E_CAL_MOVING); /* 报 E:7，提醒“扶稳再上电” */
        return;              /* 本帧结束，等用户扶稳重来 */
    }

    s_bias_pitch  = mean;                                   /* 俯仰轴零偏定下来 */
    s_bias_yaw    = s_cal_sum_yaw / (float)CFG_CAL_SAMPLES; /* 偏航轴零偏取均值 */
    s_rate        = 0.0f;                                   /* 角速度滤波器清零，避免带着旧值进闭环 */
    s_yaw_rate    = 0.0f;                                   /* 偏航滤波器同样清零 */
    s_calibrated  = 1;                                      /* 标记“已校准” */
    upright.state = U_OFF;                                  /* 校准完成，先回待机，等 C8 打开 */
}

/*------------------------------------------------------------------------------
 * 初始化
 *---------------------------------------------------------------------------*/
void Balance_Init(void)
{
    uint8 id; /* 芯片 ID，用来确认 IIC 通不通 */
    uint8 v;  /* 回读配置用的临时变量 */

    upright.state     = U_CAL;  /* 上电先进校准态 */
    upright.fault     = E_NONE; /* 故障码清零 */
    upright.cal_count = 0;      /* 校准进度清零 */
    upright.speed_on  = 0;      /* 速度环标志先清 0 */

    /* 机械平衡点换算：CFG_BALANCE_ANGLE 是屏幕刻度，屏幕值 = 180*sin(角度)，
     * 所以真实角度 = asin(屏幕值/180)。
     * 夹到 ±0.99 是防止有人把 CFG_BALANCE_ANGLE 填成 180 以上，asin 会返回 NaN */
    s_med_angle = asinf(clampf(CFG_BALANCE_ANGLE / CFG_DISPLAY_SCALE, -0.99f, 0.99f)) * 57.2957795f;

    PID_Init(s_med_angle); /* 把机械中值交给 PID 层（写进全局 Med_Angle），并清历史状态 */

    upright.target = CFG_BALANCE_ANGLE; /* 上电时目标角就等于平衡点，LCD 才有合理显示 */
    s_pitch        = s_med_angle;       /* 姿态角按平衡点起头，避免第一帧跳变把车顶一下 */
    s_rate         = 0.0f;              /* 角速度清零 */
    s_yaw_rate     = 0.0f;              /* 偏航角速度清零 */
    s_bias_pitch   = 0.0f;              /* 零偏先清零，校准后再填真值 */
    s_bias_yaw     = 0.0f;              /* 同上 */

    IIC_Init();         /* 软件 IIC 引脚初始化 */
    LPTMR_delay_ms(50); /* 等 MPU6050 上电稳定（手册要求 ≥30 ms） */

    /* 读 WHO_AM_I(0x75)，正常必须是 0x68；读不到或值不对，说明接线/供电有问题 */
    if (reg_read(0x75, &id) || id != 0x68) {
        fault(E_IMU_INIT); /* 进故障态，LCD 显示 E:1 */
        return;            /* 初始化失败，后面的配置都不用做了 */
    }

    /* 先软复位（DEVICE_RESET 位），把芯片拉回默认状态，避免上次的残留配置干扰 */
    if (reg_write(0x6B, 0x80)) {
        fault(E_IMU_INIT); /* 写不进去就是通信有问题 */
        return;            /* 初始化失败，不再继续配置 */
    }
    LPTMR_delay_ms(100); /* 复位需要时间，等 100 ms 再配置 */

    /* 关键寄存器配置，逐条说明：
     *   0x6B PWR_MGMT_1   = 0x01  退出睡眠；时钟源选 X 轴陀螺 PLL（比内部 RC 稳）
     *   0x6C PWR_MGMT_2   = 0x00  加速度、陀螺的 6 个轴全部使能
     *   0x1A CONFIG       = 0x03  数字低通 42 Hz，滤掉电机振动的高频噪声
     *   0x19 SMPLRT_DIV   = 0x09  采样率 = 1000/(1+9) = 100 Hz，和控制周期（10 ms）对齐
     *   0x1B GYRO_CONFIG  = 0x18  ±2000 dps，灵敏度 16.4 LSB/(度/秒)
     *   0x1C ACCEL_CONFIG = 0x08  ±4 g，灵敏度 8192 LSB/g
     *   0x38 INT_ENABLE   = 0x00  不用芯片中断（我们靠 PIT 定时去读）
     *   0x23 FIFO_EN      = 0x00  不用 FIFO
     *   0x6A USER_CTRL    = 0x00  关掉 FIFO 和 IIC 主机模式 */
    if (reg_write(0x6B, 0x01) || reg_write(0x6C, 0x00) || reg_write(0x1A, 0x03) ||
        reg_write(0x19, 0x09) || reg_write(0x1B, 0x18) || reg_write(0x1C, 0x08) || /* 采样率、陀螺量程、加计量程 */
        reg_write(0x38, 0x00) || reg_write(0x23, 0x00) || reg_write(0x6A, 0x00))   /* 关中断、关 FIFO、关 IIC 主机 */
    {
        fault(E_IMU_INIT); /* 任意一条写失败就报错 */
        return;            /* 初始化失败，不再继续配置 */
    }

    /* 回读四条关键配置，确认真的写进去了。
     * IIC 有时“写成功”但芯片没接受，回读是唯一可靠的验证手段 */
    if (reg_read(0x1B, &v) || v != 0x18 || /* 陀螺量程 ±2000dps */
        reg_read(0x1C, &v) || v != 0x08 || /* 加速度量程 ±4g */
        reg_read(0x19, &v) || v != 0x09 || /* 采样率分频 100Hz */
        reg_read(0x1A, &v) || v != 0x03)   /* DLPF 42Hz */
    {
        fault(E_IMU_INIT); /* 回读不一致 → 配置没生效 */
        return;            /* 初始化失败，不再继续配置 */
    }

    LPTMR_delay_ms(100); /* 等量程切换和 DLPF 稳定后再采信数据 */

    /* 记下编码器当前计数值作为基准，这样第一帧算增量不会是一个巨大的跳变 */
    s_enc_last_l = (uint16)FTM1_CNT; /* 左轮计数基准 */
    s_enc_last_r = (uint16)FTM2_CNT; /* 右轮计数基准 */

    s_imu_ok     = 1; /* 传感器就绪，允许读数据 */
    s_calibrated = 0; /* 还没测零偏 */
    cal_reset();      /* 校准累加器清零 */
}

/*------------------------------------------------------------------------------
 * 姿态解算：一次突发读 14 字节 → 算加速度角 → 陀螺仪积分 + 加速度修正
 *---------------------------------------------------------------------------*/

/* 读一帧 IMU 并更新 s_rate / s_yaw_rate。
 * 返回 0 表示成功，返回故障码表示失败（由调用者负责停机）。
 * 出参 acc_angle：加速度单独算出来的俯仰角，单位 度
 * 出参 acc_trust：1 表示这一刻的加速度可信（在 1 g 附近），0 表示不可信
 *
 * 本车轴向（X 竖直朝上、Y 左右沿轮轴、Z 前后）：
 *   俯仰角   ← 加速度的 X、Z 两轴：Pitch = atan2(AZ, AX) × CFG_PITCH_SIGN
 *   俯仰角速度 ← 陀螺仪 Y 轴（绕左右横轴 = 整车的俯仰转轴）× CFG_PITCH_SIGN
 *   偏航角速度 ← 陀螺仪 X 轴（竖直轴，转向环用）
 * atan2 出来的角度一定落在 (-90, 90)（AX ≥ 0），不会绕圈；
 * 往哪边倒算正、往哪边倒算负由 CFG_PITCH_SIGN 决定；本车取 +1，实测“往前倒角度变小” */
static uint8 imu_update(float *acc_angle, uint8 *acc_trust)
{
    uint8 raw[14];    /* 0x3B 起连续 14 字节：ax ay az temp gx gy gz */
    int16 ax, ay, az; /* 三轴加速度原始值，8192 LSB = 1 g */
    int16 gx, gy, gz; /* 三轴角速度原始值，16.4 LSB = 1 度/秒 */
    float norm;       /* 加速度模长的平方（单位 g 的平方），判断数据可不可信 */

    /* 一次读 14 字节，比逐个读 6 次快，而且保证 6 个轴是同一时刻的数据。
     * 只有这个中断在碰 IIC 总线，所以不用加锁 */
    if (IIC_ReadMultByteFromSlave(0xD0, 0x3B, 14, raw))
        return E_IIC; /* 从机没应答，报 E:2 */

    ax = word(raw);      /* 0x3B、0x3C → X 轴加速度，竖直轴，俯仰角的“邻边” */
    ay = word(raw + 2);  /* 0x3D、0x3E → Y 轴加速度，本车不用（只参与模长） */
    az = word(raw + 4);  /* 0x3F、0x40 → Z 轴加速度，前后轴，俯仰角的“对边” */
    gx = word(raw + 8);  /* 0x43、0x44 → X 轴角速度，竖直轴 = 偏航/转向 */
    gy = word(raw + 10); /* 0x45、0x46 → Y 轴角速度，左右横轴 = 俯仰角速度 */
    gz = word(raw + 12); /* 0x47、0x48 → Z 轴角速度，前后轴 = 横滚，本车不用 */
    (void)ay;            /* 显式声明 ay 读了但不用，避免编译器告警 */
    (void)gz;            /* 显式声明 gz 读了但不用，避免编译器告警 */

    /* 模长平方 = (ax 平方 + ay 平方 + az 平方) / 8192 平方，理想静止时约等于 1（正好 1 g） */
    norm = ((float)ax * ax + (float)ay * ay + (float)az * az) / (8192.0f * 8192.0f);

    /* 三重合理性检查：
     *   norm < 0.04        → 加速度接近 0，可能是自由落体或传感器没数据
     *   norm > 20          → 数值离谱，读数被干扰或计算溢出
     *   ax、az 平方和过小  → 俯仰平面（X-Z 平面）投影太小，atan2 算出来没意义 */
    if (norm < 0.04f || norm > 40.0f || ((float)ax * ax + (float)az * az) < 10000.0f)
        return E_ACCEL; /* 报 E:3，由上层停机 */

    /* 加速度角（俯仰）：前后轴 Z 对竖直轴 X 取反正切。
     *   Pitch = atan2(AZ, AX) × CFG_PITCH_SIGN
     * 竖直时 AZ≈0、AX≈1g → 0 度；车一倒 AZ 偏离 0，角度就有了。
     * 用 atan2 而不是 atan(AZ/AX)：AX 接近 0（车横躺）时不会除零。
     * 弧度转角度：乘 1 弧度 = 57.2957795 度。
     * CFG_PITCH_SIGN 是整体方向符号（本车 +1：往前倒 → 角度变小） */
    *acc_angle = atan2f((float)az, (float)ax) * 57.2957795f * CFG_PITCH_SIGN;

    /* 加速度可信标志：只有模长落在 0.7~1.3 g 之间才用来修正姿态。
     * 车在大幅加减速时模长会明显偏离 1 g，那时的“重力方向”是假的 */
    *acc_trust = (norm > CFG_ACC_NORM_MIN && norm < CFG_ACC_NORM_MAX) ? 1U : 0U;

    /* 换算成度/秒：±2000 dps 量程下 16.4 LSB = 1 度/秒。
     * 这里存的是**没减零偏**的原始值，校准要用它求均值 */
    s_raw_pitch_rate = gy / 16.4f; /* 原始俯仰角速度（Y 轴陀螺，绕左右横轴） */
    s_raw_yaw_rate   = gx / 16.4f; /* 原始偏航角速度（X 轴陀螺，绕竖直轴） */

    /* 一阶低通：rate = rate + a*(新值 - rate)，等效于 RC 低通。
     * 目的是把电机转动、轮子过缝带来的高频抖动滤掉，否则微分项会把它放大成噪音 */
    s_rate += CFG_RATE_LPF_A * (CFG_PITCH_SIGN * (s_raw_pitch_rate - s_bias_pitch) - s_rate);

    /* 偏航轴同样低通。转向环是纯比例，对噪声敏感，滤一下更稳 */
    s_yaw_rate += CFG_RATE_LPF_A * (CFG_YAW_SIGN * (s_raw_yaw_rate - s_bias_yaw) - s_yaw_rate);

    return 0; /* 成功 */
}

/*------------------------------------------------------------------------------
 * 控制主入口：每 10 ms 被 PIT1 中断调用一次
 *---------------------------------------------------------------------------*/
void Balance_Control(void)
{
    int requested_speed, ccd_output, steer_room;
    uint16 nl, nr;   /* 编码器当前计数值 */
    int16 dl, dr;    /* 左右编码器本周期增量（有符号），单位：脉冲 */
    float acc_angle; /* 加速度单独算出来的俯仰角，度 */
    float alpha;     /* 本帧加速度修正力度，0 表示这一帧完全不信加速度 */
    uint8 acc_trust; /* 1 = 加速度可信 */
    uint8 enabled;   /* 1 = C8 按下（允许出力） */
    uint8 c9;        /* 1 = C9 开启（加入 CCD 纠偏） */
    uint8 err;       /* imu_update 的返回值 */

    upright.tick_ms = control_ms; /* 记录本帧时间戳，主循环靠它判断刷新节奏 */

    if (!s_imu_ok) /* 初始化没过 */
    {
        balance_stop(); /* 没有传感器就绝不出力 */
        return;         /* 直接返回 */
    }

    /* ---- 第 1 步：读传感器 ---- */
    err = imu_update(&acc_angle, &acc_trust); /* 内部完成突发读、滤波、可信度判断 */
    if (err)                                  /* 读失败 */
    {
        fault(err); /* 报对应故障码（E_IIC 或 E_ACCEL） */
        return;     /* 停机返回 */
    }

    /* ---- 第 2 步：零偏校准（只在 U_CAL 态执行） ---- */
    if (upright.state == U_CAL) {
        balance_stop(); /* 校准期间绝对不能出力，否则车自己动了零偏就废了 */

        calibrate(s_raw_pitch_rate, s_raw_yaw_rate); /* 用未减零偏的原始角速度 */

        if (upright.state == U_CAL) /* 还没攒够样本 */
            return;                 /* 下一帧继续 */

        if (upright.state == U_FAULT) /* 采样期间车身晃了 */
            return;                   /* 停机等用户扶稳重来 */

        /* 校准刚结束：用加速度角重新起头，把校准那 0.5 s 里积的角速度丢掉 */
        s_pitch = acc_angle;
    }

    /* ---- 第 3 步：互补滤波，算出最终姿态角 ---- */
    /* 第一帧没有历史姿态，直接用加速度角起头，避免从 0 度慢慢爬上来 */
    if (!s_attitude_started) {
        s_pitch            = acc_angle; /* 用加速度角初始化 */
        s_attitude_started = 1;         /* 标记已起头，以后不再重置 */
    }

    /* 先纯积分陀螺仪：角度 += 角速度 × 周期。短时间很准，但会慢慢漂 */
    s_pitch = wrap(s_pitch + s_rate * CFG_DT);

    /* 加速度能不能信：只有模长在 1 g 附近才用它纠偏。
     * 不可信的帧把 alpha 取 0，等于这一帧完全靠陀螺仪积分 */
    alpha = acc_trust ? CFG_ACC_TRUST_ALPHA : 0.0f;

    /* 互补滤波：把积分结果往加速度角上拉一点点。
     * alpha 很小（0.01），所以加速度只起“慢慢纠偏”的作用，
     * 短时间的真实转动仍然由陀螺仪主导，两者互补 */
    s_pitch = wrap(s_pitch + alpha * wrap(acc_angle - s_pitch));

    /* 把内部真实角度换算成“屏幕刻度”发布出去（180*sinθ）。
     * LCD 显示和原工程保持一致，但控制器内部一直用真实角度计算 */
    upright.angle = CFG_DISPLAY_SCALE * sinf(s_pitch * 0.01745329252f);
    upright.rate  = s_rate; /* 角速度直接发布，调试时很有用 */

    /* ---- 第 4 步：读按键，决定是否允许出力 ---- */
    enabled = !GPIO_Get(PTC8); /* C8 按下时引脚为低，取反得到“使能” */
    c9      = !GPIO_Get(PTC9); /* C9 开启 CCD，速度环仍常开 */

    /* C9 消抖：连续 4 帧（4 × 10 ms = 40 ms）都读到按下才认，避免手抖或干扰误触发 */
    if (c9) {
        if (s_c9_count < 4U) /* 还没到 4 次 */
            s_c9_count++;    /* 继续累加 */
    } else                   /* 松开了 */
    {
        s_c9_count = 0; /* 松手立刻清零 */
    }
    upright.speed_on = (s_c9_count >= 4U) ? 1U : 0U; /* 字段沿用，现表示 CCD 开关 */ /* 攒够 4 次才算真正按下 */

    /* ---- 第 5 步：读编码器，算左右轮速度（每个周期都读，不做分频） ---- */
    nl = (uint16)FTM1_CNT; /* 读左编码器自由运行的计数值 */
    nr = (uint16)FTM2_CNT; /* 读右编码器计数值 */

    /* 先做 uint16 减法再转 int16：计数器溢出回绕时，
     * 无符号减法天然算出正确的增量，转成有符号就得到方向 */
    dl = (int16)(uint16)(nl - s_enc_last_l); /* 左轮本周期增量 */
    dr = (int16)(uint16)(nr - s_enc_last_r); /* 右轮本周期增量 */

    s_enc_last_l = nl; /* 更新基准 */
    s_enc_last_r = nr; /* 更新基准 */

    /* 带上方向系数写进 go1 的那两个全局量：
     * 左右电机对称安装，必须让“车往前跑”时两个读数都是正的，否则速度环会互相抵消 */
    Encoder_Left  = (int)dl * CFG_ENCODER_LEFT_SIGN;  /* 左轮速度（脉冲/周期） */
    Encoder_Right = (int)dr * CFG_ENCODER_RIGHT_SIGN; /* 右轮速度（脉冲/周期） */

    /* 速度显示用左右平均，LCD 上直接读 */
    upright.speed = ((float)Encoder_Left + (float)Encoder_Right) * 0.5f;

    /* ---- 第 6 步：安全判断与状态机 ---- */
    if (!enabled) /* C8 没按下 */
    {
        balance_stop(); /* 停机（C8 是“急停 + 使能”两用） */

        if (s_off_count < 10U) /* 连续关闭计数，10 帧 × 10 ms = 100 ms */
            s_off_count++;     /* 累加 */

        if (s_off_count >= 10U) /* 确认是真的关掉了，不是抖动 */
        {
            upright.state = U_OFF;  /* 回到待机 */
            upright.fault = E_NONE; /* 顺手清故障：C8 关一下就是“人工复位” */
            if (!s_calibrated)      /* 如果还没校准过（比如上电就按着 C8） */
            {
                cal_reset();           /* 重新校准 */
                upright.state = U_CAL; /* 回到校准态 */
            }
        }
        return; /* C8 没开，后面的控制都不用做 */
    }
    s_off_count = 0; /* C8 按下了，关闭计数清零 */

    if (upright.state == U_FAULT) /* 处于故障态 */
    {
        balance_stop(); /* 保持停机 */
        return;         /* 必须断电或重新校准才能恢复 */
    }

    if (!s_calibrated) /* 还没测完零偏（C8 在上电时就按着） */
    {
        balance_stop(); /* 校准没完成不能出力 */
        return;         /* 等校准结束 */
    }

    /* 增量离谱检查：A、B 相接反时编码器会正负乱跳，
     * 这种错误的速度值一旦进速度环，车会被推得乱跑 */
    if (dl > CFG_ENCODER_MAX_DELTA || dl < -CFG_ENCODER_MAX_DELTA || /* 左轮越界 */
        dr > CFG_ENCODER_MAX_DELTA || dr < -CFG_ENCODER_MAX_DELTA)   /* 右轮越界 */
    {
        fault(E_ENCODER); /* 报 E:6 */
        return;           /* 停机返回 */
    }

    /* 倾倒保护：偏离机械平衡点超过 CFG_FALL_DEG 就判定倒了。
     * 不停机会导致电机堵转，几十秒就能烧驱动管 */
    if (fabsf(s_pitch - s_med_angle) > CFG_FALL_DEG) {
        fault(E_FALL); /* 报 E:4 */
        return;        /* 停机返回 */
    }

    upright.state = U_RUN; /* 一切正常，进入闭环运行 */

    /*==========================================================================
     * ---- 第 7 步：三个环，按参考代码（平衡小车之家那版）的顺序算 ----
     *
     * 参考代码：
     *   Velocity_out = Velocity(Target_Speed,Encoder_Left,Encoder_Right);  ← 先外环
     *   Vertical_out = Vertical(Velocity_out+Med_Angle,Pitch,gyroy);       ← 再内环，本拍就用
     *   Turn_out     = Turn(gyroz);         ← 注意轴名：参考代码是 Z 轴朝上安装，
     *                                          所以它用 gyroz 表示“绕竖直轴转”。
     *                                          本车是 X 轴朝上，竖直轴换成了 X，
     *                                          对应的是 gx（下面实际代码用的就是 gx）
     *   PWM_out      = Vertical_out;
     *   MOTO1        = PWM_out-Turn_out;
     *   MOTO2        = PWM_out+Turn_out;
     *
     * 和 go1 的两处关键区别（已按参考代码改）：
     *   ① 顺序：go1 是先算直立环、再算速度环（速度环晚一拍生效）；这里先算速度环，
     *      本拍的 Velocity_out 立刻进直立环的目标角度，外环没有额外延迟
     *   ② 总装：go1 还有一行 PWN_out = Vertical_out - Vertical_Kp*Velocity_out，
     *      它把速度环输出又乘了一遍 Kp 再减掉，正好和 Vertical_out 里的
     *      +Kp*Velocity_out 抵消 → 速度环等于白算。改成 PWM_out = Vertical_out 之后，
     *      速度环才真正闭环（稳态也起作用）
     *   CCD 纠偏由前台发布偏差，本中断叠加差速，不改变直立/速度 PID
     *========================================================================*/

    requested_speed = (int)CFG_VELOCITY_TARGET;
    ccd_output = CCD_Control(upright.speed_on, &requested_speed);

    /* 目标速度斜坡：让 s_target_ramp 每周期朝本拍 requested_speed 靠近一小步。
     * 不加这一步的话，目标从 0 直接跳到 40，速度偏差瞬间就是 -40，
     * 速度环输出当场打满，车会被满油门踹出去 */
#if (CFG_VELOCITY_RAMP > 0)
    if (s_target_ramp < requested_speed) /* 目标在上方，往上爬 */
    {
        s_target_ramp += (int)CFG_VELOCITY_RAMP;                  /* 上升一小步 */
        if (s_target_ramp > requested_speed)             /* 别冲过头 */
            s_target_ramp = requested_speed;             /* 到了就贴住目标 */
    }
    else if (s_target_ramp > requested_speed)            /* 目标在下方（比如把目标改小、或者目标为 0） */
    {
        s_target_ramp -= (int)CFG_VELOCITY_RAMP;                  /* 下降一小步 */
        if (s_target_ramp < requested_speed)             /* 别降过头 */
            s_target_ramp = requested_speed;             /* 到了就贴住目标 */
    }
#else
    s_target_ramp = requested_speed; /* 斜坡关掉：直接用目标值，行为和以前一样 */
#endif

    /* 速度环（外环）：输出是“角度修正量”，单位度。先算它，本拍就能用上。
     * 注意传的是斜坡后的 s_target_ramp，不是 CFG_VELOCITY_TARGET */
    Velocity_out = Velocity(s_target_ramp, Encoder_Left, Encoder_Right);

    /* 限幅：正常工作时这个值不会超过 ±20 度。
     * 编码器一旦被电机噪声干扰、读数某一拍跳到几百个脉冲，Kp 会把它放大成
     * ±100 以上，串到直立环的目标角度上就是“车被一脚踹出去”。
     * 限到 ±CFG_VELOCITY_OUT_MAX 之后，即使挨了干扰也只是轻微顶一下。
     * 注意这不是 PID 参数，是保护：正常工况下永远不会碰到这个边界 */
    if (Velocity_out > CFG_VELOCITY_OUT_MAX) /* 正向超限 */
        Velocity_out = CFG_VELOCITY_OUT_MAX; /* 压到上限 */
    else if (Velocity_out < -CFG_VELOCITY_OUT_MAX) /* 负向超限 */
        Velocity_out = -CFG_VELOCITY_OUT_MAX;      /* 压到下限 */

    /* 直立环（内环）：把“机械中值 + 速度环输出”当成期望角度传进去 —— 这就是串级。
     * 速度环的输出全部走目标角度这一条路进内环，不再在外面单独减一次 */
    Vertical_out = Vertical(Velocity_out + Med_Angle, s_pitch, s_rate);

    /* 转向环：按偏航角速度给出差速量。
     * s_yaw_rate 来自陀螺仪 **X 轴**（本车 X 竖直朝上，转车头就是绕 X 轴转）。
     * 参考代码里写的是 Turn(gyroz)，那是因为它的传感器 Z 轴朝上；
     * 轴换了名字，物理量还是同一个：绕竖直轴的角速度 */
    Turn_out = Turn(s_yaw_rate) + ccd_output; /* 阻尼反馈 + CCD 位置纠偏 */

#if CFG_DEBUG_VEL_DIRECT
    /* 调试模式（CFG_DEBUG_VEL_DIRECT=1）：速度环输出直通电机，直立环不参与。
     * 按住 C8、手转一个轮子，两轮应该往“抵抗”这个转动的方向转 —— 用来验极性。
     * 正常跑车时必须把开关改回 0 */
    PWN_out = Velocity_out;
#else
    /* 正常输出：速度环已经在上一行的目标角度里了，这里直接取直立环的结果。
     * （go1 原式是 Vertical_out - Vertical_Kp*Velocity_out，会把速度环抵消掉，
     *   要退回那种写法就把下面这一行换成它） */
    PWN_out = Vertical_out;
#endif

    /* 优先保证共模平衡力，再把剩余 PWM 空间分给差速。
     * 避免一边单独限幅使共模被 CCD 挤掉，造成入弯突然前后倒。 */
    PWN_out = (int)clampf((float)PWN_out, -CFG_PWM_LIMIT, CFG_PWM_LIMIT);
    steer_room = CFG_PWM_LIMIT - (PWN_out < 0 ? -PWN_out : PWN_out);
    if (steer_room > CFG_STEER_OUT_MAX) steer_room = CFG_STEER_OUT_MAX;
    Turn_out = (int)clampf((float)Turn_out, (float)-steer_room, (float)steer_room);

    /* 差速混合：左轮减、右轮加。共模管前后平衡，差模管左右转向 */
    MOTO_L = PWN_out - Turn_out; /* 左轮 */
    MOTO_R = PWN_out + Turn_out; /* 右轮 */

    /* 双轮整体限幅，和 go1 的 limit(&MOTO_L,&MOTO_R,2500,-2500) 同一个作用，
     * 本车上限换成 CFG_PWM_LIMIT（250 = 25% 占空比） */
    limit(&MOTO_L, &MOTO_R, CFG_PWM_LIMIT, -CFG_PWM_LIMIT);

    /* ---- 第 8 步：把 PWM 交给驱动层，并更新状态快照 ---- */
    MOTOR_Control(MOTO_L, MOTO_R); /* control.c 负责换向空档、写比较寄存器 */
    upright.left  = MOTO_L;        /* 记录左轮输出，LCD 显示 */
    upright.right = MOTO_R;        /* 记录右轮输出 */

    /* 目标角度换算成屏幕刻度显示：180*sin(期望角度)，
     * 期望角度就是 go1 里传进 Vertical() 的 Velocity_out + Med_Angle */
    upright.target = CFG_DISPLAY_SCALE * sinf((Velocity_out + Med_Angle) * 0.01745329252f);
}
