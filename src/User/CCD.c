#include "include.h"
#include <intrinsics.h>

unsigned char TimerFlag20ms, IntegrationTime;
u16 thre_value;
u16 CCD[128];
u16 Final_max, Final_min, Average;
volatile float Radius;
volatile u8 lane_valid;
volatile uint32 lane_ms;
volatile u16 ccd_contrast, ccd_width;
volatile int ccd_turn;
u8 right_line, left_line, line;

/* 主循环独占：图像处理/学习宽度；控制中断不会修改这些状态。 */
static u16 filtered[128];
static uint32 exposure_start, last_detection;
static float learned_width = CFG_CCD_DEFAULT_WIDTH;
static float previous_center = CFG_CCD_CENTER;
static u8 detected_before;

/* 控制中断独占：不在主循环清零，避免打断一次未完成的控制运算。 */
static float error_filter, steer_output;
static u8 control_has_lane;

static float ccd_clamp(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static u16 median3(u16 a, u16 b, u16 c)
{
    u16 tmp;
    if (a > b) { tmp = a; a = b; b = tmp; }
    if (b > c) { tmp = b; b = c; c = tmp; }
    return a > b ? a : b;
}

static void Dly_us(void)
{
    volatile u16 i;
    for (i = 0; i < 90U; ++i) asm("nop");
}

void CCD_ResetControl(void)
{
    error_filter = 0.0f;
    steer_output = 0.0f;
    control_has_lane = 0;
    ccd_turn = 0;
}

void CCD_Init(void)
{
    lane_valid = 0;
    lane_ms = 0;
    Radius = 0.0f;
    ccd_contrast = ccd_width = 0;
    right_line = left_line = line = 0;
    learned_width = CFG_CCD_DEFAULT_WIDTH;
    previous_center = CFG_CCD_CENTER;
    detected_before = 0;
    last_detection = 0;
    CCD_ResetControl();
#if CFG_CCD_ENABLE
    /* 沿用本工程接线：PTE2=CLK、PTE3=SI、ADC0_SE16=模拟输出。 */
    GPIO_Init(PORTE, 2, GPO, 0);
    GPIO_Init(PORTE, 3, GPO, 0);
    ADC_Init(ADC0);
    Integration();
#endif
    exposure_start = control_ms;
}

/* 清空/重新开始积分，不在中断里等待曝光。 */
void Integration(void)
{
    u16 i;
    GPIO_Ctrl(PORTE, 3, 1);
    Dly_us();
    GPIO_Ctrl(PORTE, 2, 1);
    Dly_us();
    GPIO_Ctrl(PORTE, 3, 0);
    GPIO_Ctrl(PORTE, 2, 0);
    for (i = 0; i < 128U; ++i) {
        Dly_us();
        GPIO_Ctrl(PORTE, 2, 1);
        Dly_us();
        GPIO_Ctrl(PORTE, 2, 0);
    }
}

void RD_TSL(void)
{
    u16 i;
    GPIO_Ctrl(PORTE, 2, 1);
    GPIO_Ctrl(PORTE, 3, 0);
    Dly_us();
    GPIO_Ctrl(PORTE, 3, 1);
    GPIO_Ctrl(PORTE, 2, 0);
    Dly_us();
    GPIO_Ctrl(PORTE, 2, 1);
    GPIO_Ctrl(PORTE, 3, 0);
    Dly_us();
    for (i = 0; i < 128U; ++i) {
        GPIO_Ctrl(PORTE, 2, 0);
        Dly_us();
        /* 原 ADC_Ave(...,5) 实际每像素做 15 次转换；这里改成三次中值。
         * 降低采集耗时，空间上再做一次三点中值去掉孤立反光/暗点。 */
        CCD[i] = ADC_Mid(ADC0, ADC0_SE16, ADC_10bit);
        GPIO_Ctrl(PORTE, 2, 1);
        Dly_us();
    }
}

void calculate_something(void)
{
    int i;
    u32 sum = 0;
    Final_max = 0;
    Final_min = 1023;
    for (i = CFG_CCD_MARGIN; i <= 127 - CFG_CCD_MARGIN; ++i) {
        filtered[i] = median3(CCD[i-1], CCD[i], CCD[i+1]);
        if (filtered[i] > Final_max) Final_max = filtered[i];
        if (filtered[i] < Final_min) Final_min = filtered[i];
        sum += filtered[i];
    }
    Average = (u16)(sum / (128 - 2 * CFG_CCD_MARGIN));
    thre_value = Final_min + (u16)(((u32)(Final_max - Final_min) *
                                  CFG_CCD_THRESHOLD_PERCENT) / 100U);
}

void mo_threshold_extract(u16 *data)
{
    int i;
    u16 hi = 0, lo = 1023;
    for (i = CFG_CCD_MARGIN; i <= 127 - CFG_CCD_MARGIN; ++i) {
        if (data[i] > hi) hi = data[i];
        if (data[i] < lo) lo = data[i];
    }
    thre_value = lo + (u16)(((u32)(hi - lo) * CFG_CCD_THRESHOLD_PERCENT) / 100U);
}

/* 在全视野中寻找连续白色段，不再强制 CCD 中心像素必须为白色。
 * 两端都有暗像素：双边线；一端超出视野：用学习的宽度推算中线。
 * 多段白色时优先选择靠近上一帧位置、宽度接近赛道的区域。
 * 单像素干扰已由中值滤波去除；边界至少需要两个暗像素支持。 */
void calculate_line(void)
{
    int i, start, end, width, best_start = 0, best_end = 0;
    const int first = CFG_CCD_MARGIN, last = 127 - CFG_CCD_MARGIN;
    u8 low_edge, high_edge, mode, best_mode = 0;
    float centre, score, best_score = 1.0e9f, best_centre = CFG_CCD_CENTER;
    uint32 now = control_ms, saved;

    if (detected_before && (uint32)(now - last_detection) > 1000UL) {
        detected_before = 0;
        previous_center = CFG_CCD_CENTER;
        learned_width = CFG_CCD_DEFAULT_WIDTH;
    }
    if (Final_max - Final_min >= CFG_CCD_MIN_CONTRAST) {
        i = first;
        while (i <= last) {
            if (filtered[i] <= thre_value) { ++i; continue; }
            start = i;
            while (i <= last && filtered[i] > thre_value) ++i;
            end = i - 1;
            width = end - start + 1;
            if (width < CFG_CCD_MIN_WIDTH || width > CFG_CCD_MAX_WIDTH) continue;
            low_edge = start >= first + 2 && filtered[start-1] <= thre_value &&
                       filtered[start-2] <= thre_value;
            high_edge = end <= last - 2 && filtered[end+1] <= thre_value &&
                        filtered[end+2] <= thre_value;
            if (low_edge && high_edge) {
                centre = 0.5f * (start + end);
                mode = 1;
            } else if (low_edge && end == last) {
                centre = start - 0.5f + 0.5f * learned_width;
                mode = 2;
            } else if (high_edge && start == first) {
                centre = end + 0.5f - 0.5f * learned_width;
                mode = 2;
            } else continue; /* 全白或边界没有可靠暗像素，不凭空猜方向。 */
            score = fabsf(centre - previous_center);
            if (mode == 1) score += 0.25f * fabsf(width - learned_width);
            else score += 8.0f;
            if (score < best_score) {
                best_score = score;
                best_start = start;
                best_end = end;
                best_centre = centre;
                best_mode = mode;
            }
        }
    }
    if (best_mode) {
        if (best_mode == 1) {
            if (!detected_before) learned_width = (float)(best_end - best_start + 1);
            else learned_width += 0.2f * ((best_end - best_start + 1) - learned_width);
        }
        previous_center = best_centre;
        detected_before = 1;
        last_detection = now;
    }

    /* 仅发布少量字段时关中断；采集、滤波和搜索过程中始终允许平衡中断。 */
    saved = __get_PRIMASK();
    DisableInterrupts;
    ccd_contrast = Final_max - Final_min;
    ccd_width = best_mode ? best_end - best_start + 1 : 0;
    if (best_mode) {
        /* 保留原命名：CCD 索引小的一端叫 right_line，不假定实车左右。 */
        right_line = (u8)best_start;
        left_line = (u8)best_end;
        line = (u8)ccd_clamp(best_centre, 0.0f, 127.0f);
        Radius = ccd_clamp(best_centre - CFG_CCD_CENTER, -64.0f, 64.0f);
        lane_ms = now;
    } else {
        left_line = right_line = 0;
        /* 保留最近有效 Radius 和时间，只在控制器限定的短时窗口内使用。 */
    }
    lane_valid = best_mode;
    __set_PRIMASK(saved);
}

void CCD_Service(void)
{
#if CFG_CCD_ENABLE
    /* control_ms 是离散的 10 ms 节拍，多等一拍，保证实际曝光不短于设置值。 */
    if ((uint32)(control_ms - exposure_start) < CFG_CCD_EXPOSURE_MS + CFG_PERIOD_MS) return;
    RD_TSL();
    Integration();
    exposure_start = control_ms;
    calculate_something();
    calculate_line();
#endif
}

/* 只调用一次/10 ms。enabled 为消抖后的 C9；C8/故障由 balance.c 上层处理。
 * 返回 CCD 差速，不含陀螺仪阻尼；target_speed 只在不可靠时减速。
 * 单边线保持前进；全丢线超时只让目标速度回零，不关闭直立控制。 */
int CCD_Control(u8 enabled, int *target_speed)
{
    float desired = 0.0f, error;
    int cap = CFG_CCD_SINGLE_SPEED;
    u8 slow = 0;
    uint32 age = (uint32)(control_ms - lane_ms);
    if (!CFG_CCD_ENABLE || !enabled) {
        CCD_ResetControl();
        return 0;
    }
    if (lane_valid && age <= CFG_CCD_STALE_MS) {
        control_has_lane = 1;
        error = Radius;
        if (error > CFG_CCD_DEADBAND) error -= CFG_CCD_DEADBAND;
        else if (error < -CFG_CCD_DEADBAND) error += CFG_CCD_DEADBAND;
        else error = 0.0f;
        error_filter += CFG_CCD_FILTER_A * (error - error_filter);
        desired = CFG_CCD_SIGN * CFG_CCD_KP * error_filter;
        slow = lane_valid == 2;
    } else if (control_has_lane && age <= CFG_CCD_LOST_HOLD_MS) {
        desired = CFG_CCD_SIGN * CFG_CCD_KP * error_filter;
        slow = 1;
    } else {
        *target_speed = 0;
        error_filter = 0.0f;
        control_has_lane = 0;
    }
    if (slow) {
        if (*target_speed > cap) *target_speed = cap;
        if (*target_speed < -cap) *target_speed = -cap;
    }
    desired = ccd_clamp(desired, -CFG_CCD_OUT_MAX, CFG_CCD_OUT_MAX);
    steer_output += ccd_clamp(desired - steer_output, -CFG_CCD_SLEW, CFG_CCD_SLEW);
    ccd_turn = (int)(steer_output + (steer_output < 0.0f ? -0.5f : 0.5f));
    return ccd_turn;
}

void UART_Send_CCD(UARTn_e uart, unsigned short int *data)
{
    int i;
    UART_Put_Char(uart, 'T');
    for (i = 0; i < 128; ++i) {
        UART_Put_Char(uart, (u8)(data[i] >> 8));
        UART_Put_Char(uart, (u8)data[i]);
    }
}
