#ifndef __CCD_H__
#define __CCD_H__

/* 由主循环原子发布，中断只读取；Radius 单位是像素。 */
extern volatile float Radius;
extern volatile u8 lane_valid; /* 0=无效，1=双边线，2=单边线推算 */
extern volatile uint32 control_ms, lane_ms;
extern volatile u16 ccd_contrast, ccd_width;
extern volatile int ccd_turn;
extern u8 right_line, left_line, line;
extern u16 CCD[128];
extern unsigned char TimerFlag20ms, IntegrationTime;
extern u16 thre_value;

void CCD_Init(void);
void CCD_Service(void); /* 仅主循环调用，允许控制中断抢占 */
void CCD_ResetControl(void); /* 仅控制中断/初始化调用 */
int CCD_Control(u8 enabled, int *target_speed); /* 10 ms 控制中断调用 */
void RD_TSL(void);
void Integration(void);
void calculate_something(void);
void calculate_line(void);
void mo_threshold_extract(u16 *ana_data);
void UART_Send_CCD(UARTn_e uart, unsigned short int *data);

#endif
