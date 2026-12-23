#ifndef INCLUDE_H_
#define INCLUDE_H_

/*
 * 包含Cortex-M内核的通用头文件
 */
#include    <stdio.h>                       //printf
#include    <string.h>                      //memcpy
#include    <stdlib.h>                      //malloc


/******COMMON******/
#include "math.h"


#include "common.h"
#include "MK60N512VMD100.h"   //寄存器映像头文件




#include "ADC.h"
#include "GPIO.h"
#include "PLL.h"
#include "UART.h"
#include "vectors.h"

#include "FTM.h"
#include "I2C.h"
#include "Serial_oscilloscope.h"
#include "DMA.h"
#include "Lptmr.h"
#include "CCD.h"
#include "8700_2100.h"
#include "Karman.h"
#include "Calculate.h"
#include "u_iic.h"
#include "LQMPU6050.h"
#include "LQ9AX.h"
#include "GPIO_Cfg.h"
#include "LQ12864.h"
#include "OV7620.h"
#include "LQLED.h"

#include "pid.h"
#include "Init.h"
#include "balance.h"
#include "control.h"
#include "PIT.h"


         extern   int  OFFSET0;      //最远处，赛道中心值综合偏移量
         extern   int  OFFSET1;      //第二格
         extern   int  OFFSET2;      //最近，第三格

    extern void time_delay_ms(u32 ms); 

// USER Include start

#include "stand_ctr.h"


// USER Include end




#endif