/******************** LQ_K60_函数库 v1.0 **********************
 * 功能             ：OV7620实现光标追踪
 * 日期             ：2016-03-21
 * 实验平台         ：龙邱K60P144SYSVG母板VC 
 * 晶振             ：有源50MHZ
 * 内核             ：180MHZ
 * 总线             ：90MHZ
 * 开发环境         ：IAR 7.3及以上
 * 作者             ：chiusir
 * 淘宝店           ：https://longqiu.taobao.com
*************************************************************/
#ifndef __OV7620_H_
#define __OV7620_H_

#define LIN  320  //列
#define ROW  240  //行

#define L80   80
#define R60   60

#define OLEDV   80
#define OLEDH   60


#define  ROWS                   240          //扫描行数
#define  LINES                  320         //扫描列数

#define  Use_ROWS               60 
#define  Use_Line               100

#define SCL_Out         DDRE1=1      //配置输出作为SCL_Out
#define SDA_Out         DDRE0=1      //配置作为输出作为SDA_Out
#define SDA_In          DDRE0=0      //配置作为输入作为SDA_In


#define SCL_High        PTE1_OUT=1      //配置输出高电平
#define SCL_Low         PTE1_OUT=0      //配置输出低电平
#define SDA_High        PTE0_OUT=1      //配置输出高电平
#define SDA_Low         PTE0_OUT=0      //配置输出低电平
#define SDA_Data        PTE0_IN         //读取引脚上的引脚状态

#define     SLH       24 
#define     FLINE     25  
#define     SLINE     40
#define     TLINE     55
#define     MAX_ROW   60
#define     MAX_COL   100 

extern u8 threshold;

void OV7620_Init(void);
void SendPicture(void);

void SCCB_Init(void);
void SCCB_Wait(void);
void SCCB_Stop(void);
void SCCB_Star(void);
uint8 SCCB_SendByte(uint8 Data);
void SCB_RegWrite(uint8 Device,uint8 Address,uint8 Data);

void  Motor_Ctrl(u16 duty);
void  Motor(void);      
void  Car_Init(void); 
void  Cam_Init(void);
void Step_Angle_Set(s16 duty);
void  Motor_PWM_Set(s16 duty1, s16 duty2);
void  Get_Pixel(void);
void  SendPicture() ;
void  Get_Threshold(void);
void  Get_Back(void);
void  Draw_Road(void);
void  Get_Use_Image(void);
void Draw_STD(void);
void yuzhi(void);
void Get_Back_Write(void);
void get_route();
void Direction_Control(void);
void S_direction(void);
void X_S(void) ;
void cross(void) ;
void servio_control(void);
void servio_control_cross(void) ;
void Road_classify(void) ;
void Get_Middle(void);
void Pixle_Filter(void);
void Seek_Road(void);
void findtixing(void);
#endif