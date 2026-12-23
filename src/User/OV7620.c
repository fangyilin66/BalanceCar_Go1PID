#include "include.h"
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

/* 赛道中心偏移量：原文件里对 OFFSET0/1/2 只赋值、没有定义，
 * 不补这三行链接会报“未定义符号”（include.h 里是 extern 声明） */
int OFFSET0;   /* 最远处：赛道中心值综合偏移量 */
int OFFSET1;   /* 第二格 */
int OFFSET2;   /* 最近，第三格 */

/* 图像缓冲区：原文件只有 extern 声明、没有定义，链接会报“未定义符号”。
 * 这里补上真正的定义（240x320 灰度 + 60x100 二值），约 81 KB RAM。
 * 本车不用摄像头，这块 RAM 是白占的；不需要就在 IAR 里把 OV7620.c
 * 设为 Exclude from build，RAM 立刻省下来 */
u8          Image_Data[ROWS][LINES];                /* 原始灰度图，240 行 x 320 列 */
volatile u8 Image_Use[Use_ROWS][Use_Line];          /* 剔除之后的数组，60 行 x 100 列 */
          u8   Pixle [Use_ROWS][Use_Line];
//u8       threshold[Use_ROWS];      
u8 threshold = 128;


u8 control_f=0;
u8 control_f_cross=0;
u8 control_hang;
u8 motor_f=0;
u8 da_S=0;
u8 straight_f=0;  
u8 S_f=0;
u8 hang;
u8 line_route = 0;
u8 Rights[60];
u8 Lefts[60];
u8 center_line[Use_ROWS];u8 hang;
s16  Dir_Ctr_Out = 0;
s16  Dir_Error = 0;


//OV7620摄像头图像采集中断处理函数，（图像有偏移，待解决）
void PORTC_Interrupt(void)
{
}

// OV7620 Port Init
void Cam_Init(void)
{
    u16 i=0,j=0;
       
      EXTI_Init(PTC,6,rising_down);   //行中断
      EXTI_Init(PTC,7,falling_up);    //场中断 

       for(i=0; i<ROWS; i++)
       {
          for(j=0;j< LINES;j++)
          {
             Image_Data[i][j] = 0;
          }
        } 
}
void Car_Init(void)
{   
    SCCB_Init();
    SCB_RegWrite(0x42,0x11,0x03); 
    SCB_RegWrite(0x42,0x14,0x24);    
    SCB_RegWrite(0x42,0x28,0x20); 
    SCCB_Wait();    
    Cam_Init();   
}

//void yuzhi(void)
//{
//
//  int max;
//  int min;
//  
//  int nr; //行
//  int nc; //列
//  
//  for(nr=0;nr<Use_ROWS;nr++)
//  {  
//    max=0;
//    min=255;
//    
//    for(nc=0;nc<Use_Line;nc=nc+2)
//    {
//        if(Image_Use[nr][nc]<=min)     //Image_Use[nr][nc]代表在这个二维位置像素的灰度  （0-255之间）
//        {
//          min=Image_Use[nr][nc];
//        }
//        if(Image_Use[nr][nc]>=max)
//        {
//          max=Image_Use[nr][nc];
//        }
//    }   
//    threshold[nr]=(int)(2*(max+min)/5);             //灰度分界值
//  }   
//}

void Get_Back_Write(void)
{
    int i = 0;
    int j = 0;
    //yuzhi();
    for(i = 0; i < Use_ROWS; i++)
    {
        for(j = 0; j < Use_Line; j++)
        {
            if(Image_Use[i][j] > threshold)   //此处阈值设置，根据环境的光线来设定    
                Pixle[i][j] = 255;
            else                                        
                Pixle[i][j] = 0;
        }    
    }
}


/***********************************************
名称：信息处理函数
功能：对采集到的数据进行提取
      分别把两黑线放入数组
      算出中心线并放入数组
************************************************/

void get_route()
{
  
  unsigned char chazhi_f_s;      //第二行减第一行的限值，用于滤波
  center_line[0]=50;//第0行的中心，是50列
  int hang; //行
    //int line; //列
    int temp=0;//临时数值
    
    
  for(hang=Use_ROWS;hang > 1; hang--) 
  {
       //get right point，逐行查找赛道边沿--右侧
       for(line_route=center_line[hang-1];line_route<=Use_Line-1;line_route++)
       {
              
           if((Pixle[hang][line_route]   >  100&&              //white
               Pixle[hang][line_route+1] <= 100&&              //black
               Pixle[hang][line_route+2] <= 100&&hang<=40)      //小于40行用两个黑点判断
            ||(Pixle[hang][line_route]   >  100&&
               Pixle[hang][line_route+1] <= 100&&hang>40))    //大于40行用一个黑点判断
            {
                  Rights[hang]=line_route;            //因为摄像头倒装，所以是从右向左扫描
                  break;                     
             } 
           else   Rights[hang]=Use_Line;
          
    }// finish get right piont
          
    // get left piont ，找左侧边沿   
    for(line_route=center_line[hang-1];line_route>=1;line_route--)
    {
           if((Pixle[hang][line_route]    >   100 &&            //white
               Pixle[hang][line_route-1]  <=  100 &&            //black
               Pixle[hang][line_route-2]  <=  100 &&hang<=40)   //black
            ||(Pixle[hang][line_route]    >   100 &&
               Pixle[hang][line_route-1]  <=  100 &&hang>40))
           {
                  Lefts[hang]=line_route;
                  break; 
           } 
           else  Lefts[hang]=0;
     }
      
      /**********限幅滤波*************/   
          
      //中心
      center_line[hang]=(u8)((Rights[hang]+Lefts[hang])/2);
      
      if(center_line[hang-1]>center_line[hang]&&hang>=2) 
      {
             chazhi_f_s=(center_line[hang-1]-center_line[hang]);
             if(chazhi_f_s<=6)                                          //下一行的中心位置与本行中心位置差值大于于6，就等于本行中心位置    （消抖滤波）
             {
              ; 
             } 
             else  center_line[hang-1]=center_line[hang];
             Pixle[hang][center_line[hang]]=0;
      }
      
      if(center_line[hang-1]<center_line[hang]&&hang>=2) 
      {
           chazhi_f_s=(center_line[hang]-center_line[hang-1]);
           if(chazhi_f_s<=6)
           {
             ; 
           } 
           
           else  center_line[hang-1]=center_line[hang];
           Pixle[hang][center_line[hang]]=0;
      }
      //printf("\r\nL:%3d,  R:%3d  %3d  %3d", Lefts[hang], Rights[hang],center_line[hang], hang);
   }   


      temp=0;
    for(hang=20; hang<30; hang++)
    {  	 
		
		temp=temp+center_line[hang];
		
  	}
  	OFFSET0=temp/10-50;
  	temp=0;
  	for(hang=30; hang<50; hang++)
    {  	    
	    
		temp=temp+center_line[hang];	
		
  	}
  	OFFSET1=temp/20-50;    	
  	temp=0;
  	for(hang=50; hang<60; hang++)
    {  	    
	    
		temp=temp+center_line[hang];  
		
  	}
  	OFFSET2=temp/10-50;   	
  	return;




}




u8 Zhidao_num = 0;
u8 Zhidao_Flag = 0;
u8 Wandao_Flag = 0;
u8 youwan_num = 0;
u8 youwan_flag = 0;
u8 zuowan_num = 0;
u8 zuowan_flag = 0;

void Pixle_Filter(void)
{  
    int nr; //行
    int nc; //列
  
    for(nr=1; nr<Use_ROWS-1; nr++)
    {  	    
	    for(nc=1; nc<Use_Line-1; nc=nc+1)
	    {
			    if(((Pixle[nr][nc+1]/*右*/==Pixle[nr-1][nc]/*左*/)&&(Pixle[nr-1][nc]/*左*/==Pixle[nr-1][nc]/*上*/)&&(Pixle[nr-1][nc]/*左*/!=Pixle[nr][nc]))|| \
			       ((Pixle[nr][nc+1]/*右*/==Pixle[nr-1][nc]/*左*/)&&(Pixle[nr-1][nc]/*左*/==Pixle[nr+1][nc]/*下*/)&&(Pixle[nr-1][nc]/*左*/!=Pixle[nr][nc]))|| \
			        
			       ((Pixle[nr][nc+1]/*右*/==Pixle[nr+1][nc]/*下*/)&&(Pixle[nr+1][nc]/*下*/==Pixle[nr-1][nc]/*上*/)&&(Pixle[nr+1][nc]/*下*/!=Pixle[nr][nc])))
			    {
			      	Pixle[nr][nc]=Pixle[nr][nc+1];
			    }
                            else if((Pixle[nr+1][nc]/*下*/==Pixle[nr-1][nc]/*左*/)&&(Pixle[nr-1][nc]/*左*/==Pixle[nr-1][nc]/*上*/)&&(Pixle[nr-1][nc]/*左*/!=Pixle[nr][nc]))
                            {
                              Pixle[nr][nc]=Pixle[nr+1][nc];
                            }
	    }	  
    }  
}
void Draw_Road(void)
{ 	 
  uint8 i = 0, j = 0,temp=0;
  
  //发送帧头标志
  for(i=8;i<56;i+=8)//6*8=48行 
  {
          LCD_Set_Pos(0,i/8-1);
          for(j=1;j<Use_Line;j++) 
          { 
            temp=0;
            if(Pixle[0+i][j]) temp|=1;
            if(Pixle[1+i][j]) temp|=2;
            if(Pixle[2+i][j]) temp|=4;
            if(Pixle[3+i][j]) temp|=8;
            if(Pixle[4+i][j]) temp|=0x10;
            if(Pixle[5+i][j]) temp|=0x20;
            if(Pixle[6+i][j]) temp|=0x40;
            if(Pixle[7+i][j]) temp|=0x80;
            LCD_WrDat(temp); 	  	  	  	  
          }
  }
  LCD_Set_Pos(50,0);
  LCD_WrDat(0XFF); 
  LCD_Set_Pos(50,1);
  LCD_WrDat(0XFF);
 	 
}

/*************************************************************************
*                    北京龙邱智能科技 K60开发板           
*
*  函数名称：void SCCB_Init(void)
*  功能说明：配置SCCB所用引脚为GPIO功能，暂时不配置数据方向
*  参数说明：无
*  函数返回：无
*  修改时间：2014年1月5日
*  备    注：
*************************************************************************/
void SCCB_Init(void)
{
  GPIO_Init(PORTE, 0,GPO,0);   //配置为GPIO功能
  GPIO_Init(PORTE, 1,GPO,0);   //配置为GPIO功能

}

/*************************************************************************
*                    北京龙邱智能科技 K60开发板           
*
*  函数名称：void SCCB_Wait(void)
*  功能说明：SCCB等待演示
*  参数说明：无
*  函数返回：无
*  修改时间：2014年1月5日
*  备    注：
*************************************************************************/
void SCCB_Wait(void)
{
  uint8 i=0;
 for(i=0;i<200;i++)
  { 
    asm ("nop");
  }

}

/*************************************************************************
*                    北京龙邱智能科技 K60开发板           
*
*  函数名称：void SCCB_Star(void)
*  功能说明：启动函数
*  参数说明：无
*  函数返回：无
*  修改时间：2014年1月5日
*  备    注：
*************************************************************************/
void SCCB_Star(void)
{
  SCL_Out;
  SDA_Out;
  SCCB_Wait();
  SDA_High;
  SCL_High;  
  SCCB_Wait();
  SDA_Low;
  SCCB_Wait();
  SCL_Low;

}
/*************************************************************************
*                    北京龙邱智能科技 K60开发板           
*
*  函数名称：void SCCB_Stop(void)
*  功能说明：停止函数
*  参数说明：无
*  函数返回：无
*  修改时间：2014年1月5日
*  备    注：
*************************************************************************/
void SCCB_Stop(void)
{
  SCL_Out;
  SDA_Out;
  SCCB_Wait();
  SDA_Low;
  SCCB_Wait();
  SCL_High;
  SCCB_Wait();
  SDA_High;
  SCCB_Wait();

}
/*************************************************************************
*                    北京龙邱智能科技 K60开发板           
*
*  函数名称：uint8 SCCB_SendByte(uint8 Data)
*  功能说明：SCCB发送字节函数
*  参数说明：要发送的字节
*  函数返回：应答信号
*  修改时间：2014年1月5日
*  备    注：
*************************************************************************/
uint8 SCCB_SendByte(uint8 Data)
{
   uint8 i;
   uint8 Ack;
  SDA_Out;
  for( i=0; i<8; i++)
   {
    if(Data & 0x80) SDA_High;
    else            SDA_Low;
    
    Data <<= 1;
    SCCB_Wait();
    SCL_High;
    
    SCCB_Wait();
    SCL_Low;
    SCCB_Wait();
  }
  SDA_High;
  SDA_In;
  SCCB_Wait();
  
  SCL_High;
  SCCB_Wait();
  Ack = SDA_Data;
  SCL_Low;
  SCCB_Wait();
  return Ack;
}

/*************************************************************************
*                    北京龙邱智能科技 K60开发板           
*
*  函数名称：void SCB_RegWrite(uint8 Device,uint8 Address,uint8 Data)
*  功能说明：向设备写数据
*  参数说明：要发送的字节
*  函数返回：应答信号
*  修改时间：2014年1月5日
*  备    注：
*************************************************************************/
void SCB_RegWrite(uint8 Device,uint8 Address,uint8 Data)
{
  uint8 i;
  uint8 Ack;
  for( i=0; i<20; i++)
  {
    SCCB_Star();
    Ack = SCCB_SendByte(Device);
    if( Ack == 1 )
    {
      continue;
    }
    
    Ack = SCCB_SendByte(Address);
    if( Ack == 1 )
    {
      continue;
    }
    
    Ack = SCCB_SendByte(Data);
    if( Ack == 1 )
    {
      continue;
    }
    
    SCCB_Stop();
    if( Ack == 0 ) break;
  }
}

