/*******************************************************************************
【平    台】龙邱KV58F24智能车VD母板
【编    写】CHIUSIR
【E-mail  】chiusir@163.com
【软件版本】V1.0
【最后更新】2017年12月15日
【相关信息参考下列地址】
【网    站】http://www.lqist.cn
【淘宝店铺】http://shop36265907.taobao.com
------------------------------------------------
【dev.env.】IAR7.80.4及以上版本
【Target  】MKV58F1M0VLQ24
【Crystal 】 50.000Mhz
【busclock】137.500MHz
【pllclock】275.000MHz

本程序尚在调试中，用户可以在次基础上修改--2018/11/20
如果你能调试并共享给大家，相信赠人玫瑰手留余香，大家都会感谢你的！！！

QQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQ*/
#include "include.h"
#include "LQMPU6050.h"
//int16_t aacx,aacy,aacz;	//加速度传感器原始数据
//int16_t gyrox,gyroy,gyroz;	//陀螺仪原始数据
float Attitude_Angel_P;
int MPU6050_Offset_Finished=0; //零漂计算完成标志位
int d;
MPU6050 MPU_State; //当前返回值
MPU6050 MPU_Offset;//零漂值
        
MPU6050_Treated MPU_Treated; //经过滑动处理的数据
//初始化MPU6050
//返回值:0,成功
//    其他,错误代码
uint8_t MPU6050_Init(void)
{
    uint8_t res;
    IIC_Init();     ////MPU6050 支持400K I2C
    res=MPU_Read_Byte(MPU6050_ADDR,WHO_AM_I);           //读取MPU6050的ID
    /*if(res!=MPU6050_ID) //器件ID正确
    {
        printf("ID=%#X\r\n",res);
        printf("MPU6050 is fail!\n");
    }
    else  printf("MPU6050 is OK!\n");*/

    res = 0;
    res += MPU_Write_Byte(MPU6050_ADDR,MPU_PWR_MGMT1_REG,0X80);//复位MPU6050
    LPTMR_delay_ms(100);  //延时100ms
    res += MPU_Write_Byte(MPU6050_ADDR,MPU_PWR_MGMT1_REG,0X00);//唤醒MPU6050
    res += MPU_Set_Gyro_Fsr(3);					        	//陀螺仪传感器,±2000dps   
    res += MPU_Set_Accel_Fsr(1);					       	 	//加速度传感器,±4g
    res += MPU_Set_Rate(1000);						       	 	//设置采样率1000Hz
    res += MPU_Write_Byte(MPU6050_ADDR,MPU_CFG_REG,0x02);      //设置数字低通滤波器   98hz
    res += MPU_Write_Byte(MPU6050_ADDR,MPU_INT_EN_REG,0X00);   //关闭所有中断
    res += MPU_Write_Byte(MPU6050_ADDR,MPU_USER_CTRL_REG,0X00);//I2C主模式关闭
//    MPU_Write_Byte(MPU6050_ADDR,MPU_FIFO_EN_REG,0X00);	//关闭FIFO
//    MPU_Write_Byte(MPU6050_ADDR,MPU_INTBP_CFG_REG,0X80);//INT引脚低电平有效
    res += MPU_Write_Byte(MPU6050_ADDR,MPU_PWR_MGMT1_REG,0X01);  	//设置CLKSEL,PLL X轴为参考
    res += MPU_Write_Byte(MPU6050_ADDR,MPU_PWR_MGMT2_REG,0X00);  	//加速度与陀螺仪都工作
    
    /*if(res == 0)  //上面寄存器都写入成功
    {
        printf("MPU set is OK!\n");
    }
    else return 1;*/
    
    return 0;
}



//设置MPU6050陀螺仪传感器满量程范围
//fsr:0,±250dps;1,±500dps;2,±1000dps;3,±2000dps
//返回值:0,设置成功
//    其他,设置失败 
uint8_t MPU_Set_Gyro_Fsr(uint8_t fsr)
{
	return MPU_Write_Byte(MPU6050_ADDR,MPU_GYRO_CFG_REG,fsr<<3);//设置陀螺仪满量程范围  
}
//设置MPU6050加速度传感器满量程范围
//fsr:0,±2g;1,±4g;2,±8g;3,±16g
//返回值:0,设置成功
//    其他,设置失败 
uint8_t MPU_Set_Accel_Fsr(uint8_t fsr)
{
	return MPU_Write_Byte(MPU6050_ADDR,MPU_ACCEL_CFG_REG,fsr<<3);//设置加速度传感器满量程范围  
}

//设置MPU6050的数字低通滤波器
//lpf:数字低通滤波频率(Hz)
//返回值:0,设置成功
//    其他,设置失败 
uint8_t MPU_Set_LPF(uint16_t lpf)
{
	uint8_t data=0;
	if(lpf>=188)data=1;
	else if(lpf>=98)data=2;
	else if(lpf>=42)data=3;
	else if(lpf>=20)data=4;
	else if(lpf>=10)data=5;
	else data=6; 
	return MPU_Write_Byte(MPU6050_ADDR,MPU_CFG_REG,data);//设置数字低通滤波器  
}

//设置MPU6050的采样率(假定Fs=1KHz)
//rate:4~1000(Hz)
//返回值:0,设置成功
//    其他,设置失败 
uint8_t MPU_Set_Rate(uint16_t rate)
{
	uint8_t data;
	if(rate>1000)rate=1000;
	if(rate<4)rate=4;
	data=1000/rate-1;
	data=MPU_Write_Byte(MPU6050_ADDR,MPU_SAMPLE_RATE_REG,data);	//设置数字低通滤波器
 	return MPU_Set_LPF(rate/2);	//自动设置LPF为采样率的一半
}

//得到温度值
//返回值:温度值(扩大了100倍)
short MPU_Get_Temperature(void)
{
    uint8_t buf[2]; 
    short raw;
	float temp;
	MPU_Read_Len(MPU6050_ADDR,MPU_TEMP_OUTH_REG,2,buf); 
    raw=((uint16_t)buf[0]<<8)|buf[1];  
    temp=21+((double)raw)/333.87;  
    return (short)temp*100;
}
//得到陀螺仪值(原始值)
//gx,gy,gz:陀螺仪x,y,z轴的原始读数(带符号)
//返回值:0,成功
//    其他,错误代码
uint8_t MPU_Get_Gyroscope()
{
    uint8_t buf[6],res; 
	res=MPU_Read_Len(MPU6050_ADDR,MPU_GYRO_XOUTH_REG,6,buf);
	if(res==0)
	{
		gyrox=((uint16_t)buf[0]<<8)|buf[1];  
		gyroy=((uint16_t)buf[2]<<8)|buf[3];  
		gyroz=((uint16_t)buf[4]<<8)|buf[5];
                if(MPU6050_Offset_Finished)
                  {
                    gyrox=(gyrox-MPU_Offset.gyro.x);  
		   gyroy=(gyroy-MPU_Offset.gyro.y);  
		    gyroz=(gyroz-MPU_Offset.gyro.z);  
                  } 
        }
    return res;
}
//得到加速度值(原始值)
//gx,gy,gz:陀螺仪x,y,z轴的原始读数(带符号)
//返回值:0,成功
//    其他,错误代码
uint8_t MPU_Get_Accelerometer()
{
    uint8_t buf[6],res;  
	res=MPU_Read_Len(MPU6050_ADDR,MPU_ACCEL_XOUTH_REG,6,buf);
	if(res==0)
	{
		aacx=((uint16_t)buf[0]<<8)|buf[1];  
		aacy=((uint16_t)buf[2]<<8)|buf[3];  
		aacz=((uint16_t)buf[4]<<8)|buf[5];
	} 	
    return res;
}

//得到加计值、温度值、角速度值(原始值)
//gx,gy,gz:陀螺仪x,y,z轴的原始读数(带符号)
//返回值:0,成功
//    其他,错误代码
uint8_t MPU_Get_Raw_data(short *ax,short *ay,short *az,short *gx,short *gy,short *gz)
{
    uint8_t buf[14],res;  
	res=MPU_Read_Len(MPU6050_ADDR,MPU_ACCEL_XOUTH_REG,14,buf);
	if(res==0)
	{
		*ax=((uint16_t)buf[0]<<8)|buf[1];  
		*ay=((uint16_t)buf[2]<<8)|buf[3];  
		*az=((uint16_t)buf[4]<<8)|buf[5];
                *gx=((uint16_t)buf[8]<<8)|buf[9];  
		*gy=((uint16_t)buf[10]<<8)|buf[11];  
		*gz=((uint16_t)buf[12]<<8)|buf[13];
	} 	
    return res;
}


//IIC连续写
//addr:器件地址 
//reg:寄存器地址
//len:写入长度
//buf:数据区
//返回值:0,正常
//    其他,错误代码
uint8_t MPU_Write_Len(uint8_t addr,uint8_t reg,uint8_t len,uint8_t *buf)
{
    return IIC_WriteMultByteToSlave(addr, reg, len, buf);
} 

//IIC连续读
//addr:器件地址
//reg:要读取的寄存器地址
//len:要读取的长度
//buf:读取到的数据存储区
//返回值:0,正常
//    其他,错误代码
uint8_t MPU_Read_Len(uint8_t addr,uint8_t reg,uint8_t len,uint8_t *buf)
{ 
    return IIC_ReadMultByteFromSlave(addr, reg, len, buf);     
}


//IIC写一个字节 
//devaddr:器件IIC地址
//reg:寄存器地址
//data:数据
//返回值:0,正常
//    其他,错误代码
uint8_t MPU_Write_Byte(uint8_t addr,uint8_t reg,uint8_t value)
{
    return IIC_WriteByteToSlave(addr, reg, value);
}

//IIC读一个字节 
//reg:寄存器地址 
//返回值:读到的数据
uint8_t MPU_Read_Byte(uint8_t addr,uint8_t reg)
{
    uint8_t value;
    IIC_ReadByteFromSlave(addr, reg, &value);
    return value;
}


extern unsigned short send_data[8];
void Test_MPU6050(void)
{
  
 // int16_t temp;                          //温度 
extern  uint16_t a[9];
  char  txt[30]="X:";
      MPU6050_Init();           
  while(1)
  {
//    temp=MPU_Get_Temperature();	//得到温度值
    // MPU_Get_Raw_data(&aacx,&aacy,&aacz,&gyrox,&gyroy,&gyroz);	//得到加速度传感器数据
    MPU_Get_Accelerometer();
    MPU_Get_Gyroscope();
    sprintf((char*)txt,"ax:%06d",aacx);
    LCD_P6x8Str(0,0,(u8*)txt);
    UART_Put_Str(UART4,txt); 
    sprintf((char*)txt,"ay:%06d",aacy);
    LCD_P6x8Str(0,1,(u8*)txt);
    UART_Put_Str(UART4,txt); 
    sprintf((char*)txt,"az:%06d",aacz);
    LCD_P6x8Str(0,2,(u8*)txt);
    UART_Put_Str(UART4,txt); 
    sprintf((char*)txt,"gx:%06d",gyrox);
    LCD_P6x8Str(0,3,(u8*)txt);
    UART_Put_Str(UART4,txt); 
    sprintf((char*)txt,"gy:%06d",gyroy);
    LCD_P6x8Str(0,4,(u8*)txt);
    UART_Put_Str(UART4,txt); 
    sprintf((char*)txt,"gz:%06d",gyroz);
    LCD_P6x8Str(0,5,(u8*)txt);                    //OLED刷新数据
    UART_Put_Str(UART4,txt);                //串口调试助手查看数据
   
/*    send_data[0]=aacx;
    send_data[1]=aacy;
    send_data[2]=aacz;
    send_data[3]=gyrox;
    send_data[4]=gyroy;
    send_data[5]=gyroz;  
    Data_Send(UART_4,send_data); */  //虚拟示波器显示（匿名上位机）
    LPTMR_delay_ms(100);
    GPIO_Reverse (PORTA, 17);    //LED闪烁
  }
}

void MPU6050_Offset(void)
{
        uint8 i, Count = 100;
	int16 temp[3] = {0};
             
       for (i = 0; i < Count; i++)
	{
        
             MPU_Get_Gyroscope();
             LPTMR_delay_ms(3);;    
		
            
              
              temp[0] +=  gyrox;
              temp[1] +=  gyroy;
              temp[2] +=  gyroz;
	}

	MPU_Offset.gyro.x = temp[0] / Count;
	MPU_Offset.gyro.y = temp[1] / Count;
	MPU_Offset.gyro.z = temp[2] / Count;
        MPU6050_Offset_Finished=1;

}
/***************************************************************
@Fucation ： 数据滑动滤波
@Author ： bc
@Data ： 2018/2/1
@Note ： 
***************************************************************/
#define AcceRatio   4096.0f
#define GyroRatio   16.4f
#define ACC_FILTER_NUM 5		// 加速度计滤波深度
#define GYRO_FILTER_NUM 5		// 陀螺仪滤波深度

int32 ACC_X_BUF[ACC_FILTER_NUM], ACC_Y_BUF[ACC_FILTER_NUM], ACC_Z_BUF[ACC_FILTER_NUM];	// 滤波缓存数组
int32 GYRO_X_BUF[GYRO_FILTER_NUM], GYRO_Y_BUF[GYRO_FILTER_NUM], GYRO_Z_BUF[GYRO_FILTER_NUM];


void Data_Filter(void)	// 数据滤波
{
	int i;
	int32 temp1 = 0, temp2 = 0, temp3 = 0, temp4 = 0, temp5 = 0, temp6 = 0;
	
	ACC_X_BUF[0] = aacx;	// 更新滑动窗口数组
	ACC_Y_BUF[0] =aacy;
	ACC_Z_BUF[0] = aacz;
	GYRO_X_BUF[0] =gyrox;
	GYRO_Y_BUF[0] =gyroy;
	GYRO_Z_BUF[0] =gyroz;
	
	for(i=0;i<ACC_FILTER_NUM;i++)
	{
		temp1 += ACC_X_BUF[i];
		temp2 += ACC_Y_BUF[i];
		temp3 += ACC_Z_BUF[i];
		
	}
	for(i=0;i<GYRO_FILTER_NUM;i++)
	{
		temp4 += GYRO_X_BUF[i];
		temp5 += GYRO_Y_BUF[i];
		temp6 += GYRO_Z_BUF[i];
	}
	
	MPU_Treated.accdata.x = temp1 / ACC_FILTER_NUM / AcceRatio;
	MPU_Treated.accdata.y = temp2 / ACC_FILTER_NUM / AcceRatio;
	MPU_Treated.accdata.z = temp3 / ACC_FILTER_NUM / AcceRatio;
	MPU_Treated.gyro.x = temp4 / GYRO_FILTER_NUM / GyroRatio;
	MPU_Treated.gyro.y = temp5 / GYRO_FILTER_NUM / GyroRatio;
	MPU_Treated.gyro.z = temp6 / GYRO_FILTER_NUM / GyroRatio;
	
	for(i = 0; i < ACC_FILTER_NUM - 1; i++)
	{
		ACC_X_BUF[ACC_FILTER_NUM-1-i] = ACC_X_BUF[ACC_FILTER_NUM-2-i];
		ACC_Y_BUF[ACC_FILTER_NUM-1-i] = ACC_Y_BUF[ACC_FILTER_NUM-2-i];
		ACC_Z_BUF[ACC_FILTER_NUM-1-i] = ACC_Z_BUF[ACC_FILTER_NUM-2-i];
		
	}
	for(i = 0; i < GYRO_FILTER_NUM - 1; i++)
	{
		GYRO_X_BUF[GYRO_FILTER_NUM-1-i] = GYRO_X_BUF[GYRO_FILTER_NUM-2-i];
		GYRO_Y_BUF[GYRO_FILTER_NUM-1-i] = GYRO_Y_BUF[GYRO_FILTER_NUM-2-i];
		GYRO_Z_BUF[GYRO_FILTER_NUM-1-i] = GYRO_Z_BUF[GYRO_FILTER_NUM-2-i];
	}
}



#define acc_ratio 4.0f //加速度计比例????

#define gyro_ratio 7.2f //陀螺仪比例????

#define dt 0.005f  //采样周期????


//----------------------------------------------------------------????

//??@brief??????一阶互补滤波????


//----------------------------------------------------------------????

float angle_calc(int16 angle_m, int16 gyro_m)
{

float temp_angle;

float gyro_now;

float error_angle;


static float last_angle;

static uint8 first_angle;


if(!first_angle)//判断是否为第一次运行本函数

{

//如果是第一次运行，则将上次角度值设置为与加速度值一致

first_angle = 1;

last_angle = angle_m;

}

gyro_now = gyro_m * gyro_ratio;


//根据测量到的加速度值转换为角度之后与上次的角度值求偏差

error_angle = (angle_m-last_angle)*acc_ratio;


//根据偏差与陀螺仪测量得到的角度值计算当前角度值

temp_angle = last_angle + (error_angle + gyro_now)*dt;

//保存当前角度值

last_angle = temp_angle;

return temp_angle;

}


/***************************************************************
@Fucation ： 非矩阵卡尔曼滤波，这些参数不用改
@Author ： bc
@Data ： 2018/2/1
@Note ： 
***************************************************************/
#define Peried 1/1000.0f		//卡尔曼积分周期
#define Q 6.0f			//过程噪声2.0		越小积分越慢，跟踪加速度计越慢越平滑
#define R 1000.0f		//测量噪声5000.0	越小跟踪加速度计越快
float KalmanGain = 1.0f;	//卡尔曼增益

void KalmanFilter(float ACC_Angle,float Gyro_y)
{
	//卡尔曼滤波局部参量
    static float Priori_Estimation = 0;//先验估计
    static float Posterior_Estimation = 0;//后验估计
    static float Priori_Convariance = 0;//先验方差
    static float Posterior_Convariance = 0;//后验方差
		
	//卡尔曼滤波
    //1.时间更新(预测) : X(k|k-1) = A(k,k-1)*X(k-1|k-1) + B(k)*u(k) 
    Priori_Estimation = Posterior_Estimation - Gyro_y * Peried;		//先验估计，积分获得角度
	if(Priori_Estimation != Priori_Estimation)
	{
		Priori_Estimation = 0;
	}
	
    //2.更新先验协方差  : P(k|k-1) = A(k,k-1)*P(k-1|k-1)*A(k,k-1)'+Q(k) 
    Priori_Convariance = (float)sqrt( Posterior_Convariance * Posterior_Convariance + Q * Q );
	if(Priori_Convariance != Priori_Convariance)
	{
		Priori_Convariance = 0;
	}
	
    //  卡尔曼后验估计：测量更新  
    // 1.计算卡尔曼增益  : K(k) = P(k|k-1)*H(k)' / (H(k)*P(k|k-1)*H(k)' + R(k)) /
    KalmanGain = (float)sqrt( Priori_Convariance * Priori_Convariance / ( Priori_Convariance * Priori_Convariance + R * R ) );
	if(KalmanGain != KalmanGain)
	{
		KalmanGain = 1;
	}
	
    //2.测量更新(校正): X(k|k) = X(k|k-1)+K(k)*(Z(k)-H(k)*X(k|k-1)) 
    Posterior_Estimation  = Priori_Estimation + KalmanGain * (ACC_Angle - Priori_Estimation );
	if(Posterior_Estimation != Posterior_Estimation)
	{
		Posterior_Estimation = 0;
	}
	
    // 3.更新后验协方差  : P(k|k) =（I-K(k)*H(k)）*P(k|k-1) 
    Posterior_Convariance = (float)sqrt(( 1 - KalmanGain ) * Priori_Convariance * Priori_Convariance );
	if(Posterior_Convariance != Posterior_Convariance)
	{
		Posterior_Convariance = 0;
	}
	
    //得到最终角度 
    Attitude_Angel_P = Posterior_Estimation;
	
	if(Attitude_Angel_P != Attitude_Angel_P)
	{
		Attitude_Angel_P = 1;
	}
}
/*
 * 函数名：Get_Attitude
 * 描述  ：姿态解算
 * 输入  ：无
 * 输出  ：无
 * 调用  ：外部调用
 */
void Get_Attitude(void)	// 姿态解算
{
      
//	Attitude_Angel_P= angle_calc(MPU_Treated.accdata.y ,MPU_Treated.gyro.x); 
//       Attitude_Angel_P= angle_calc(MPU_Treated.accdata.y ,MPU_Treated.gyro.x); 
        KalmanFilter(MPU_Treated.accdata.x*90 ,MPU_Treated.gyro.y);
        
}

/***** user 移植MPU四元数算法********/




























