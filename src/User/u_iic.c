#include "u_iic.h"

/******************************************************************************
*函  数：void delay_us(void)
*功　能：IIC延时
*参  数：无
*返回值：无
*备  注: 移植时只需要将LPTMR_delay_us()换成自己的延时即可
*******************************************************************************/	
void delay_us(uint8_t us)
{
  LPTMR_delay_us(us);
//    u16 i;
//    u8 j;
//    for(j=0; j<us; j++)
//    {
//        for(i = 1; i < 15000; i++)      //不可太小
//        {
//            asm("nop");
//        }
//    }
}

/******************************************************************************
*函  数：void IIC_Init(void)
*功　能：IIC初始化
*参  数：无
*返回值：无
*备  注：无
*******************************************************************************/	
void IIC_Init(void)
{			
    GPIO_Init (SDA_PORT, SDA_INDEX, GPO,0);//GPIO_Init(PTD,8,GPO,1);
    GPIO_Init (SCL_PORT, SCL_INDEX, GPO,0);//GPIO_Init(PTD,9,GPO,1);
	
	IIC_SCL=1;
	IIC_SDA=1;
}
/******************************************************************************
*函  数：void IIC_Start(void)
*功　能：产生IIC起始信号
*参  数：无
*返回值：无
*备  注：无
*******************************************************************************/	
void IIC_Start(void)
{
	SDA_OUT(); //sda线输出 
	IIC_SDA=1;	
	IIC_SCL=1;
	delay_us(4);
 	IIC_SDA=0; //START:when CLK is high,DATA change form high to low 
	delay_us(4);
	IIC_SCL=0; //钳住I2C总线，准备发送或接收数据 
}

/******************************************************************************
*函  数：void IIC_Stop(void)
*功　能：产生IIC停止信号
*参  数：无
*返回值：无
*备  注：无
*******************************************************************************/	  
void IIC_Stop(void)
{
	SDA_OUT(); //sda线输出
	IIC_SCL=0;
	IIC_SDA=0; //STOP:when CLK is high DATA change form low to high
  delay_us(4);
	IIC_SCL=1; 
	IIC_SDA=1; //发送I2C总线结束信号
  delay_us(4);							   	
}

/******************************************************************************
*函  数: uint8_t IIC_WaitAck(void)
*功　能: 等待应答信号到来 （有效应答：从机第9个 SCL=0 时 SDA 被从机拉低,
                            并且 SCL = 1时 SDA依然为低）
*参  数：无
*返回值：1，接收应答失败
         0，接收应答成功
*备  注：从机给主机的应答
*******************************************************************************/
uint8_t IIC_WaitAck(void)
{
	uint8_t ucErrTime=0;
	SDA_IN(); //SDA设置为输入  （从机给一个低电平做为应答） 
	IIC_SDA=1;delay_us(1);	   
	IIC_SCL=1;delay_us(1);;	 
	while(READ_SDA)
	{
		ucErrTime++;
		if(ucErrTime>250)
		{
			IIC_Stop();
			return 1;
		}
	}
	IIC_SCL=0; //时钟输出0 	   
	return 0;  
} 

/******************************************************************************
*函  数: void IIC_Ack(void)
*功　能: 产生ACK应答 （主机接收完一个字节数据后，主机产生的ACK通知从机一个
                       字节数据已正确接收）
*参  数：无
*返回值：无
*备  注：主机给从机的应答
*******************************************************************************/

void IIC_Ack(void)
{
	IIC_SCL=0;
	SDA_OUT();
	IIC_SDA=0;
	delay_us(1);
	IIC_SCL=1;
	delay_us(2);
	IIC_SCL=0;
}

/******************************************************************************
*函  数: void IIC_NAck(void)
*功　能: 产生NACK应答 （主机接收完最后一个字节数据后，主机产生的NACK通知从机
                        发送结束，释放SDA,以便主机产生停止信号）
*参  数：无
*返回值：无
*备  注：主机给从机的应答
*******************************************************************************/
void IIC_NAck(void)
{
	IIC_SCL=0;
	SDA_OUT();
	IIC_SDA=1;
	delay_us(1);
	IIC_SCL=1;
	delay_us(1);
	IIC_SCL=0;
}					 				     

/******************************************************************************
*函  数：void IIC_SendByte(uint8_t txd)
*功  能：IIC发送一个字节
*参  数：data 要写的数据
*返回值：无
*备  注：主机往从机发
*******************************************************************************/		  
void IIC_SendByte(uint8_t data)
{                        
    uint8_t t;   
	  SDA_OUT(); 	    
    IIC_SCL=0; //拉低时钟开始数据传输
    for(t=0;t<8;t++)
    {              
      IIC_SDA=(data&0x80)>>7;
      data<<=1;
			delay_us(1);			
		  IIC_SCL=1;
		  delay_us(1);
			IIC_SCL=0;	
		  delay_us(1);
    }	 
} 	 
   
/******************************************************************************
*函  数：uint8_t IIC_ReadByte(uint8_t ack)
*功  能：IIC读取一个字节
*参  数：ack=1 时，主机数据还没接收完 ack=0 时主机数据已全部接收完成
*返回值：无
*备  注：从机往主机发
*******************************************************************************/	
uint8_t IIC_ReadByte(uint8_t ack)
{
	uint8_t i,receive=0;
	SDA_IN(); //SDA设置为输入模式 等待接收从机返回数据
  for(i=0;i<8;i++ )
	{
     IIC_SCL=0; 
     delay_us(1);
		 IIC_SCL=1;
     receive<<=1;
     if(READ_SDA)receive++; //从机发送的电平
	   delay_us(1); 
   }					 
    if(ack)
        IIC_Ack(); //发送ACK 
    else
        IIC_NAck(); //发送nACK  
    return receive;
}

uint8_t IIC_ReadMultByteFromSlave(uint8_t dev, uint8_t reg, uint8_t length, uint8_t *data)
{
    uint8_t i;
    IIC_Start(); IIC_SendByte(dev);
    if (IIC_WaitAck()) goto failed;
    IIC_SendByte(reg);
    if (IIC_WaitAck()) goto failed;
    IIC_Start(); IIC_SendByte(dev + 1);
    if (IIC_WaitAck()) goto failed;
    for (i = 0; i < length; i++) data[i] = IIC_ReadByte(i + 1 < length);
    IIC_Stop(); return 0;
failed:
    IIC_Stop(); return 1;
}
uint8_t IIC_ReadByteFromSlave(uint8_t dev, uint8_t reg, uint8_t *data)
{ return IIC_ReadMultByteFromSlave(dev, reg, 1, data); }
uint8_t IIC_WriteMultByteToSlave(uint8_t dev, uint8_t reg, uint8_t length, uint8_t *data)
{
    uint8_t i;
    IIC_Start(); IIC_SendByte(dev);
    if (IIC_WaitAck()) goto failed;
    IIC_SendByte(reg);
    if (IIC_WaitAck()) goto failed;
    for (i = 0; i < length; i++) {
        IIC_SendByte(data[i]);
        if (IIC_WaitAck()) goto failed;
    }
    IIC_Stop(); return 0;
failed:
    IIC_Stop(); return 1;
}
uint8_t IIC_WriteByteToSlave(uint8_t dev, uint8_t reg, uint8_t value)
{ return IIC_WriteMultByteToSlave(dev, reg, 1, &value); }
