#include "include.h"


    void Init2100()
{
        I2C_WriteAddr(I2C1,SlaveAddress2100,0x0d,0x02);

        Pause();

        I2C_WriteAddr(I2C1,SlaveAddress2100,CTRL_REG1_2100,0x02);

        Pause();
}

    void Init8700()
{

     //  I2C_WriteAddr(I2C1,SlaveAddress8700,0x0f,0x33);

     //   Pause();

        I2C_WriteAddr(I2C1,SlaveAddress8700,CTRL_REG1_8700,0x05);

        Pause();
}


void IIC_Read(unsigned char slave,unsigned char * p, short * q)
{
  int MUP_Zero=0x0000;

  p[0]  =    I2C_ReadAddr(I2C1,slave,OUT_X_MSB_REG);
  Pause();
  p[1]  =    I2C_ReadAddr(I2C1,slave,OUT_X_LSB_REG);
  Pause();
  p[2]  =    I2C_ReadAddr(I2C1,slave,OUT_Y_MSB_REG);
  Pause();
  p[3]  =    I2C_ReadAddr(I2C1,slave,OUT_Y_LSB_REG);
  Pause();
  p[4]  =    I2C_ReadAddr(I2C1,slave,OUT_Z_MSB_REG);
  Pause();
  p[5]  =    I2C_ReadAddr(I2C1,slave,OUT_Z_LSB_REG);
  Pause();


  q[0] = (((MUP_Zero | p[0])<<8)|p[1]);
  q[1] = (((MUP_Zero | p[2])<<8)|p[3]);
  q[2] = (((MUP_Zero | p[4])<<8)|p[5]);

}

void Angle_collect()
{

}