#ifndef __STAND_CTR_H__
#define __STAND_CTR_H__ 



#include "include.h"










extern float acc;
extern float gro;
extern float gro_dc;
extern float angle;//拟合后的角度值
extern short aacx,aacy,aacz;	        //加速度传感器原始数据
extern short gyrox,gyroy,gyroz;        //陀螺仪原始数据 

extern uint16 acc_init;     //加速度计
extern float gro_init;    //陀螺仪
extern uint16 gro_init_dc;//陀螺仪转向





void ad_data_calculate(void);
void kalman_filter(void);
void AngleControl(void) ;
void ANGLE_access(int F_angle);//角度阈值处理


typedef struct
{
 float Input_Butter[3];
 float Output_Butter[3];
}Butter_BufferData;

typedef struct
{
  float a[3];
  float b[3];
}Butter_Parameter;

typedef struct
{
  float x;
  float y;
  float z;
}Vector3f;
#define vector3f Vector3f

typedef struct
{
  Vector3f gyro_raw;
  Vector3f accel_raw;
  Vector3f mag_raw;
  float baro_temp_raw;
  float baro_pressure_raw;
  float baro_presure_offset;
  float baro_altitude;
  float last_baro_altitude;
  float baro_altitude_div;
  float last_baro_altitude_div;
  float baro_altitude_acc;
  float acce_filter[3];
  uint8_t imu_updtate_flag;
}Sensor;

#endif