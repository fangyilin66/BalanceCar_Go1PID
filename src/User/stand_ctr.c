
#include "stand_ctr.h"
float acc=2000;
float gro=0;
float gro_dc=0;
float angle;//拟合后的角度值
float angle_access;

//直立参数设置
const float AngleOut_CONTROL_SQ=0;
float angle_control_out=0;


extern uint16 acc_init;     //加速度计
extern float gro_init;    //陀螺仪
extern uint16 gro_init_dc;//陀螺仪转向

short aacx,aacy,aacz;	        //加速度传感器原始数据
short gyrox,gyroy,gyroz;        //陀螺仪原始数据 


uint16 acc_init;     //加速度计
float gro_init;    //陀螺仪
uint16 gro_init_dc;//陀螺仪转向





 #define M_PI_F 3.141592653589793f
/***********************************************************
@函数名：Set_Cutoff_Frequency
@入口参数：float sample_frequent, float cutoff_frequent,
Butter_Parameter *LPF
@出口参数：无
功能描述：巴特沃斯低通滤波器初始化
@作者：无名小哥
@日期：2019年01月27日
*************************************************************/
void Set_Cutoff_Frequency(float sample_frequent, float cutoff_frequent,Butter_Parameter *LPF)
{
  float fr = sample_frequent / cutoff_frequent;
  float ohm = tanf(M_PI_F / fr);
  float c = 1.0f + 2.0f * cosf(M_PI_F / 4.0f) * ohm + ohm * ohm;
  if (cutoff_frequent <= 0.0f) {
    // no filtering
    return;
  }
  LPF->b[0] = ohm * ohm / c;
  LPF->b[1] = 2.0f * LPF->b[0];
  LPF->b[2] = LPF->b[0];
  LPF->a[0]=1.0f;
  LPF->a[1] = 2.0f * (ohm * ohm - 1.0f) / c;
  LPF->a[2] = (1.0f - 2.0f * cosf(M_PI_F / 4.0f) * ohm + ohm * ohm) / c;
}

/*************************************************
函数名:	float LPButterworth(float curr_input,Butter_BufferData *Buffer,Butter_Parameter *Parameter)
说明:	加速度计低通滤波器
入口:	float curr_input 当前输入加速度计,滤波器参数，滤波器缓存
出口:	无
备注:	2阶Butterworth低通滤波器
*************************************************/
float LPButterworth(float curr_input,Butter_BufferData *Buffer,Butter_Parameter *Parameter)
{
  /* 加速度计Butterworth滤波 */
  /* 获取最新x(n) */
  Buffer->Input_Butter[2]=curr_input;
  /* Butterworth滤波 */
  Buffer->Output_Butter[2]=
    Parameter->b[0] * Buffer->Input_Butter[2]
      +Parameter->b[1] * Buffer->Input_Butter[1]
        +Parameter->b[2] * Buffer->Input_Butter[0]
          -Parameter->a[1] * Buffer->Output_Butter[1]
            -Parameter->a[2] * Buffer->Output_Butter[0];
  /* x(n) 序列保存 */
  Buffer->Input_Butter[0]=Buffer->Input_Butter[1];
  Buffer->Input_Butter[1]=Buffer->Input_Butter[2];
  /* y(n) 序列保存 */
  Buffer->Output_Butter[0]=Buffer->Output_Butter[1];
  Buffer->Output_Butter[1]=Buffer->Output_Butter[2];
  return Buffer->Output_Butter[2];
}


void MPU6050_Read_Data(vector3f *gyro,vector3f *accel)//读取MPU6050数据
{
  
   MPU_Get_Raw_data(&aacx,&aacy,&aacz,&gyrox,&gyroy,&gyroz);
  
  accel->x=aacx;
  accel->y=aacy;
  accel->z=aacz;
	
  gyro->x=gyrox;
  gyro->y=gyroy;
  gyro->z=gyroz;
  
}

Sensor WP_Sensor;
Vector3f gyro_offset;
Vector3f gyro,accel;
Vector3f gyro_filter,accel_filter,gyro_filter_bug;
Vector3f gyro_bpf_filter,accel_bpf_filter,accel_bpf_filter_bug;
Vector3f ins_accel_filter;
Vector3f mag_filter;

Butter_BufferData ins_accel_filter_buf[3],gyro_filter_buf_bug[3],gyro_filter_buf[3],accel_filter_buf[3],accel_cal_filter_buf[3],accel_for_cal_filter_buf[3];
Butter_BufferData gyro_bpf_filter_buf[3],accel_bpf_filter_buf[3],accel_bpf_filter_buf_bug[3];
float Accel_For_Cal[3]={0};
float Gyro_Length=0;//陀螺仪模长

Butter_Parameter Bandstop_Filter_Parameter_30_98={
  //200hz---30hz-98hz  采样-阻带
  1,   0.627040f,  -0.290527f,
  0.354737f,   0.627040f,    0.354737f
};
Butter_Parameter Bandstop_Filter_Parameter_30_94={
  //200hz---30hz-94hz  采样-阻带
  1,   0.5334540355829,  -0.2235264828971,
  0.3882367585514,   0.5334540355829,   0.3882367585514
};
Butter_Parameter Ins_Accel_Parameter;
Butter_Parameter Accel_Parameter;
Butter_Parameter Gyro_Parameter;
Butter_Parameter Calibrate_Parameter;

#define Imu_Sampling_Freq  200
void LPButterworth_Set_Cutoff_Frequency()
{
  Set_Cutoff_Frequency(Imu_Sampling_Freq, 50,&Gyro_Parameter);//姿态角速度反馈滤波参数  50
  Set_Cutoff_Frequency(Imu_Sampling_Freq, 30,&Accel_Parameter);//姿态解算加计修正滤波值 30
  Set_Cutoff_Frequency(Imu_Sampling_Freq, 2,&Calibrate_Parameter);//传感器校准加计滤波值
  Set_Cutoff_Frequency(Imu_Sampling_Freq, 60,&Ins_Accel_Parameter);//INS加计滤波值
}
Butter_Parameter Ins_Accel_Parameter;
Butter_Parameter Accel_Parameter;
Butter_Parameter Gyro_Parameter;
Butter_Parameter Calibrate_Parameter;

#define AcceMax_1G      2048
#define GRAVITY_MSS     9.80665f
#define ACCEL_TO_1G     GRAVITY_MSS/AcceMax_1G
#define One_G_TO_Accel  AcceMax_1G/GRAVITY_MSS

void Sensor_Update(void)
{
  //传感器数据0.5~0.8ms采集完毕
  MPU6050_Read_Data(&WP_Sensor.gyro_raw,&WP_Sensor.accel_raw);	
  WP_Sensor.imu_updtate_flag=1;
  
  //陀螺仪取静态值
 //	if(Gyro_Safety_Calibration_Flag==0)  
 //		Gyro_Safety_Calibration_Flag=Gyro_Calibration_Check(&WP_Sensor.gyro_raw);

 
  //得到校准后的角速度、加速度、磁力计数据
  gyro.x=WP_Sensor.gyro_raw.x-gyro_offset.x;
  gyro.y=WP_Sensor.gyro_raw.y-gyro_offset.y;
  gyro.z=WP_Sensor.gyro_raw.z-gyro_offset.z;
  
 
  accel.x=WP_Sensor.accel_raw.x ;
  accel.y=WP_Sensor.accel_raw.y ;
  accel.z=WP_Sensor.accel_raw.z ;
  
  
    //原始数据滤波处理	
  
  gyro_bpf_filter.x=LPButterworth(gyro.x,&gyro_bpf_filter_buf[0],&Bandstop_Filter_Parameter_30_98);
  gyro_bpf_filter.y=LPButterworth(gyro.y,&gyro_bpf_filter_buf[1],&Bandstop_Filter_Parameter_30_98);
  gyro_bpf_filter.z=LPButterworth(gyro.z,&gyro_bpf_filter_buf[2],&Bandstop_Filter_Parameter_30_98);
  
  
  gyro_filter_bug.x=LPButterworth(gyro.x,&gyro_filter_buf[0],&Bandstop_Filter_Parameter_30_98);
  gyro_filter_bug.y=LPButterworth(gyro.y,&gyro_filter_buf[1],&Bandstop_Filter_Parameter_30_98);
  gyro_filter_bug.z=LPButterworth(gyro.z,&gyro_filter_buf[2],&Bandstop_Filter_Parameter_30_98);
  
  gyro_filter.x=LPButterworth(gyro_filter_bug.x,&gyro_filter_buf_bug[0],&Gyro_Parameter);
  gyro_filter.y=LPButterworth(gyro_filter_bug.y,&gyro_filter_buf_bug[1],&Gyro_Parameter);
  gyro_filter.z=LPButterworth(gyro_filter_bug.z,&gyro_filter_buf_bug[2],&Gyro_Parameter);	
  
  accel_filter.x=LPButterworth(accel.x,&accel_filter_buf[0],&Accel_Parameter);
  accel_filter.y=LPButterworth(accel.y,&accel_filter_buf[1],&Accel_Parameter);
  accel_filter.z=LPButterworth(accel.z,&accel_filter_buf[2],&Accel_Parameter);
  
  ins_accel_filter.x=LPButterworth(accel.x,&ins_accel_filter_buf[0],&Ins_Accel_Parameter);
  ins_accel_filter.y=LPButterworth(accel.y,&ins_accel_filter_buf[1],&Ins_Accel_Parameter);
  ins_accel_filter.z=LPButterworth(accel.z,&ins_accel_filter_buf[2],&Ins_Accel_Parameter);
  
  Accel_For_Cal[0]=LPButterworth(WP_Sensor.accel_raw.x,&accel_for_cal_filter_buf[0],&Calibrate_Parameter);
  Accel_For_Cal[1]=LPButterworth(WP_Sensor.accel_raw.y,&accel_for_cal_filter_buf[1],&Calibrate_Parameter);
  Accel_For_Cal[2]=LPButterworth(WP_Sensor.accel_raw.z,&accel_for_cal_filter_buf[2],&Calibrate_Parameter);	
  
  WP_Sensor.acce_filter[0]=LPButterworth(WP_Sensor.accel_raw.x,&accel_cal_filter_buf[0],&Calibrate_Parameter);
  WP_Sensor.acce_filter[1]=LPButterworth(WP_Sensor.accel_raw.y,&accel_cal_filter_buf[1],&Calibrate_Parameter);
  WP_Sensor.acce_filter[2]=LPButterworth(WP_Sensor.accel_raw.z,&accel_cal_filter_buf[2],&Calibrate_Parameter);
  

}


float invSqrt(float x)
{
  float halfx = 0.5f * x;
  float y = x;
  long i = *(long*)&y;  
  i = 0x5f3759df - (i>>1);
  y = *(float*)&i;
  y = y * (1.5f - (halfx * y * y));
  return y;
}

// constrain a value
float constrain_float(float amt, float low, float high) 
{
  // the check for NaN as a float prevents propogation of
  // floating point errors through any function that uses
  // constrain_float(). The normal float semantics already handle -Inf
  // and +Inf
  if (isnan(amt)) {
    return (low+high)*0.5f;
  }
  return ((amt)<(low)?(low):((amt)>(high)?(high):(amt)));
}

#define WP_Duty_Freq  200
#define WP_Duty_Dt  (1.0f/WP_Duty_Freq)
#define GYRO_CALIBRATION_COFF 0.030488f   //1000	
#define PI M_PI_F
#define DEG2RAD (PI / 180.0f)
#define RAD2DEG (180.0f / PI)

volatile float IMU_Dt=0.0f;
float gx_delta=0,gy_delta=0,gz_delta=0;
float q0=1.0f,q1=0,q2=0,q3=0;
float kp=0;
 float beta=0.0075f;//0.01

 float euler_roll_init,euler_pitch_init,euler_yaw_init;
 float q0_init, q1_init, q2_init, q3_init;
 float Pitch_Observation,Roll_Observation,Yaw_Observation;//俯仰观测角、横滚观测角、偏航观测角
 
 /****************** 根据初始化欧拉角初始化四元数 *****************************/
void Quaternion_Init()
{
  
  float ACCE_X_TEMP,ACCE_Y_TEMP,ACCE_Z_TEMP;
  
  Sensor_Update();
  
  ACCE_X_TEMP=accel.x;
  ACCE_Y_TEMP=accel.y;
  ACCE_Z_TEMP=accel.z;
  
  Roll_Observation=-57.3*atan(ACCE_X_TEMP*invSqrt(ACCE_Y_TEMP*ACCE_Y_TEMP+ACCE_Z_TEMP*ACCE_Z_TEMP));//横滚角
  Pitch_Observation=57.3*atan(ACCE_Y_TEMP*invSqrt(ACCE_X_TEMP*ACCE_X_TEMP+ACCE_Z_TEMP*ACCE_Z_TEMP));//俯仰角
  
  Yaw_Observation =0;
  
  euler_pitch_init=Roll_Observation*DEG2RAD; //初始化欧拉翻滚角
  euler_roll_init=Pitch_Observation*DEG2RAD; //初始化欧拉俯仰角
  euler_yaw_init  =Yaw_Observation*DEG2RAD ;
  
  q0_init = cos(euler_yaw_init/2)*cos(euler_pitch_init/2)*cos(euler_roll_init/2)
    +sin(euler_yaw_init/2)*sin(euler_pitch_init/2)*sin(euler_roll_init/2);
  q1_init = cos(euler_yaw_init/2)*cos(euler_pitch_init/2)*sin(euler_roll_init/2)
    -sin(euler_yaw_init/2)*sin(euler_pitch_init/2)*cos(euler_roll_init/2);
  q2_init = cos(euler_yaw_init/2)*sin(euler_pitch_init/2)*cos(euler_roll_init/2)
    +sin(euler_yaw_init/2)*cos(euler_pitch_init/2)*sin(euler_roll_init/2);
  q3_init = sin(euler_yaw_init/2)*cos(euler_pitch_init/2)*cos(euler_roll_init/2)
    -cos(euler_yaw_init/2)*sin(euler_pitch_init/2)*sin(euler_roll_init/2);
}

void WP_Quad_Init(void)//初始四元数初始化
{
  Quaternion_Init();
  q0=q0_init;
  q1=q1_init;
  q2=q2_init;
  q3=q3_init;
}

void Madgwick_AHRS_Update_IMU(float gx, float gy, float gz, 
                              float ax, float ay, float az,
                              float mx, float my, float mz,
                              float gyro_mold) 
{
  float recipNorm;
  float s0, s1, s2, s3;
  float qDot1, qDot2, qDot3, qDot4;
  float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2 ,_8q1, _8q2;
  float q0q0, q0q1, q0q2, q0q3, q1q1, q1q2, q1q3, q2q2, q2q3, q3q3;  
  float hx, hy, bx, bz;
  float halfwx, halfwy, halfwz;
  float halfex, halfey, halfez;
  float beta_temp=0;
  
  mx=1;
  my=1;
  mz=1;
  gx=0;
  gy=0;
  gz=0;
  
 // Test_Period(&Imu_Delta);
 // IMU_Dt=(float)(Imu_Delta.Time_Delta/1000.0f);
 // if(IMU_Dt>2*WP_Duty_Dt||IMU_Dt<WP_Duty_Dt||isnan(IMU_Dt)!=0)   IMU_Dt=WP_Duty_Dt;
  IMU_Dt=WP_Duty_Dt;
  
  gx*=GYRO_CALIBRATION_COFF;
  gy*=GYRO_CALIBRATION_COFF;
  gz*=GYRO_CALIBRATION_COFF;
  //{-sinθ          cosθsin Φ                          cosθcosΦ                   }
  //Yaw_Gyro_Earth_Frame=-Sin_Roll*gx+ Cos_Roll*Sin_Pitch *gy+ Cos_Pitch * Cos_Roll *gz;
  
  gx+=gx_delta;
  gy+=gy_delta;
  gz+=gz_delta;
  
  // Rate of change of quaternion from gyroscope
  qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz)*DEG2RAD;
  qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy)*DEG2RAD;
  qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx)*DEG2RAD;
  qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx)*DEG2RAD;
  
  // Compute feedback only if accelerometer measurement valid (avoids NaN in accelerometer normalisation)
  if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) 
  {   
    // Normalise accelerometer measurement
    recipNorm = invSqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;     
    // Normalise magnetometer measurement
    recipNorm = invSqrt(mx * mx + my * my + mz * mz);
    mx *= recipNorm;
    my *= recipNorm;
    mz *= recipNorm;		
    
    // Auxiliary variables to avoid repeated arithmetic
    _2q0 = 2.0f * q0;
    _2q1 = 2.0f * q1;
    _2q2 = 2.0f * q2;
    _2q3 = 2.0f * q3;
    _4q0 = 4.0f * q0;
    _4q1 = 4.0f * q1;
    _4q2 = 4.0f * q2;
    _8q1 = 8.0f * q1;
    _8q2 = 8.0f * q2;
    q0q0 = q0 * q0;
    q0q1 = q0 * q1;
    q0q2 = q0 * q2;
    q0q3 = q0 * q3;
    q1q1 = q1 * q1;
    q1q2 = q1 * q2;
    q1q3 = q1 * q3;
    q2q2 = q2 * q2;
    q2q3 = q2 * q3;
    q3q3 = q3 * q3;   
    
    // Reference direction of Earth's magnetic field
    hx = 2.0f * (mx * (0.5f - q2q2 - q3q3) + my * (q1q2 - q0q3) + mz * (q1q3 + q0q2));
    hy = 2.0f * (mx * (q1q2 + q0q3) + my * (0.5f - q1q1 - q3q3) + mz * (q2q3 - q0q1));
    bx = sqrt(hx * hx + hy * hy);
    bz = 2.0f * (mx * (q1q3 - q0q2) + my * (q2q3 + q0q1) + mz * (0.5f - q1q1 - q2q2));
    
    halfwx = bx * (0.5f - q2q2 - q3q3) + bz * (q1q3 - q0q2);
    halfwy = bx * (q1q2 - q0q3) + bz * (q0q1 + q2q3);
    halfwz = bx * (q0q2 + q1q3) + bz * (0.5f - q1q1 - q2q2); 
    // Error is sum of cross product between estimated direction and measured direction of field vectors
    halfex = (my * halfwz - mz * halfwy);
    halfey = (mz * halfwx - mx * halfwz);
    halfez = (mx * halfwy - my * halfwx);
    
    gx_delta=kp*halfex;
    gy_delta=kp*halfey;
    gz_delta=kp*halfez;
    
    // Gradient decent algorithm corrective step
    s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;
    recipNorm = invSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3); // normalise step magnitude
    s0 *= recipNorm;
    s1 *= recipNorm;
    s2 *= recipNorm;
    s3 *= recipNorm;
    
    beta_temp=beta+0.025f*IMU_Dt*constrain_float(gyro_mold,0,500);
    beta_temp=constrain_float(beta_temp,beta,0.06f);
    
    // Apply feedback step
    qDot1 -= beta_temp * s0;
    qDot2 -= beta_temp * s1;
    qDot3 -= beta_temp * s2;
    qDot4 -= beta_temp * s3;
  }
  
  // Integrate rate of change of quaternion to yield quaternion
  q0 += qDot1 * IMU_Dt;
  q1 += qDot2 * IMU_Dt;
  q2 += qDot3 * IMU_Dt;
  q3 += qDot4 * IMU_Dt;
  
  // Normalise quaternion
  recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 *= recipNorm;
  q1 *= recipNorm;
  q2 *= recipNorm;
  q3 *= recipNorm;
}

 float Pitch,Roll,Yaw;//俯仰角、横滚角、偏航角
 float Yaw_Gyro=0,Pitch_Gyro=0,Roll_Gyro=0;//俯仰角速度、横滚角速度、偏航角速度

void Get_Status_Feedback(void)
{

  float ACCE_X_TEMP,ACCE_Y_TEMP,ACCE_Z_TEMP;
  
  Sensor_Update();
  
  ACCE_X_TEMP=accel.x;
  ACCE_Y_TEMP=accel.y;
  ACCE_Z_TEMP=accel.z;
  Roll_Observation=-57.3*atan(ACCE_X_TEMP*invSqrt(ACCE_Y_TEMP*ACCE_Y_TEMP+ACCE_Z_TEMP*ACCE_Z_TEMP));//横滚角
  Pitch_Observation=57.3*atan(ACCE_Y_TEMP*invSqrt(ACCE_X_TEMP*ACCE_X_TEMP+ACCE_Z_TEMP*ACCE_Z_TEMP));//俯仰角
  Yaw_Observation =0;
  
  //计算三轴角速度，用于姿态内环控制
  Pitch_Gyro=gyro_filter.x*GYRO_CALIBRATION_COFF;
  Roll_Gyro=gyro_filter.y*GYRO_CALIBRATION_COFF;
  Yaw_Gyro=gyro_filter.z*GYRO_CALIBRATION_COFF;
  Gyro_Length=sqrt(Yaw_Gyro*Yaw_Gyro+Pitch_Gyro*Pitch_Gyro+Roll_Gyro*Roll_Gyro);//单位deg/s
  
  
  Madgwick_AHRS_Update_IMU(gyro_filter.x,gyro_filter.y,gyro_filter.z ,accel_filter.x,accel_filter.y,accel_filter.z ,mag_filter.x,mag_filter.y,mag_filter.z ,Gyro_Length);	
  
  Pitch= atan2(2.0f * q2 * q3 + 2.0f * q0 * q1, -2.0f *q1 *q1 - 2.0f * q2* q2 + 1.0f) * RAD2DEG;		// Pitch
  Roll= asin(2.0f * q0* q2-2.0f * q1 * q3) * RAD2DEG;		
  Yaw = atan2(2.0f * q1 * q2 + 2.0f * q0 * q3, -2.0f * q3 *q3 - 2.0f * q2 * q2 + 1.0f) * RAD2DEG;		// Yaw

}

/*******************************************************************************
 * Function Name: void ad_data_calculate(void)
 * Input Param  : 无
 * Output Param : 无
 * Description  : AD采集和参数处理
 * Author Data  : 2015/5/27  by momo 
 ******************************************************************************/

int ADD_gyrox=0;
int ADD_gyroy=0;
int ADD_gyroz=0;

void time1_delay_ms(u32 ms)
{
  u16 i;
  while(ms--)
  {
    for(i=0;i<1200;i++)
    asm("NOP");
  }
}

void ad_data_calculate(void)
{    
     uint16 ad_acc;
     uint16 ad_gro; 
     uint16 ad_gro_dc;
     //零点采集
     static uint8 init_flag=0;
     float ACCE_X_TEMP,ACCE_Y_TEMP,ACCE_Z_TEMP;
     
     if(!init_flag)
     {
         init_flag=2;
         for(int a=0;a<100;a++)
         {
            //acc_init=ADC_Ave(ADC0,ADC0_SE12,ADC_10bit,5);
            //gro_init=ADC_Ave(ADC1,ADC1_SE8,ADC_10bit,5); 
            // gro_init_dc=ADC_Ave(ADC1,ADC1_SE9,ADC_10bit,5);
            MPU_Get_Raw_data(&aacx,&aacy,&aacz,&gyrox,&gyroy,&gyroz);
            ADD_gyrox +=gyrox;
            ADD_gyroy +=gyroy;
            ADD_gyroz +=gyroz;
            
            gro_init    += gyrox/1.0;
            gro_init_dc += gyroz/1.0;
            time1_delay_ms(1);
         }
         gro_init=gro_init/100.0;
         gro_init_dc=gro_init_dc/100.0;
         gyro_offset.x=ADD_gyrox/100.0;
         gyro_offset.y=ADD_gyroy/100.0;
         gyro_offset.z=ADD_gyroz/100.0;
     }

     
     
  //传感器数据0.5~0.8ms采集完毕
  MPU6050_Read_Data(&WP_Sensor.gyro_raw,&WP_Sensor.accel_raw);	
  WP_Sensor.imu_updtate_flag=1;
  
  //陀螺仪取静态值
 //	if(Gyro_Safety_Calibration_Flag==0)  
 //		Gyro_Safety_Calibration_Flag=Gyro_Calibration_Check(&WP_Sensor.gyro_raw);

 
  //得到校准后的角速度、加速度、磁力计数据
  gyro.x=WP_Sensor.gyro_raw.x-gyro_offset.x;
  gyro.y=WP_Sensor.gyro_raw.y-gyro_offset.y;
  gyro.z=WP_Sensor.gyro_raw.z-gyro_offset.z;
  
 
  accel.x=WP_Sensor.accel_raw.x ;
  accel.y=WP_Sensor.accel_raw.y ;
  accel.z=WP_Sensor.accel_raw.z ;
  
     
   ACCE_X_TEMP=accel.x;
  ACCE_Y_TEMP=accel.y;
  ACCE_Z_TEMP=accel.z;
  
  Roll_Observation=-57.3*atan(ACCE_X_TEMP*invSqrt(ACCE_Y_TEMP*ACCE_Y_TEMP+ACCE_Z_TEMP*ACCE_Z_TEMP));//横滚角
  Pitch_Observation=57.3*atan(ACCE_Y_TEMP*invSqrt(ACCE_X_TEMP*ACCE_X_TEMP+ACCE_Z_TEMP*ACCE_Z_TEMP));//俯仰角

  Yaw_Observation =0;
  
  euler_pitch_init=Roll_Observation*DEG2RAD; //初始化欧拉翻滚角
  euler_roll_init=Pitch_Observation*DEG2RAD; //初始化欧拉俯仰角
  euler_yaw_init  =Yaw_Observation*DEG2RAD ;
     
  
     //MPU_Get_Raw_data(&aacx,&aacy,&aacz,&gyrox,&gyroy,&gyroz);
     //ad_gro = ADC_Ave(ADC1,ADC1_SE8,ADC_10bit,5); //均值滤波  AD0 PTB0
     //ad_gro_dc = ADC_Ave(ADC1,ADC1_SE9,ADC_10bit,5); //均值滤波  AD1 PTB1
     //ad_acc = ADC_Ave(ADC0,ADC0_SE12,ADC_10bit,5); //均值滤波  AD2 PTB2
     acc_init=2000;
     acc=(aacz - acc_init)/10;
     gro=-(gyrox/1.0- gro_init);
     gro_dc=(ad_gro_dc-gro_init_dc);
     
}

/*******************************************************************************
 * Function Name: void kalman_filter(void)
 * Input Param  : 无
 * Output Param : 无
 * Description  : 卡尔曼滤波
 * Author Data  : 2015/5/27  by momo 
 ******************************************************************************/

void kalman_filter(void)
{
  static float best_x=0,best_P=1.0;
  float temp_x,temp_P,kg;
  const float Q=1;
  const float R=175;
  temp_x= best_x+ gyro.x*0.0004;
  temp_P= sqrt( best_P*best_P+Q*Q );
  kg=(temp_P*temp_P /( temp_P*temp_P + R*R ) );
  best_x = temp_x+kg*( Pitch_Observation-temp_x );
  best_P = sqrt( (1-kg)*temp_P*temp_P );
  angle=best_x;
}




    static int Angle_u[3]={0};
    static int cnt=0;
    int chazhi;
void ANGLE_access(int F_angle)
{
   Angle_u[2]=Angle_u[1];
   Angle_u[1]=Angle_u[0];
   Angle_u[0]=F_angle;
   chazhi=Angle_u[0]-Angle_u[1];
   if((Angle_u[0]-Angle_u[1])>=160)   cnt-=1;
   if((Angle_u[0]-Angle_u[1])<=-160)  cnt+=1;
   angle_access=cnt*360+Angle_u[0];
}


float angle_P=30;
float angle_I=3;
float ADD_angle_I=0;
float ADD_angle_P=0;
float angle_D=0.10;

float Targ_angle=16.0;
 float fValue=0; 
 float addp=20;

//直立PD控制
void AngleControl(void) 
{

 ADD_angle_I += (angle-Targ_angle) * angle_I;
 
 if(ADD_angle_I>200)
   ADD_angle_I=200;
 if(ADD_angle_I<-200)
   ADD_angle_I=-200;
 
 ADD_angle_P=(angle-Targ_angle) * angle_P ;
 

 
   angle_control_out =ADD_angle_P +(gyro.x) * angle_D+ ADD_angle_I;
   
 if(angle_control_out > 500) 
 {
    angle_control_out = 500;
 }
 if(angle_control_out < -500)
 {
    angle_control_out = -500;
 }   
 
  //angle_control_out = 100;
} 
