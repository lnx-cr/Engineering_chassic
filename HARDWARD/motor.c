#include "motor.h"
#include "arm_math.h"
#include "math.h"
#include <math.h>
#include "dm_motor_drv.h"
#include "dm_motor_ctrl.h"
motor_measure_t motor_chassis[7];
uint8_t DaTA[8];

void get_motor_measure(motor_measure_t *ptr,uint8_t *data)                                    
    {                                                                   
        (ptr)->last_ecd = (ptr)->ecd;                                   
        (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);            
        (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);      
        (ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]);  
        (ptr)->temperate = (data)[6];                                   
			}//电机读取  3508,6020的返回值数据一致,2006无温度
		

//输入为Pitch电机6020的反馈
void CAN1_Motor_Call_Back(Struct_CAN_Rx_Buffer *Rx_Buffer)
{
	uint8_t *Rx_Data = Rx_Buffer->Data;
	switch (Rx_Buffer->Header.StdId)//switch部分的代码可以通用
    {
        case CAN_3508_M1_ID:
        case CAN_3508_M2_ID:
        case CAN_3508_M3_ID:
        case CAN_3508_M4_ID:
        {
					static uint8_t i = 0;
					//get motor id
					i = Rx_Buffer->Header.StdId - CAN_3508_M1_ID;
					get_motor_measure(&motor_chassis[i], Rx_Data);//motor_chassis中ID1-4为3508的数组，5为Pitch中6020的储存数据
            break;
        }
				case 0x115:
				{
					RC_Ctl.rc.ch2=Rx_Data[1]<<8|Rx_Data[0];
					RC_Ctl.rc.ch3=Rx_Data[3]<<8|Rx_Data[2];
					RC_Ctl.rc.ch0=Rx_Data[5]<<8|Rx_Data[4];
					RC_Ctl.rc.s1 =Rx_Data[6]&0x03;
					RC_Ctl.rc.s2 =(Rx_Data[6]>>2)&0x03;
//					DaTA[1]=Rx_Data[1];
//					DaTA[0]=Rx_Data[0];
//					DaTA[2]=Rx_Data[2];
//					DaTA[3]=Rx_Data[3];
//					DaTA[4]=Rx_Data[4];
//					DaTA[5]=Rx_Data[5];
//						DaTA[0]=1;
					break;
				}
        default:
        {
            break;
        }
    }
}

void CAN2_Motor_Call_Back(Struct_CAN_Rx_Buffer *Rx_Buffer)
{
	uint8_t *Rx_Data = Rx_Buffer->Data;
	switch (Rx_Buffer->Header.StdId)//switch部分的代码可以通用
    {
        case CAN_3508_M1_ID:
        case CAN_3508_M2_ID:
        case CAN_3508_M3_ID:
        case CAN_3508_M4_ID:
				case CAN_YAW_MOTOR_ID:
        case CAN_PIT_MOTOR_ID:
        {
            static uint8_t i = 0;
            //get motor id
            i = Rx_Buffer->Header.StdId - CAN_3508_M1_ID;
						get_motor_measure(&motor_chassis[i], Rx_Data);//motor_chassis中ID1-4为3508的数组，5为Pitch中6020的储存数据
            break;
        }
				
        default:
        {
            break;
        }
    }
}
const motor_measure_t *get_gimbal_motor_measure_point_bo(void)
{
    return &motor_chassis[4];
}
const motor_measure_t *get_pitch_gimbal_motor_measure_point(void)
{
    return &motor_chassis[5];
}
const motor_measure_t *get_trigger_motor_measure_point(void)
{
    return &motor_chassis[6];
}
const motor_measure_t *get_chassis_motor_measure_point(uint8_t i)
{
    return &motor_chassis[(i & 0x03)];
}
