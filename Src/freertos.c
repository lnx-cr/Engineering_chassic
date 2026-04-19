/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ins_task.h"
#include "drv_can.h"
#include "stdio.h"
#include "pid.h"
#include "string.h"
#include <stdlib.h>
#include <stdarg.h>
#include "motor.h"
#include "motor_can.h"
#include "dm_motor_drv.h"
#include "dm_motor_ctrl.h"
#include "Pargrame.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
pid_type_def chassis_pid[4];
int16_t yaw_now;
uint8_t CAN2_YAW[3];
int16_t aim_1;
//#include "bsp_system.h"
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for myTask02 */
osThreadId_t myTask02Handle;
const osThreadAttr_t myTask02_attributes = {
  .name = "myTask02",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for myTask03 */
osThreadId_t myTask03Handle;
const osThreadAttr_t myTask03_attributes = {
  .name = "myTask03",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for myQueue01 */
osMessageQueueId_t myQueue01Handle;
const osMessageQueueAttr_t myQueue01_attributes = {
  .name = "myQueue01"
};
/* Definitions for myQueue02 */
osMessageQueueId_t myQueue02Handle;
const osMessageQueueAttr_t myQueue02_attributes = {
  .name = "myQueue02"
};
/* Definitions for myQueue03 */
osMessageQueueId_t myQueue03Handle;
const osMessageQueueAttr_t myQueue03_attributes = {
  .name = "myQueue03"
};
/* Definitions for myQueue04 */
osMessageQueueId_t myQueue04Handle;
const osMessageQueueAttr_t myQueue04_attributes = {
  .name = "myQueue04"
};
/* Definitions for myQueue05 */
osMessageQueueId_t myQueue05Handle;
const osMessageQueueAttr_t myQueue05_attributes = {
  .name = "myQueue05"
};
/* Definitions for myQueue06 */
osMessageQueueId_t myQueue06Handle;
const osMessageQueueAttr_t myQueue06_attributes = {
  .name = "myQueue06"
};
/* Definitions for myQueue07 */
osMessageQueueId_t myQueue07Handle;
const osMessageQueueAttr_t myQueue07_attributes = {
  .name = "myQueue07"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartTask02(void *argument);
void StartTask03(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of myQueue01 */
  myQueue01Handle = osMessageQueueNew (16, sizeof(uint16_t), &myQueue01_attributes);

  /* creation of myQueue02 */
  myQueue02Handle = osMessageQueueNew (16, sizeof(uint16_t), &myQueue02_attributes);

  /* creation of myQueue03 */
  myQueue03Handle = osMessageQueueNew (16, sizeof(uint16_t), &myQueue03_attributes);

  /* creation of myQueue04 */
  myQueue04Handle = osMessageQueueNew (16, sizeof(uint16_t), &myQueue04_attributes);

  /* creation of myQueue05 */
  myQueue05Handle = osMessageQueueNew (16, sizeof(uint16_t), &myQueue05_attributes);

  /* creation of myQueue06 */
  myQueue06Handle = osMessageQueueNew (16, sizeof(uint16_t), &myQueue06_attributes);

  /* creation of myQueue07 */
  myQueue07Handle = osMessageQueueNew (16, sizeof(uint16_t), &myQueue07_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of myTask02 */
  myTask02Handle = osThreadNew(StartTask02, NULL, &myTask02_attributes);

  /* creation of myTask03 */
  myTask03Handle = osThreadNew(StartTask03, NULL, &myTask03_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
int16_t mubiao[4];
float Vx,Vy,W;
float vel_ref,vel_set,tor_set,tor_ref,pos_set,pos_ref;
pid_type_def motor_pid[3];//存储YAW电机pid
uint8_t protect_flag=0;

/*
 *函数简介:麦轮逆运动解算
 *参数说明:x轴速度,单位m/s(以前为正)
 *参数说明:y轴速度,单位m/s(以左为正)
 *参数说明:z轴转速,单位rad/s(以逆时针为正)
 *返回类型:无
 *备注:速度转速转换系数:
 *	   w'=v/R (rad/s)=v/(2Π×R) (r/s)=60×v/(2Π×R) (r/min)=1/19 w
 *	   ⇒ w=19×60×v/(2Π×R/100)=19×60×100×v/(2Π×R)=18143.663512×v/R,R单位cm
 *备注:麦轮半径参数在上方宏定义Mecanum_WheelRadius修改,默认7cm,转换参数2591.95
 *备注:底盘中心到轮子中心的距离由上方宏定义x轴分量Mecanum_rx和y轴分量Mecanum_ry决定
 */
void Mecanum_InverseMotionControl(float v_x,float v_y,float w)
{
	//逆运动解算
	mubiao[0]=(int16_t)((v_x-v_y+w*0.39f)*2387.32415f);//左前轮
	mubiao[1]=(int16_t)((v_x+v_y+w*0.39f)*2387.32415f);//左后轮
	mubiao[2]=(int16_t)((-v_x+v_y+w*0.39f)*2387.32415f);//右后轮
	mubiao[3]=(int16_t)((-v_x-v_y+w*0.39f)*2387.32415f);//右前轮
	
//	Mecanum_ControlSpeed(LeftFrontSpeed,RightFrontSpeed,LeftRearSpeed,RightRearSpeed);//M3508速度控制
}
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
	CAN_Init(&hcan1,CAN1_Motor_Call_Back);
	CAN_Init(&hcan2,CAN2_Motor_Call_Back);
	uint8_t data[4];
//	dm_motor_init();
	uint8_t state=0;
	
	pid_init(&chassis_pid[0], 6, 0, 0, 0, 30000); //init pid parameter,摩擦轮0 pid
	pid_init(&chassis_pid[1], 6, 0, 0, 0, 30000);//摩擦轮1 pid
	pid_init(&chassis_pid[2], 6, 0, 0, 0, 30000);
	pid_init(&chassis_pid[3], 6, 0, 0, 0, 30000); //init pid parameter, kp=40, ki=3, kd=0, output limit 
	
	
  /* Infinite loop */
  for(;;)
  {
		if((RC_Ctl.rc.ch2<1685)&&(RC_Ctl.rc.ch2>363))
		{
			if((RC_Ctl.rc.s2==2)&&(RC_Ctl.rc.s1==2))
			{
				state=1;
			}
			else if((RC_Ctl.rc.s1==3)&&(RC_Ctl.rc.s2==2))
			{
				state=2;
			}
			else if((RC_Ctl.rc.s1==1)&&(RC_Ctl.rc.s2==1))
			{
				state=3;
			}
			else
			{
				state=0;
			}
		}
		else
		{
			state=0;
		}
		switch(state)
		{
			case 1:
			{
				Vy=V_max*(-RC_Ctl.rc.ch2+1024)/660.f;
				Vx=V_max*(RC_Ctl.rc.ch3-1024)/660.f;
				W=Mecanum_GyroScopeAngularVelocity*(RC_Ctl.rc.ch0-1024)/660.f;
				break;
			}
			case 2:
			{
				Vy=V_max*(-RC_Ctl.rc.ch2+1024)/660.f;
				Vx=V_max*(RC_Ctl.rc.ch3-1024)/660.f;
//				motor[Motor1].ctrl.pos_set+=(RC_Ctl.rc.ch0-1024)/28000.f;
				break;
//				motor[Motor1].ctrl.vel_set=-YAW_speed*(RC_Ctl.rc.ch0-1024)/660.f;
			}
			case 3:
			{
				Vy=V_max*(-RC_Ctl.rc.ch2+1024)/660.f;
				Vx=V_max*(RC_Ctl.rc.ch3-1024)/660.f;
				W=Mecanum_GyroScopeAngularVelocity*(RC_Ctl.rc.ch0-1024)/660.f;
				break;
			}
			default:
			{
				break;
			}
		}
	
//		tor_set=motor[Motor1].ctrl.tor_set;
//		tor_ref=motor[Motor1].para.tor;
//		vel_ref=motor[Motor1].para.vel;
//		vel_set=motor[Motor1].ctrl.vel_set;
//		pos_set=motor[Motor1].ctrl.pos_set;
//		pos_ref=motor[Motor1].para.pos;
		
		Mecanum_InverseMotionControl(Vx,Vy,W);
		for(char o=0;o<4;o++){
			PID_calc(&chassis_pid[o],mubiao[o],motor_chassis[o].speed_rpm);
		}
		CAN_cmd_chassis(chassis_pid[0].out,chassis_pid[1].out,chassis_pid[2].out,chassis_pid[3].out);
		
		
//		CAN_Send_Data(&hcan1,0x116,&data,4);
//		mit_ctrl(&hcan1,&motor[Motor1],motor[Motor1].id,0.f,0,0.f,0,0.f);
    osDelay(5);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the myTask02 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask02 */
void StartTask02(void *argument)
{
  /* USER CODE BEGIN StartTask02 */

  /* Infinite loop */
  for(;;)
  {
//		if(motor[Motor1].para.pos)
//		{
//			
//		}
    osDelay(5);
  }
  /* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartTask03 */
/**
* @brief Function implementing the myTask03 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask03 */
void StartTask03(void *argument)
{
  /* USER CODE BEGIN StartTask03 */
	
	INS_Init();
	
  /* Infinite loop */
  for(;;)
  {
		INS_Task();
    osDelay(3);
  }
  /* USER CODE END StartTask03 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

