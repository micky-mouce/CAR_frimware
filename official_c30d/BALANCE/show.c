#include "show.h"
int Voltage_Show;
unsigned char i;          
unsigned char Send_Count; 
extern int MPU9250ErrorCount, EncoderA_Count, EncoderB_Count, EncoderC_Count, EncoderD_Count; 
extern int MPU9250SensorCountA, MPU9250SensorCountB, MPU9250SensorCountC, MPU9250SensorCountD;


u8 oled_refresh_flag;
u8 oled_page=0;
/**************************************************************************
Function: Read the battery voltage, buzzer alarm, start the self-test, send data to APP, OLED display task
Input   : none
Output  : none
函数功能：读取电池电压、蜂鸣器报警、开启自检、向APP发送数据、OLED显示屏显示任务
入口参数：无
返回  值：无
**************************************************************************/
int Buzzer_count=25;
void show_task(void *pvParameters)
{
   u32 lastWakeTime = getSysTickCnt();
   while(1)
   {	
		int i=0;
		static int LowVoltage_1=0, LowVoltage_2=0;
		vTaskDelayUntil(&lastWakeTime, F2T(RATE_10_HZ));//This task runs at 10Hz //此任务以10Hz的频率运行
		
		//开机时蜂鸣器短暂蜂鸣，开机提醒
		//The buzzer will beep briefly when the machine is switched on
		if(SysVal.Time_count<50)Buzzer=1; 
		else if(SysVal.Time_count>=51 && SysVal.Time_count<100)Buzzer=0;
		 
		if(LowVoltage_1==1 || LowVoltage_2==1)Buzzer_count=0;
		if(Buzzer_count<5)Buzzer_count++;
		if(Buzzer_count<5)Buzzer=1; //The buzzer is buzzing //蜂鸣器蜂鸣
		else if(Buzzer_count==5)Buzzer=0;
		
		//Read the battery voltage //读取电池电压
		for(i=0;i<10;i++)
		{
			Voltage_All+=Get_battery_volt(); 
		}
		Voltage=Voltage_All/10;
        any_printf(USART1,"R3OFF,MS=%lu,EN=%u,LINK=%u,CPR=%u,SET=%u,TA=%d,TB=%d,TC=%d,TD=%d,VA=%d,VB=%d,VC=%d,VD=%d,PA=%d,PB=%d,PC=%d,PD=%d\r\n",
          (unsigned long)getSysTickCnt(),(unsigned)EN,(unsigned)PS2_ON_Flag,(unsigned)Encoder_precision,(unsigned)RC_Velocity,
          (int)(MOTOR_A.Target*1000),(int)(MOTOR_B.Target*1000),(int)(MOTOR_C.Target*1000),(int)(MOTOR_D.Target*1000),
          (int)(MOTOR_A.Encoder*1000),(int)(MOTOR_B.Encoder*1000),(int)(MOTOR_C.Encoder*1000),(int)(MOTOR_D.Encoder*1000),
          (int)MOTOR_A.Motor_Pwm,(int)MOTOR_B.Motor_Pwm,(int)MOTOR_C.Motor_Pwm,(int)MOTOR_D.Motor_Pwm);
#ifdef R3_ROS_CONTROL
        {
          uint32_t sequence,pressed_ms,now;uint8_t down,accept;
          taskENTER_CRITICAL();
          sequence=r3_key_sequence;pressed_ms=r3_key_ms;
          down=r3_key_down;accept=r3_key_accept;now=getSysTickCnt();
          taskEXIT_CRITICAL();
          any_printf(USART1,"R3KEY,MS=%lu,SEQ=%lu,DOWN=%u,ACCEPT=%u,AGE=%lu\r\n",
            (unsigned long)now,(unsigned long)sequence,(unsigned)down,(unsigned)accept,
            (unsigned long)(now-pressed_ms));
        }
        any_printf(USART1,"R3IMU,ID=%u,ADDR=%u,OK=%u,CAL=%u,MS=%lu,GX=%d,GY=%d,GZ=%d,BIAS=%d,WZ=%d,YAW=%d,N=%lu,BAD=%lu\r\n",
          (unsigned)r3_imu_id,(unsigned)r3_imu_addr,(unsigned)(r3_imu_ok&&getSysTickCnt()-r3_imu_ms<80),
          (unsigned)r3_imu_cal,(unsigned long)r3_imu_ms,(int)r3_imu_gx,(int)r3_imu_gy,(int)r3_imu_gz,
          (int)r3_imu_bias,(int)(r3_imu_rate*1000),(int)(r3_imu_yaw*1000),
          (unsigned long)r3_imu_samples,(unsigned long)r3_imu_bad);
        {
          uint32_t counts[4],sample_ms;
          taskENTER_CRITICAL();
          counts[0]=r3_encoder_count[0];counts[1]=r3_encoder_count[1];
          counts[2]=r3_encoder_count[2];counts[3]=r3_encoder_count[3];sample_ms=r3_encoder_ms;
          taskEXIT_CRITICAL();
          any_printf(USART1,"R3ENC,MS=%lu,CA=%lu,CB=%lu,CC=%lu,CD=%lu,CPR=60000\r\n",
            (unsigned long)sample_ms,(unsigned long)counts[0],(unsigned long)counts[1],
            (unsigned long)counts[2],(unsigned long)counts[3]);
        }
        any_printf(USART1,"R3ROS,VER=1,MS=%lu,READY=%u,ACTIVE=%u,TIMEOUT=300,V=%u,WHY=%u,UI=1\r\n",
          (unsigned long)getSysTickCnt(),
          (unsigned)(EN && Voltage>=10 && !Flag_Stop && SysVal.Time_count>=CONTROL_DELAY),
          (unsigned)bench_active,(unsigned)(Voltage*1000),
          (unsigned)(!EN?1:Voltage<10?2:Flag_Stop?3:SysVal.Time_count<CONTROL_DELAY?4:0));
#endif
        static unsigned hw_divider;
        if(++hw_divider>=2){hw_divider=0;
        any_printf(USART1,"R3HW,N=%lu,DT=%lu,V=%u,B=%u,A1=%lu,A2=%lu,B1=%lu,B2=%lu,C1=%lu,C2=%lu,D1=%lu,D2=%lu,R1=%lu,R9=%lu,R10=%lu,R11=%lu,SRC=%u\r\n",
          (unsigned long)bench_cycles,(unsigned long)bench_dt,(unsigned)(Voltage*1000),(unsigned)bench_active,
          (unsigned long)PWMA1,(unsigned long)PWMA2,(unsigned long)PWMB1,(unsigned long)PWMB2,
          (unsigned long)PWMC1,(unsigned long)PWMC2,(unsigned long)PWMD1,(unsigned long)PWMD2,
          (unsigned long)TIM1->ARR,(unsigned long)TIM9->ARR,(unsigned long)TIM10->ARR,(unsigned long)TIM11->ARR,(unsigned)R3_CONTROL_SOURCE);
        any_printf(USART1,"R3PI,KPA=%u,KIA=%u,KPB=%u,KIB=%u,KPC=%u,KIC=%u,KPD=%u,KID=%u\r\n",
          (unsigned)wheel_pi[0].kp,(unsigned)wheel_pi[0].ki,(unsigned)wheel_pi[1].kp,(unsigned)wheel_pi[1].ki,
          (unsigned)wheel_pi[2].kp,(unsigned)wheel_pi[2].ki,(unsigned)wheel_pi[3].kp,(unsigned)wheel_pi[3].ki);
#ifdef R3_PS2_CONTROL
        any_printf(USART1,"R3PS,ID=%u,ACK=%u,VALID=%u,LX=%u,LY=%u,RX=%u,RY=%u,FX=%u,FY=%u,FR=%u,KEY=%u,AGE=%lu,WHY=%u,OK=%lu,BAD=%lu,CFG=%lu\r\n",
          (unsigned)Data[1],(unsigned)Data[2],(unsigned)r3_ps2_valid,
          (unsigned)r3_ps2_raw[0],(unsigned)r3_ps2_raw[1],(unsigned)r3_ps2_raw[2],(unsigned)r3_ps2_raw[3],
          (unsigned)PS2_LX,(unsigned)PS2_LY,(unsigned)PS2_RX,(unsigned)PS2_KEY,
          (unsigned long)(getSysTickCnt()-r3_ps2_last_ms),(unsigned)r3_ps2_reason,
          (unsigned long)r3_ps2_good_frames,(unsigned long)r3_ps2_bad_frames,(unsigned long)r3_ps2_config_count);

#endif


        }
		Voltage_All=0;
		 
		if(LowVoltage_1==1)LowVoltage_1++; //Make sure the buzzer only rings for 0.5 seconds //确保蜂鸣器只响0.5秒
		if(LowVoltage_2==1)LowVoltage_2++; //Make sure the buzzer only rings for 0.5 seconds //确保蜂鸣器只响0.5秒
		if(Voltage>=12.6f)Voltage=12.6f;
		else if(10<=Voltage && Voltage<10.5f && LowVoltage_1<2)LowVoltage_1++; //10.5V, first buzzer when low battery //10.5V，低电量时蜂鸣器第一次报警
		else if(Voltage<10 && LowVoltage_2<2)LowVoltage_2++; //10V, when the car is not allowed to control, the buzzer will alarm the second time //10V，小车禁止控制时蜂鸣器第二次报警
					
		/* APP_Show(); */	 //Send data to the APP //向APP发送数据
		oled_show(); //Tasks are displayed on the screen //显示屏显示任务
   }
}  

/**************************************************************************
Function: The OLED display displays tasks
Input   : none
Output  : none
函数功能：OLED显示屏显示任务
入口参数：无
返回  值：无
**************************************************************************/
extern volatile u8 clear_state;


extern u8 usb_wait_EnumReady;
extern u8 usb_showEnum;

void oled_show(void)
{
#ifdef R3_ROS_CONTROL
    {
      static uint32_t last_report;
      char rows[5][22];unsigned row,column;uint32_t now=getSysTickCnt();
      R3DisplayStatus status;
      taskENTER_CRITICAL();status=r3_display_snapshot();taskEXIT_CRITICAL();
      r3_display_render(&status,now,(unsigned)(Voltage*1000),EN,Flag_Stop!=0,
                        SysVal.Time_count>=CONTROL_DELAY,rows);
      /* 6-pixel spacing fits 21 ASCII characters. Clear RAM without flicker. */
      memset(OLED_GRAM,0,sizeof(OLED_GRAM));
      for(row=0;row<5;row++)for(column=0;rows[row][column]&&column<21;column++)
        OLED_ShowChar(column*6,row*13,(u8)rows[row][column],12,1);
      OLED_Refresh_Gram();
      if((uint32_t)(now-last_report)>=1000u){
        last_report=now;
        any_printf(USART1,"R3OLED,L1=%s,L2=%s,L3=%s,L4=%s,L5=%s\r\n",
                   rows[0],rows[1],rows[2],rows[3],rows[4]);
      }
      return;
    }
#endif
   
//	static int count=0;	 
	 int Car_Mode_Show;
	
	//CCD line patrol mode display screen content display 
	//CCD巡线模式显示屏内容显示
	if(Mode == CCD_Line_Patrol_Mode)											
		{
			//OLED_Clear();
				//The first line of the display shows the content // 
				//显示屏第1行显示内容//
				OLED_Show_CCD(); 																																			//动态显示CCD图像
				
				//The second line of the display shows the content //
				//显示屏第2行显示内容//
				OLED_ShowString(00,10,"Median :");
				OLED_ShowNumber(40,10, CCD_Median ,5,12);  																						//CCD中线的数值，巡线最中心位置为64
			
				switch(Car_Mode_Show)				
				{
					case Mec_Car:       OLED_ShowString(86,10,"Mec "); break; 
					case Omni_Car:      OLED_ShowString(86,10,"Omni"); break; 
					case Akm_Car:       OLED_ShowString(86,10,"Akm "); break; 
					case Diff_Car:      OLED_ShowString(86,10,"Diff"); break; 
					case FourWheel_Car: OLED_ShowString(86,10,"4WD "); break; 
					case Tank_Car:      OLED_ShowString(86,10,"Tank"); break; 
				} 
			
				//The third line of the display shows the content // 
				//显示屏第3行显示内容//
				OLED_ShowString(00,20,"Threshold :");						
				OLED_ShowNumber(90,20, CCD_Threshold,5,12);     //显示CCD阈值
			
				//The fourth line of the display shows the content // 
				//显示屏第4行显示内容//
				//显示所有车型电机A和B的目标速度和当前实际速度//
				OLED_ShowString(00,30,"A:");	
				if(MOTOR_A.Target<0)	 	 OLED_ShowString(15,30,"-"),
																 OLED_ShowNumber(25,30,-MOTOR_A.Target*1000,5,12);   				 //负数转换显示
				else                 	   OLED_ShowString(15,30,"+"),
																 OLED_ShowNumber(25,30, MOTOR_A.Target*1000,5,12);    			//电机目标转速
				OLED_ShowString(60,30,"B:");
				if(MOTOR_B.Target<0)	   OLED_ShowString(75,30,"-"),
																 OLED_ShowNumber(85,30,-MOTOR_B.Target*1000,5,12);   			  //负数转换显示
				else                     OLED_ShowString(75,30,"+"),
																 OLED_ShowNumber(85,30, MOTOR_B.Target*1000,5,12);    			//电机目标转速	
				
				//The 5th line of the display shows the content // 
				//显示屏第5行显示内容//
				if(Car_Mode==Mec_Car||Car_Mode==FourWheel_Car)
				{
					//麦轮车、四驱车显示电机C和D的目标速度和当前实际速度//
					OLED_ShowString(00,40,"C:");
					if(MOTOR_C.Target<0)	   OLED_ShowString(15,40,"-"),
																	 OLED_ShowNumber(25,40,-MOTOR_C.Target*1000,5,12);    		//负数转换显示
					else                     OLED_ShowString(15,40,"+"),
																   OLED_ShowNumber(25,40, MOTOR_C.Target*1000,5,12);    		//电机目标转速
						
					OLED_ShowString(60,40,"D:");
					if(MOTOR_D.Target<0)	   OLED_ShowString(75,40,"-"),
																	 OLED_ShowNumber(85,40,-MOTOR_D.Target*1000,5,12);    		//负数转换显示
					else                   OLED_ShowString(75,40,"+"),
																	 OLED_ShowNumber(85,40, MOTOR_D.Target*1000,5,12);    		//电机目标转速
					}
			
				else if(Car_Mode==Akm_Car)
				{
					//阿克曼小车显示舵机的PWM的数值//
					OLED_ShowString(00,40,"SERVO:");
					if( Servo<0)		      OLED_ShowString(60,40,"-"),
																OLED_ShowNumber(80,40,-Servo,4,12);
					else               	OLED_ShowString(60,40,"+"),
																OLED_ShowNumber(80,40, Servo,4,12); 		
					}	
				//全向轮车显示电机C的目标速度和当前实际速度//
				else if(Car_Mode==Omni_Car)
				{
					OLED_ShowString(00,40,"C:");
					if(MOTOR_C.Target<0)	   OLED_ShowString(15,40,"-"),	
																	 OLED_ShowNumber(25,40,-MOTOR_C.Target*1000,5,12);   	  //负数转换显示
					else                     OLED_ShowString(15,40,"+"),
																   OLED_ShowNumber(25,40, MOTOR_C.Target*1000,5,12);    	//电机目标转速
				}
				
				else if(Car_Mode==Diff_Car||Car_Mode==Tank_Car)
				{
					//差速小车、履带车显示左右电机的PWM的数值
																	 OLED_ShowString(00,40,"MA");
					 if( MOTOR_A.Motor_Pwm<0)OLED_ShowString(20,40,"-"),
																	 OLED_ShowNumber(30,40,-MOTOR_A.Motor_Pwm,4,12);
					 else                 	 OLED_ShowString(20,40,"+"),
																	 OLED_ShowNumber(30,40, MOTOR_A.Motor_Pwm,4,12); 
																	 OLED_ShowString(60,40,"MB");
					 if(MOTOR_B.Motor_Pwm<0) OLED_ShowString(80,40,"-"),
																	 OLED_ShowNumber(90,40,-MOTOR_B.Motor_Pwm,4,12);
					 else                 	 OLED_ShowString(80,40,"+"),
																	 OLED_ShowNumber(90,40, MOTOR_B.Motor_Pwm,4,12);
				 }
			 
	}
		//Display content on the display in electromagnetic line patrol mode 
		//电磁巡线模式显示屏内容显示
		else if(Mode == ELE_Line_Patrol_Mode)							
		{	
			//OLED_Clear();
						//The first line of the display shows the content // 
					 //显示屏第1行显示内容//
					 switch(Car_Mode_Show)
					 {
						case Mec_Car:       OLED_ShowString(00,00,"Mec "); break; 
						case Omni_Car:      OLED_ShowString(00,00,"Omni"); break; 
						case Akm_Car:       OLED_ShowString(00,00,"Akm "); break; 
						case Diff_Car:      OLED_ShowString(00,00,"Diff"); break; 
						case FourWheel_Car: OLED_ShowString(00,00,"4WD "); break; 
						case Tank_Car:      OLED_ShowString(00,00,"Tank"); break; 
					 }				
					 OLED_ShowString(60,00,"L:");
					 OLED_ShowNumber(80,00,Sensor_Left,5,12);	 																	 //左边电感的数据
					  
		//else if(Mode==ELE_Line_Patrol_Mode)		OLED_ShowString(50,0,"ELE    ");
					 //The second line of the display shows the content //
					  //显示屏第2行显示内容//
					 OLED_ShowString(00,10,"M:");
					 OLED_ShowNumber(20,10,Sensor_Middle,5,12); 																//中间电感的数据
					 OLED_ShowString(60,10,"R:");
					 OLED_ShowNumber(80,10,Sensor_Right,5,12);  																//右边电感的数据
					  
					 //The third line of the display shows the content //
					  //显示屏第3行显示内容//
					 OLED_ShowString(00,20,"Devia:");
					 OLED_ShowNumber(40,20,Sensor,5,12);		    																//偏差值 
			
			//The fourth line of the display shows the content // 					 
			//显示屏第4行显示内容//
			if(Car_Mode==Mec_Car||Car_Mode==FourWheel_Car||Car_Mode==Akm_Car||Car_Mode==Diff_Car||Car_Mode==Tank_Car||Car_Mode==Omni_Car)
			{	
				//显示所有车型电机A和B的目标速度和当前实际速度//
				OLED_ShowString(00,30,"A:");	
				if(MOTOR_A.Target<0)	 	 OLED_ShowString(15,30,"-"),
																 OLED_ShowNumber(25,30,-MOTOR_A.Target*1000,5,12);    //负数转换显示
				else                 	   OLED_ShowString(15,30,"+"),
																 OLED_ShowNumber(25,30, MOTOR_A.Target*1000,5,12);    //电机目标转速
				OLED_ShowString(60,30,"B:");
				if(MOTOR_B.Target<0)	   OLED_ShowString(75,30,"-"),
																 OLED_ShowNumber(85,30,-MOTOR_B.Target*1000,5,12);    //负数转换显示
				else                     OLED_ShowString(75,30,"+"),
																 OLED_ShowNumber(85,30, MOTOR_B.Target*1000,5,12);    //电机目标转速
			}
			
			//The 5th line of the display shows the content // 
			//显示屏第5行显示内容//
			if(Car_Mode==Mec_Car||Car_Mode==FourWheel_Car)
			{
				//麦轮小车、四驱车显示电机C和D的目标速度和当前实际速度//
				OLED_ShowString(00,40,"C:");
				if(MOTOR_C.Target<0)	   OLED_ShowString(15,40,"-"),
																 OLED_ShowNumber(25,40,-MOTOR_C.Target*1000,5,12);    //负数转换显示
				else                     OLED_ShowString(15,40,"+"),
																 OLED_ShowNumber(25,40, MOTOR_C.Target*1000,5,12);    //电机目标转速
				
				OLED_ShowString(60,40,"D:");
				if(MOTOR_D.Target<0)	   OLED_ShowString(75,40,"-"),
																 OLED_ShowNumber(85,40,-MOTOR_D.Target*1000,5,12);    //负数转换显示
				else                     OLED_ShowString(75,40,"+"),
																 OLED_ShowNumber(85,40, MOTOR_D.Target*1000,5,12);    //电机目标转速	
			}
			
			else if(Car_Mode==Akm_Car)
			{
				//阿克曼小车显示舵机的PWM的数值//
				OLED_ShowString(00,40,"SERVO:");
				if( Servo<0)		     		 OLED_ShowString(60,40,"-"),
																 OLED_ShowNumber(80,40,-Servo,4,12);
				else                 		 OLED_ShowString(60,40,"+"),
																 OLED_ShowNumber(80,40, Servo,4,12); 		
			}	
			else if(Car_Mode==Omni_Car)
			{
				OLED_ShowString(00,40,"C:");
				if(MOTOR_C.Target<0)	   OLED_ShowString(15,40,"-"),
																 OLED_ShowNumber(25,40,-MOTOR_C.Target*1000,5,12);    //负数转换显示
				else                     OLED_ShowString(15,40,"+"),
																 OLED_ShowNumber(25,40, MOTOR_C.Target*1000,5,12);    //电机目标转速
			}
			
			else if(Car_Mode==Diff_Car||Car_Mode==Tank_Car)
		 {
			 //差速小车、履带车显示左右电机的PWM的数值//
															 OLED_ShowString(00,40,"MA");
			 if( MOTOR_A.Motor_Pwm<0)OLED_ShowString(20,40,"-"),
															 OLED_ShowNumber(30,40,-MOTOR_A.Motor_Pwm,4,12);
			 else                 	 OLED_ShowString(20,40,"+"),
															 OLED_ShowNumber(30,40, MOTOR_A.Motor_Pwm,4,12); 
															 OLED_ShowString(60,40,"MB");
			 if(MOTOR_B.Motor_Pwm<0) OLED_ShowString(80,40,"-"),
															 OLED_ShowNumber(90,40,-MOTOR_B.Motor_Pwm,4,12);
			 else                 	 OLED_ShowString(80,40,"+"),
															 OLED_ShowNumber(90,40, MOTOR_B.Motor_Pwm,4,12);
		 }
		}	

	//APP Bluetooth mode display content display// 
	//APP蓝牙模式显示屏内容显示//
	else											
		{
			//OLED_Clear();
			//The first line of the display shows the content // 
		 //显示屏第1行显示内容 //
		 switch(Car_Mode_Show)
		 {
			case Mec_Car:       OLED_ShowString(0,0,"Mec             "); break; 
			case Omni_Car:      OLED_ShowString(0,0,"Omni            "); break; 
			case Akm_Car:       OLED_ShowString(0,0,"Akm             "); break; 
			case Diff_Car:      OLED_ShowString(0,0,"Diff            "); break; 
			case FourWheel_Car: OLED_ShowString(0,0,"4WD             "); break; 
			case Tank_Car:      OLED_ShowString(0,0,"Tank            "); break; 
		 }
		 
//		 OLED_ShowNumber(30, 0, PS2_LX, 3, 12);
//		 OLED_ShowNumber(50, 0, PS2_LY, 3, 12);
//		 OLED_ShowNumber(70, 0, PS2_RX, 3, 12);
//		 OLED_ShowNumber(90, 0, PS2_RY, 3, 12);
//		 OLED_ShowNumber(110, 0, PS2_KEY, 2, 12);
		 if(Mode == PS2_Control_Mode||Mode == APP_Control_Mode){
			OLED_ShowString(48,0,"Avoid: ");
			if(RC_Lidar_Avoid_FLAG&&Lidar_Success_Receive_flag)	OLED_ShowString(96,0,"O N");
			else	OLED_ShowString(96,0,"OFF");
		 }
		 //The second line of the display shows the content // 
		 //显示屏第2行显示内容//
		 if(Car_Mode==Mec_Car||Car_Mode==Omni_Car||Car_Mode==FourWheel_Car)
		 {
			//麦轮、全向轮、四驱车显示电机A的目标速度和当前实际速度//
			OLED_ShowString(0,10,"A");
			if( MOTOR_A.Target<0)	OLED_ShowString(15,10,"-"),
														OLED_ShowNumber(20,10,-MOTOR_A.Target*1000,5,12);
			else                 	OLED_ShowString(15,10,"+"),
														OLED_ShowNumber(20,10, MOTOR_A.Target*1000,5,12); 
			
			if( MOTOR_A.Encoder<0)OLED_ShowString(60,10,"-"),
														OLED_ShowNumber(75,10,-MOTOR_A.Encoder*1000,5,12);
			else                 	OLED_ShowString(60,10,"+"),
														OLED_ShowNumber(75,10, MOTOR_A.Encoder*1000,5,12);
		 }
		 
		 else if(Car_Mode==Akm_Car||Car_Mode==Diff_Car||Car_Mode==Tank_Car)
		 {
			 //阿克曼、差速、履带车显示电机A的目标速度和当前实际速度//
			 OLED_ShowString(0,10,"L:");
			 if( MOTOR_A.Target<0)	OLED_ShowString(15,10,"-"),
															OLED_ShowNumber(20,10,-MOTOR_A.Target*1000,5,12);
			 else                 	OLED_ShowString(15,10,"+"),
															OLED_ShowNumber(20,10, MOTOR_A.Target*1000,5,12);  
			 if( MOTOR_A.Encoder<0)	OLED_ShowString(60,10,"-"),
															OLED_ShowNumber(75,10,-MOTOR_A.Encoder*1000,5,12);
			 else                 	OLED_ShowString(60,10,"+"),
															OLED_ShowNumber(75,10, MOTOR_A.Encoder*1000,5,12);
		 }
		 
				//The third line of the display shows the content // 
			 //显示屏第3行显示内容//
			 //阿克曼、差速、履带车显示电机B的目标速度和当前实际速度//
			 OLED_ShowString(0,20,"R:");
			 if( MOTOR_B.Target<0)	OLED_ShowString(15,20,"-"),
															OLED_ShowNumber(20,20,-MOTOR_B.Target*1000,5,12);
			 else                 	OLED_ShowString(15,20,"+"),
															OLED_ShowNumber(20,20,  MOTOR_B.Target*1000,5,12);  
				
			 if( MOTOR_B.Encoder<0)	OLED_ShowString(60,20,"-"),
															OLED_ShowNumber(75,20,-MOTOR_B.Encoder*1000,5,12);
			 else                 	OLED_ShowString(60,20,"+"),
															OLED_ShowNumber(75,20, MOTOR_B.Encoder*1000,5,12);
		 

			if(Car_Mode==Mec_Car||Car_Mode==Omni_Car||Car_Mode==FourWheel_Car)
			{
			//麦轮、全向轮、四驱车显示电机B的目标速度和当前实际速度//
			OLED_ShowString(0,20,"B");		
			if( MOTOR_B.Target<0)	OLED_ShowString(15,20,"-"),
														OLED_ShowNumber(20,20,-MOTOR_B.Target*1000,5,12);
			else                 	OLED_ShowString(15,20,"+"),
														OLED_ShowNumber(20,20, MOTOR_B.Target*1000,5,12); 
			
			if( MOTOR_B.Encoder<0)OLED_ShowString(60,20,"-"),
														OLED_ShowNumber(75,20,-MOTOR_B.Encoder*1000,5,12);
			else                 	OLED_ShowString(60,20,"+"),
														OLED_ShowNumber(75,20, MOTOR_B.Encoder*1000,5,12);
			}
		 
		  //The fourth line of the display shows the content // 
			//显示屏第4行显示内容//
			//麦轮、四驱车、全向轮显示电机C的目标速度和当前实际速度//
			 if(Car_Mode==Mec_Car||Car_Mode==Omni_Car||Car_Mode==FourWheel_Car)
			 {
														OLED_ShowString(0,30,"C");
			if( MOTOR_C.Target<0)	OLED_ShowString(15,30,"-"),
														OLED_ShowNumber(20,30,- MOTOR_C.Target*1000,5,12);
			else                 	OLED_ShowString(15,30,"+"),
														OLED_ShowNumber(20,30,  MOTOR_C.Target*1000,5,12); 
				
			if( MOTOR_C.Encoder<0)OLED_ShowString(60,30,"-"),
														OLED_ShowNumber(75,30,-MOTOR_C.Encoder*1000,5,12);
			else                 	OLED_ShowString(60,30,"+"),
														OLED_ShowNumber(75,30, MOTOR_C.Encoder*1000,5,12);
				}
		  if(Car_Mode==Akm_Car)
		 {
				//阿克曼小车显示舵机的PWM的数值//
				OLED_ShowString(00,30,"SERVO:");
				if( Servo<0)		      OLED_ShowString(60,30,"-"),
															OLED_ShowNumber(80,30,-Servo,4,12);
				else                 	OLED_ShowString(60,30,"+"),
															OLED_ShowNumber(80,30, Servo,4,12); 
		 }
		 	 else if(Car_Mode==Diff_Car||Car_Mode==Tank_Car)
		 {
			 //差速小车、履带车显示左电机的PWM的数值//
															 OLED_ShowString(00,30,"MA");
			 if( MOTOR_A.Motor_Pwm<0)OLED_ShowString(40,30,"-"),
															 OLED_ShowNumber(50,30,-MOTOR_A.Motor_Pwm,4,12);
			 else                 	 OLED_ShowString(40,30,"+"),
															 OLED_ShowNumber(50,30, MOTOR_A.Motor_Pwm,4,12); 
		 }	
		 
		 //The 5th line of the display shows the content // 
		 //显示屏第5行显示内容//
		 if(Car_Mode==Mec_Car||Car_Mode==FourWheel_Car)
		 {
				//麦轮小车显示电机D的目标速度和当前实际速度//
				OLED_ShowString(0,40,"D");
				if( MOTOR_D.Target<0)	OLED_ShowString(15,40,"-"),
															OLED_ShowNumber(20,40,- MOTOR_D.Target*1000,5,12);
				else                 	OLED_ShowString(15,40,"+"),
															OLED_ShowNumber(20,40,  MOTOR_D.Target*1000,5,12); 			
				if( MOTOR_D.Encoder<0)OLED_ShowString(60,40,"-"),
															OLED_ShowNumber(75,40,-MOTOR_D.Encoder*1000,5,12);
				else                 	OLED_ShowString(60,40,"+"),
															OLED_ShowNumber(75,40, MOTOR_D.Encoder*1000,5,12);
		 }

		 else if(Car_Mode==Diff_Car||Car_Mode==Tank_Car)
		 {
			 //差速小车、履带车显示右电机的PWM的数值//
															 OLED_ShowString(00,40,"MB");
			 if(MOTOR_B.Motor_Pwm<0) OLED_ShowString(40,40,"-"),
															 OLED_ShowNumber(50,40,-MOTOR_B.Motor_Pwm,4,12);
			 else                 	 OLED_ShowString(40,40,"+"),
															 OLED_ShowNumber(50,40, MOTOR_B.Motor_Pwm,4,12);
		 }			 
	}

	
			//The 6th line of the display shows the content // 
			//显示屏第6行显示内容// 
			//Display the current control mode 
		 //显示当前控制模式//
		 if(Mode==CCD_Line_Patrol_Mode)         OLED_ShowString(0,50,"CCD  ");
		 else if (Mode==ELE_Line_Patrol_Mode)   OLED_ShowString(0,50,"ELE  ");
	   else if(Mode==Lidar_Avoid_Mode)     OLED_ShowString(0,50,"AVO");
	   else if(Mode==Lidar_Follow_Mode) OLED_ShowString(0,50,"Fol");
	   else if(Mode==Lidar_Along_Mode) OLED_ShowString(0,50,"Alo");
	   else if(Mode==PS2_Control_Mode) {
#ifdef R3_PS2_CONTROL
             OLED_ShowString(0,50,"PS2");
#elif defined(R3_ROS_CONTROL)
             OLED_ShowString(0,50,"ROS");
#else
             OLED_ShowString(0,50,"SER");
#endif
         }
		 else if(Mode==APP_Control_Mode)OLED_ShowString(0,50,"APP");
	
			
		 //显示当前小车是否允许控制//
		 if(EN==1&&Flag_Stop==0)   	OLED_ShowString(45,50,"O N");  
		 else                      	OLED_ShowString(45,50,"OFF"); 
			
																OLED_ShowNumber(75,50,Voltage_Show/100,2,12);
			                          OLED_ShowString(88,50,".");
																OLED_ShowNumber(98,50,Voltage_Show%100,2,12);
			                          OLED_ShowString(110,50,"V");
		 if(Voltage_Show%100<10) 		OLED_ShowNumber(92,50,0,2,12);
    //OLED_Clear();		
		OLED_Refresh_Gram();
}
//}
/**************************************************************************
Function: Send data to the APP
Input   : none
Output  : none
函数功能：向APP发送数据
入口参数：无
返回  值：无
**************************************************************************/
void APP_Show(void)
{
	 static u8 flag_show;
	 int Left_Figure,Right_Figure,Voltage_Show;
	 //The battery voltage is processed as a percentage
	 //对电池电压处理成百分比形式
	 Voltage_Show=(Voltage*1000-10000)/27;
	 if(Voltage_Show>100)Voltage_Show=100; 
	 //Wheel speed unit is converted to 0.01m/s for easy display in APP
	 //车轮速度单位转换为0.01m/s，方便在APP显示
	 Left_Figure=MOTOR_A.Encoder*100;  if(Left_Figure<0)Left_Figure=-Left_Figure;	
	 Right_Figure=MOTOR_B.Encoder*100; if(Right_Figure<0)Right_Figure=-Right_Figure;
	 //Used to alternately print APP data and display waveform
	 //用于交替打印APP数据和显示波形
	 flag_show=!flag_show;
	
	 if(PID_Send==1) 
	 {	 
		 if(Mode == ELE_Line_Patrol_Mode)			//电磁巡线调参
		 {
				//Send parameters to the APP, the APP is displayed in the debug screen
				//发送参数到APP，APP在调试界面显示
				printf("{C%d:%d:%d}$",(int)RC_Velocity_ELE,(int)ELE_KP,(int)ELE_KI);
		 }
		 else if(Mode == CCD_Line_Patrol_Mode)		//CCD巡线调参
		 {
				//Send parameters to the APP, the APP is displayed in the debug screen
				//发送参数到APP，APP在调试界面显示
				printf("{C%d:%d:%d}$",(int)RC_Velocity_CCD,(int)CCD_KP,(int)CCD_KI);
		 }
		 else if(Mode == Lidar_Along_Mode)  //走直线模式下APP调整PID参数
		 {
			 if(Car_Mode == Akm_Car)
			    printf("{C%d:%d:%d}$",(int)Akm_Along_Distance_KP,(int)Akm_Along_Distance_KD,(int)Akm_Along_Distance_KI);
			 else if(Car_Mode == Diff_Car)
				 printf("{C%d:%d:%d}$",(int)Diff_Along_Distance_KP,(int)Diff_Along_Distance_KD,(int)Diff_Along_Distance_KI);
			 else if(Car_Mode == FourWheel_Car)
				 printf("{C%d:%d:%d}$",(int)FourWheel_Along_Distance_KP,(int)FourWheel_Along_Distance_KD,(int)FourWheel_Along_Distance_KI);
			 else
				 printf("{C%d:%d:%d}$",(int)Along_Distance_KP,(int)Along_Distance_KD,(int)Along_Distance_KI);
		 }
		 else if(Mode == Lidar_Follow_Mode)   //跟随模式下APP调整PID距离参数
		 {
			 printf("{C%d:%d:%d:%d:%d:%d}$",(int)Distance_KP,(int)Distance_KD,(int)Distance_KI,(int)Follow_KP,(int)Follow_KD,(int)Follow_KI);
		 }
		 else
		 {
				//Send parameters to the APP, the APP is displayed in the debug screen
				//发送参数到APP，APP在调试界面显示
				//printf("{C%d:%d:%d}$",(int)RC_Velocity,(int)Velocity_KP,(int)Velocity_KI);
				printf("{C%d:%d:%d}$",(int)RC_Velocity,(int)Velocity_KP,(int)Velocity_KI);
			 // printf("{B%d}$",(int)PointDataProcess[i].distance);
		 }
		 PID_Send=0;	
	 }
   else if(flag_show==0)
	 {
		 //Send parameters to the APP and the APP will be displayed on the front page
		 //发送参数到APP，APP在首页显示
		 printf("{A%d:%d:%d:%d:%d}$",(u8)Left_Figure,(u8)Right_Figure,Voltage_Show,(u8)Left_Figure,(u8)Right_Figure);
	 }
	 else
	 {
		 //Send parameters to the APP, the APP is displayed in the waveform interface
		 //发送参数到APP，APP在波形界面显示，把需要显示的波形填进相应的位置即可，最多可以显示5个波形
	   printf("{B%d:%d:%d}$",(int)RC_Velocity,(u8)Left_Figure,(u8)Right_Figure);
	 }		 
}

