/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  ** This notice applies to any and all portions of this file
  * that are not between comment pairs USER CODE BEGIN and
  * USER CODE END. Other portions of this file, whether 
  * inserted by the user or by software development tools
  * are owned by their respective copyright owners.
  *
  * COPYRIGHT(c) 2019 STMicroelectronics
  *
  * Redistribution and use in source and binary forms, with or without modification,
  * are permitted provided that the following conditions are met:
  *   1. Redistributions of source code must retain the above copyright notice,
  *      this list of conditions and the following disclaimer.
  *   2. Redistributions in binary form must reproduce the above copyright notice,
  *      this list of conditions and the following disclaimer in the documentation
  *      and/or other materials provided with the distribution.
  *   3. Neither the name of STMicroelectronics nor the names of its contributors
  *      may be used to endorse or promote products derived from this software
  *      without specific prior written permission.
  *
  * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
  * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
  * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
  * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
  * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
  * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
  * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
  * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
  * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
  * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"


/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "MotionSP.h"    
#include "MotionSP_Manager.h"
#include "MotionSP_Threshold.h"
#include "data_communication_srv.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
sAccelerometer_Parameter_t Accelerometer_Parameters;
SensorVal_f_t AccAxesNoDC;
Alarm_Type_t TotalTDAlarm;
Alarm_Type_t TotalFDAlarm;
sSubrange_t THR_Check;
sFreqDomainAlarm_t THR_Fft_Alarms;
SensorAxes_f_t AcceleroValue;
sMotionSP_Parameter_t MotionSP_Parameters;

extern sAcceleroParam_t sTimeDomainVal;
extern sAcceleroParam_t sTimeDomain ;
extern sSensorSpeedAxes_t SpeedTimeDomain;
extern sSensorSpeedAxes_t SpeedTimeDomain_noDC;
extern sTimeDomainAlarm_t sTdAlarm;
extern void *ACCELERO_handle[];
extern void *TEMPERATURE_handle[];
/* X-Y-Z ALARM Threshold for Speed RMS TimeDomain */
extern sTimeDomainThresh_t sTdRmsThresholds;
/* X-Y-Z ALARM Threshold for Acc Peak TimeDomain */
extern sTimeDomainThresh_t sTdPkThresholds;


/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USE_SUBRANGE */
#ifdef SUBRANGE
sSubrange_t SRAmplitude;						//!< X-Y-Z Threshold Amplitude Subrange Arrays
sSubrange_t SRBinVal;							//!< X-Y-Z Threshold Bin Frequency Subrange Arrays
#endif 
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

uint32_t Fpwm_Hz=25000;
uint32_t Fclk=100000000;
uint32_t hARR=1000;
uint8_t process=PWM_RESET;
uint8_t PWM_State=PWM_RUNNING;
uint16_t PWM12_pulse=0;
uint16_t PWM_pulse=0;
bool Max_Pulse=false;
uint16_t duty=0;
//uint16_t duty1=0;
//int8_t set_duty=-1;
uint8_t Duty_Computation_Done=0;
//uint32_t   uwDutyCycle_actual = 0;
//uint32_t   uwDutyCycle_previous = 0;
__IO uint32_t   uwIC2Value = 0;
__IO uint32_t uwDutyCycle=0;


__IO uint32_t   TACH_uwIC2Value = 0;
__IO uint32_t TACH_uwDutyCycle=0;
uint32_t   TACH_uwDutyCycle_actual = 0;
uint32_t   TACH_uwDutyCycle_previous = 0;
__IO uint16_t   TACH_uwFrequency = 0;
__IO uint16_t Speed_RPM=0;
uint8_t calibration=250;
__IO uint32_t   uwFrequency = 0;

uint8_t status=0;
uint8_t RestartFlag=1;
uint8_t II2DH_INT_timeout_EN=1;
uint8_t iis2dh_swIrqDone = 1;
static SensorAxesRaw_t AxesRaw;

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim2;

float *FDWarnThresh;
float *FDAlarmThresh;

/***** extern variable ****/
extern uint8_t FinishAvgFlag;
extern uint8_t IIS2DH_Drdy;
extern uint8_t IIS2DH_DataReading;
extern uint8_t axis_set;
extern uint8_t IsFirstTime;
extern uint8_t TimeDomainHeaderIsSent;  
extern uint8_t IsFirstTime;
extern uint32_t StartTick;
uint32_t Time_Vdd_steady;
uint32_t Time_Bus_steady;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/

/* USER CODE BEGIN PFP */
void SystemClock_Config(void);
void __Error_Handler(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  
  GPIO_Init();
  SRV_UART_Init();
  TIM1_Init();
  TIM2_Init();
  hARR=Fclk/Fpwm_Hz;  
  TIM3_Init(); 

  /* USER CODE BEGIN 2 */
  
  /* Tacho input capture start */
  TIM2_IC_START(&htim2);  

  Time_Bus_steady = HAL_GetTick();
  while((HAL_GetTick()-Time_Bus_steady)<1000);
  
  /* Enable Supply voltage */
  Sensor_Supply_On();
  Time_Vdd_steady = HAL_GetTick();
  while((HAL_GetTick()-Time_Vdd_steady)<4000);
  
  /* Set the vibration parameters with default values */
  MotionSP_SetDefaultVibrationParam();
 
  /* Initialize the motion sensor */
  MotionSP_VibrationInit();
  MotionSP_Accelero_MeasurementInit();
  
  MotionSP_TimeDomainAlarmInit(&sTdAlarm,&sTimeDomainVal,&sTdRmsThresholds,
                               &sTdPkThresholds);
  
  MotionSP_FreqDomainAlarmInit(&FDWarnThresh,&FDAlarmThresh,
                               &THR_Fft_Alarms,
                               MotionSP_Parameters.subrange_num);
 
  
/* Initialize the temperature sensor ****************************************/
  if ( BSP_TEMPERATURE_Start(STTS751_T_0) != 0 ) {
    // Temperature sensor is not initialize;
    __NOP();
  }
  

   /* Initialize the accelerometer ******************************************/
 
  
  if ( BSP_ACCELERO_Start(IIS2DH_X_0) != 0 ) {
    // Accelerometer is not initialize;
    __NOP();
  }

//  PWM_Duty_Update();UNICT
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {

    
    /* Vibration Analysis */
    
    do
    {
      MotionSP_VibrationAnalysis();
//       PWM_Duty_Update();
       
       HAL_Delay(2);
    } while (FinishAvgFlag != 1); 
    
    
    if(FinishAvgFlag == 1)      
    {
//    PWM_Duty_Update(); UNICT
      BSP_ACCELERO_Disable_INT1();
/* Rotation Speed Measurement **/ 
//      HAL_GPIO_TogglePin(USER_LED_GPIO_Port,USER_LED_Pin);//debug
            SendVibrationResult(); 
            
//          PWM_Duty_Update(); UNICT

            TD_Thresholds_DataSend(&sTdAlarm,&sTimeDomainVal);       
            MotionSP_FreqDomainAlarm (&SRAmplitude, FDWarnThresh, FDAlarmThresh,
                                      MotionSP_Parameters.subrange_num,
                                      &THR_Check, 
                                      &THR_Fft_Alarms); 
             
            FD_Thresholds_DataSend(MotionSP_Parameters.subrange_num,
                                   &SRBinVal,
                                   &THR_Fft_Alarms,
                                   &THR_Check); 

            MotionSP_TotalStatusAlarm(&sTdAlarm,
                                      &THR_Fft_Alarms,
                                      MotionSP_Parameters.subrange_num,
                                      &TotalTDAlarm,
                                      &TotalFDAlarm);          
            Thresholds_DataSend(&TotalTDAlarm, &TotalFDAlarm);

          /*****Temperature Read******/

         if ( BSP_TEMPERATURE_Get_DRDY_Status( TEMPERATURE_handle[STTS751_T_0], &status ) == COMPONENT_OK )
         {
           BSP_TEMPERATURE_Get_Temp(TEMPERATURE_handle[STTS751_T_0], &Temperature[STTS751_T_0]);
           Temperature_Data_Send(&Temperature[STTS751_T_0]);
         }

         Send_Speed ();

         /*****Sensor Re-Initialization******/ 
        FinishAvgFlag = 0;
         RestartFlag = 1;
         
         /**********/
         status=0;      
         FinishAvgFlag = 0;
         
         while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
         strcpy((char *)SrvUartTxBuffer, "\r\n|#################### Next Measurement ####################\r\n");
         HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
         
         MotionSP_TimeDomainAlarmInit(&sTdAlarm,&sTimeDomainVal,
                                      &sTdRmsThresholds,&sTdPkThresholds);
         MotionSP_FreqDomainAlarmInit(&FDWarnThresh,
                                      &FDAlarmThresh,
                                      &THR_Fft_Alarms,
                                      MotionSP_Parameters.subrange_num);          
         MotionSP_VibrationInit();
         MotionSP_Accelero_MeasurementInit(); 
    }     
      
    /* USER CODE END WHILE */
  }
    /* USER CODE BEGIN 3 */
 
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /**Configure the main internal regulator output voltage 
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  /**Initializes the CPU, AHB and APB busses clocks 
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 12;
  RCC_OscInitStruct.PLL.PLLN = 100;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    __Error_Handler();
  }
  /**Initializes the CPU, AHB and APB busses clocks 
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    __Error_Handler();
  }
}


/**
  * @brief  SYSTICK callback.
  * @retval None
  */
void HAL_SYSTICK_Callback(void) {
  
  static uint32_t t = USER_LED_ON_OFF_DELAY;

  
  /* Decrease t */
  t--;
  
  if (t==0) {
    t = USER_LED_ON_OFF_DELAY;
  }
  
#if (defined(TIMEDOMAIN_SEND))

  HAL_NVIC_SetPendingIRQ(SYSTICK_SW_IRQn);
#endif
}




void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{   
 
  switch (GPIO_Pin) {
    
  case (IIS2DH_INT1_PIN):

    IIS2DH_Drdy = 1;
 HAL_GPIO_TogglePin(USER_LED_GPIO_Port,USER_LED_Pin);//debug

    if (IIS2DH_DataReading) 
	{    
      if (iis2dh_swIrqDone) 
      {
        if (IsFirstTime)
        {
          IsFirstTime = 0;
          
          /* Initialize Window watchdog (WWDG) */
         
          /* IIS2DH SW interrupt init */
          HAL_NVIC_SetPriority(IIS2DH_SW_IRQn, IIS2DH_SW_IRQ_PP, IIS2DH_SW_IRQ_SP);
          HAL_NVIC_EnableIRQ(IIS2DH_SW_IRQn);
          
#if defined(TIMEDOMAIN_SEND)
          TimeDomainHeaderIsSent = 0;
          /* SYSTICK SW interrupt init */
          HAL_NVIC_SetPriority(SYSTICK_SW_IRQn, SYSTICK_SW_IRQ_PP, SYSTICK_SW_IRQ_SP);
          HAL_NVIC_EnableIRQ(SYSTICK_SW_IRQn);
#endif          
          /* Start of the Time Window */
          StartTick = HAL_GetTick();
          // Read the accelerometer dummy data to renew irq
          BSP_ACCELERO_Get_AxesRaw( ACCELERO_handle[IIS2DH_X_0], &AxesRaw );
        }
        else 
        {
          // Launch SW IRQ for IIS2DH management
          HAL_NVIC_SetPendingIRQ(IIS2DH_SW_IRQn);
        }
      }
      else {
        
        __NOP();
      }
    }
    break;
    
  case (IIS2DH_SW_PIN):

    iis2dh_swIrqDone = 0;
    IIS2DH_Drdy = 0;
    
    BSP_ACCELERO_Get_Axes(ACCELERO_handle[IIS2DH_X_0], &AcceleroAxes);
    MotionSP_CreateAccCircBuffer(&AccCircBuffer, AcceleroAxes);   
    if ((fftIsEnabled == 0) && (AccCircBuffer.IdPos >= MotionSP_Parameters.size))
      fftIsEnabled = 1;
      
    MotionSP_TimeDomainProcess(&sTimeDomain, 
                               (Td_Type_t)MotionSP_Parameters.td_type, 
                               RestartFlag);
    MotionSP_TimeDomainAlarm(&sTdAlarm,&sTimeDomainVal,
                             &sTdRmsThresholds,
                             &sTdPkThresholds,
                             &sTimeDomain); 
    RestartFlag = 0;    
    iis2dh_swIrqDone = 1;
    break;   
//  case (SYSTICK_SW_PIN):
//    /* Time Domain Analysis */
//    break;
    
  default:
    break;
  }

}


/** @brief Condition Monitoring Initialization
  * @param None
  * @retval None
  */
static void InitPredictiveMaintenance(void)
{
  SetVibrationParam();
  
  /* Initializes the vibration parameters with default values */
  MotionSP_VibrationInit();  

//  /* Configure the FIFO settings in according with others parammeters changed*/
//  MotionSP_ConfigFifo();
}




/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void __Error_Handler(void)
{
  /* USER CODE BEGIN ___Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */

  /* USER CODE END ___Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{ 
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
