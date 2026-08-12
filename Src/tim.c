/**
  ******************************************************************************
  * File Name          : TIM.c
  * Description        : This file provides code for the configuration
  *                      of the TIM instances.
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

/* Includes ------------------------------------------------------------------*/
#include "tim.h"

/* USER CODE BEGIN 0 */

 uint16_t duty1=0;
/* Captured Values */
uint32_t               uwIC2Value1 = 0;
uint32_t               uwIC2Value2 = 0;
uint32_t               uwDiffCapture = 0;

/* Capture index */
uint16_t               uhCaptureIndex = 0;
/* Frequency Value */

uint32_t data_tick=0;
extern uint32_t hARR;
extern uint8_t PWM_State;
extern uint16_t PWM12_pulse;
extern uint16_t PWM_pulse;
extern bool Max_Pulse;
extern uint32_t data_tick;
extern uint8_t process;
extern uint8_t data_req_num;
extern uint8_t Duty_Computation_Done;
extern uint8_t calibration;
extern uint8_t data_request;
uint32_t uwDutyCycle_actual;
extern __IO uint32_t uwIC2Value;
extern __IO uint32_t TACH_uwIC2Value;
extern __IO uint32_t TACH_uwDutyCycle;
extern __IO uint32_t TACH_uwDutyCycle_actual;
extern __IO uint16_t TACH_uwFrequency;

extern void __Error_Handler(void);
uint32_t uwDutyCycle_previous;
extern uint32_t uwFrequency;

/* USER CODE END 0 */

TIM_HandleTypeDef    htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* TIM1 init function */
void TIM1_Init(void)
{
   
/* Timer Input Capture Configuration Structure declaration */
TIM_IC_InitTypeDef       sConfig;

/* Slave configuration structure */
TIM_SlaveConfigTypeDef   sSlaveConfig;


  htim1.Instance               =TIM1;
  htim1.Init.Period            = 0xFFFF;
  htim1.Init.Prescaler         = 0;
  htim1.Init.ClockDivision     = 0;
  htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim1.Init.RepetitionCounter = 0;
  
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    __Error_Handler();
  }
  
  if (HAL_TIM_IC_Init(&htim1) != HAL_OK)
  {
    /* Initialization Error */
    __Error_Handler();
  }

  /*##-2- Configure the Input Capture channels ###############################*/
  /* Common configuration */
  sConfig.ICPrescaler = TIM_ICPSC_DIV1;
  sConfig.ICFilter = 0;

  /* Configure the Input Capture of channel 1 */
  sConfig.ICPolarity = TIM_ICPOLARITY_FALLING;
  sConfig.ICSelection = TIM_ICSELECTION_INDIRECTTI;
  if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfig, TIM_CHANNEL_1) != HAL_OK)
  {
    /* Configuration Error */
    __Error_Handler();
  }

  /* Configure the Input Capture of channel 2 */
  sConfig.ICPolarity = TIM_ICPOLARITY_RISING;
  sConfig.ICSelection = TIM_ICSELECTION_DIRECTTI;
  if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfig, TIM_CHANNEL_2) != HAL_OK)
  {
    /* Configuration Error */
    __Error_Handler();
  }
  /*##-3- Configure the slave mode ###########################################*/
  /* Select the slave Mode: Reset Mode  */
  sSlaveConfig.SlaveMode        = TIM_SLAVEMODE_RESET;
  sSlaveConfig.InputTrigger     = TIM_TS_TI2FP2;
  sSlaveConfig.TriggerPolarity  = TIM_TRIGGERPOLARITY_NONINVERTED;
  sSlaveConfig.TriggerPrescaler = TIM_TRIGGERPRESCALER_DIV1;
  sSlaveConfig.TriggerFilter    = 0;
  if (HAL_TIM_SlaveConfigSynchronization(&htim1, &sSlaveConfig) != HAL_OK)
  {
    /* Configuration Error */
    __Error_Handler();
  }

  /*##-4- Start the Input Capture in interrupt mode ##########################*/
  if (HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_2) != HAL_OK)
  {
    /* Starting Error */
    __Error_Handler();
  }

  /*##-5- Start the Input Capture in interrupt mode ##########################*/
  if (HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1) != HAL_OK)
  {
    /* Starting Error */
    __Error_Handler();
  }
}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
 void TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 29;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65536;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    __Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
  {
    __Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_RESET;
  sSlaveConfig.InputTrigger = TIM_TS_TI2FP2;
  sSlaveConfig.TriggerPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sSlaveConfig.TriggerFilter = 0;
  if (HAL_TIM_SlaveConfigSynchronization(&htim2, &sSlaveConfig) != HAL_OK)
  {
    __Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    __Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sConfigIC.ICSelection = TIM_ICSELECTION_INDIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    __Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    __Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/* TIM3 init function */
void TIM3_Init(void)
{
   TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = hARR;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    __Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    __Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 2000;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    __Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */
 __HAL_TIM_ENABLE_IT(&htim3, TIM_IT_UPDATE);
  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}


/* TIM1 MSP init function */
void HAL_TIM_Base_MspInit(TIM_HandleTypeDef* tim_baseHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct;
  if(tim_baseHandle->Instance==TIM1)
  {
  /* USER CODE BEGIN TIM1_MspInit 0 */

  /* USER CODE END TIM1_MspInit 0 */
    /* TIM1 clock enable */
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**TIM1 GPIO Configuration    
    PA9     ------> TIM1_CH2 
    */
    GPIO_InitStruct.Pin = PWM_FROM_FPGA_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(PWM_FROM_FPGA_GPIO_Port, &GPIO_InitStruct);

    /* TIM1 interrupt Init */
    HAL_NVIC_SetPriority(TIM1_CC_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM1_CC_IRQn);
  /* USER CODE BEGIN TIM1_MspInit 1 */

  /* USER CODE END TIM1_MspInit 1 */
  }
  else if(tim_baseHandle->Instance==TIM2)
  {
  /* USER CODE BEGIN TIM2_MspInit 0 */

  /* USER CODE END TIM2_MspInit 0 */
    /* Peripheral clock enable */
    __HAL_RCC_TIM2_CLK_ENABLE();  
    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**TIM2 GPIO Configuration    
    PB3     ------> TIM2_CH2 
    */
    GPIO_InitStruct.Pin = TACHO_FAN_MCU_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(TACHO_FAN_MCU_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN TIM2_MspInit 1 */
    /* TIM1 interrupt Init */
    HAL_NVIC_SetPriority(TIM2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
  /* USER CODE END TIM2_MspInit 1 */
  }

}


/* TIM3 NVIC MSP init function */

void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef* tim_pwmHandle)
{

  if(tim_pwmHandle->Instance==TIM3)
  {
  /* USER CODE BEGIN TIM3_MspInit 0 */

  /* USER CODE END TIM3_MspInit 0 */
    /* TIM3 clock enable */
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* TIM3 interrupt Init */
    HAL_NVIC_SetPriority(TIM3_IRQn, 1, 1);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
  /* USER CODE BEGIN TIM3_MspInit 1 */

  /* USER CODE END TIM3_MspInit 1 */
  }
}

/* TIM3 GPIO MSP init function */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef* timHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(timHandle->Instance==TIM3)
  {
  /* USER CODE BEGIN TIM3_MspPostInit 0 */

  /* USER CODE END TIM3_MspPostInit 0 */
  
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**TIM3 GPIO Configuration    
    PA7-----------> TIM3_CH2 */
    
    GPIO_InitStruct.Pin = PWM_TO_FAN_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(PWM_TO_FAN_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN TIM3_MspPostInit 1 */

  /* USER CODE END TIM3_MspPostInit 1 */
  }
}



/* TIM3 DeInit function */

void HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef* tim_baseHandle)
{

  if(tim_baseHandle->Instance==TIM1)
  {
  /* USER CODE BEGIN TIM1_MspDeInit 0 */

  /* USER CODE END TIM1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM1_CLK_DISABLE();
  
    /**TIM1 GPIO Configuration    
    PA9     ------> TIM1_CH2 
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9);

  /* USER CODE BEGIN TIM1_MspDeInit 1 */

  /* USER CODE END TIM1_MspDeInit 1 */
  }
  
    if(tim_baseHandle->Instance==TIM2)
  {
  /* USER CODE BEGIN TIM1_MspDeInit 0 */

  /* USER CODE END TIM1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM2_CLK_DISABLE();
  
    /**TIM1 GPIO Configuration    
    PA9     ------> TIM1_CH2 
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_3);

  /* USER CODE BEGIN TIM1_MspDeInit 1 */

  /* USER CODE END TIM1_MspDeInit 1 */
  }
  
}


/* TIM3 PWM DeInit function */

void HAL_TIM_PWM_MspDeInit(TIM_HandleTypeDef* tim_pwmHandle)
{

  if(tim_pwmHandle->Instance==TIM3)
  {
  /* USER CODE BEGIN TIM3_MspDeInit 0 */

  /* USER CODE END TIM3_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM3_CLK_DISABLE();
  /* USER CODE BEGIN TIM3_MspDeInit 1 */

  /* USER CODE END TIM3_MspDeInit 1 */
  }
} 

/* USER CODE BEGIN 1 */
/* TIM1 Input Capture start function */

void TIM1_IC_START(TIM_HandleTypeDef *htim)
{
  TIMx_IC_Start(htim,TIM_CHANNEL_2);
  TIMx_IC_Start(htim,TIM_CHANNEL_1); 
}


/* TIM1 Input Capture stop function */

void TIM1_IC_STOP(TIM_HandleTypeDef *htim)
{
  TIMx_IC_Stop(htim,TIM_CHANNEL_2);
  TIMx_IC_Stop(htim,TIM_CHANNEL_1);  
}



/* USER CODE BEGIN 1 */
/* TIM2 Input Capture start function */

void TIM2_IC_START(TIM_HandleTypeDef *htim)
{
  TIMx_IC_Start(htim,TIM_CHANNEL_2);
  TIMx_IC_Start(htim,TIM_CHANNEL_1); 
}


/* TIM2 Input Capture stop function */

void TIM2_IC_STOP(TIM_HandleTypeDef *htim)
{
  TIMx_IC_Stop(htim,TIM_CHANNEL_2);
  TIMx_IC_Stop(htim,TIM_CHANNEL_1);  
}


void TIMx_IC_Start(TIM_HandleTypeDef *htim,uint32_t TIM_CHANNEL_x)
{
    if(HAL_TIM_IC_Start_IT(htim, TIM_CHANNEL_x) != HAL_OK)
  {
    /* Starting Error */
    __Error_Handler();
  }
}


void TIMx_IC_Stop(TIM_HandleTypeDef *htim,uint32_t TIM_CHANNEL_x)
{
    if(HAL_TIM_IC_Stop_IT(htim, TIM_CHANNEL_x) != HAL_OK)
  {
    /* Starting Error */
    __Error_Handler();
  }
}


/* TIM1 Input Capture callback function */

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if(htim->Instance==TIM1)
  {
    Duty_Computation_Done=0;
    if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2)
    {
      /* Get the Input Capture value */
      uwIC2Value = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
      
      if (uwIC2Value != 0)
      {
        /* Duty cycle computation */
        uwDutyCycle_actual = ((HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1)) * 100) / uwIC2Value;
        
        /* uwFrequency computation
        TIM1 counter clock = (RCC_Clocks.HCLK_Frequency) */
        uwFrequency = (HAL_RCC_GetHCLKFreq()/(htim1.Init.Prescaler+1))  / uwIC2Value;
      }
      else
      {
        uwDutyCycle_actual = 0;
        uwFrequency = 0;
      }
      
      Duty_Computation_Done=1;      
    }
    PWM_pulse++;       
    if(PWM_pulse>40)
    { 
      PWM_pulse=0;   
      
      if(uwDutyCycle_actual!=uwDutyCycle_previous)
      {
        uwDutyCycle_previous=uwDutyCycle_actual;
        process = process==PWM_RESET ? PWM_SET_FIRST : PWM_SET;
      } 
      
       if(process==PWM_SET)
          { 
            if(uwDutyCycle_actual<20)
            {                 
              htim3.Instance->CCR2=1;  
              process=PWM_CONFIGURED;
            }
            else
            {
              duty1=(uint16_t)((htim3.Instance->ARR)*(uint16_t)uwDutyCycle_actual/100);
              htim3.Instance->CCR2=duty1; 
              HAL_TIM_PWM_Start_IT(&htim3,TIM_CHANNEL_2);
              process=PWM_CONFIGURED;
              PWM_State=PWM_RUNNING; 
            }            
          }
          else if(process==PWM_RESET)
          {
            htim3.Instance->CCR2=0;
            HAL_TIM_PWM_Stop_IT(&htim3,TIM_CHANNEL_2);
            process=PWM_CONFIGURED;
            PWM_State=PWM_STOP;                       
          }
          else
          {
            if(uwDutyCycle_actual<20)
            { 
              htim3.Instance->CCR2=100;
              process=PWM_CONFIGURED;
              PWM_State=PWM_RUNNING;
            }
            else
            {
              duty1=(uint16_t)((htim3.Instance->ARR)*(uint16_t)uwDutyCycle_actual/100);
              htim3.Instance->CCR2=duty1; 
              process=PWM_CONFIGURED;
              PWM_State=PWM_RUNNING;
            }
            
              HAL_TIM_PWM_Start_IT(&htim3,TIM_CHANNEL_2);
          } 
      
      Max_Pulse=true;
    } 
  }
  else if(htim->Instance==TIM2)
  {
    if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2)
    {
   
      /* Get the Input Capture value */
      TACH_uwIC2Value = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
      
      if (TACH_uwIC2Value != 0)
      {
        /* Duty cycle computation */
        TACH_uwDutyCycle_actual = ((HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1)) * 100) / TACH_uwIC2Value;
        
        /* uwFrequency computation
        TIM2 counter clock = (RCC_Clocks.HCLK_Frequency) */
        TACH_uwFrequency = (HAL_RCC_GetHCLKFreq()/(htim2.Init.Prescaler+1)) / TACH_uwIC2Value;
      
      }
      else
      {
        uwDutyCycle_actual = 0;
        uwFrequency = 0;
      }
    }
  }
}


/* TIM3 Autoreload interrupt callback function */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{

  if(htim==&htim3)
  {
     
    data_tick++;  
  }
}


/******************************************************************************
                            FAN PWM Update
*******************************************************************************/

void PWM_Duty_Update (void)
{
     TIM1_IC_START(&htim1); 
      
      while(Max_Pulse==false)
      {
        
      }
      Max_Pulse=false;
            
//          if(process==PWM_SET)
//          { 
//            if(uwDutyCycle_actual<20)
//            {                 
//              htim3.Instance->CCR2=1;  
//              process=PWM_CONFIGURED;
//            }
//            else
//            {
//              duty1=(uint16_t)((htim3.Instance->ARR)*(uint16_t)uwDutyCycle_actual/100);
//              htim3.Instance->CCR2=duty1; 
//              HAL_TIM_PWM_Start_IT(&htim3,TIM_CHANNEL_2);
//              process=PWM_CONFIGURED;
//              PWM_State=PWM_RUNNING; 
//            }            
//          }
//          else if(process==PWM_RESET)
//          {
//            htim3.Instance->CCR2=0;
//            HAL_TIM_PWM_Stop_IT(&htim3,TIM_CHANNEL_2);
//            process=PWM_CONFIGURED;
//            PWM_State=PWM_STOP;                       
//          }
//          else
//          {
//            if(uwDutyCycle_actual<20)
//            { 
//              htim3.Instance->CCR2=1000;
//              process=PWM_CONFIGURED;
//              PWM_State=PWM_RUNNING;
//            }
//            else
//            {
//              duty1=(uint16_t)((htim3.Instance->ARR)*(uint16_t)uwDutyCycle_actual/100);
//              htim3.Instance->CCR2=duty1; 
//              process=PWM_CONFIGURED;
//              PWM_State=PWM_RUNNING;
//            }
//            
//              HAL_TIM_PWM_Start_IT(&htim3,TIM_CHANNEL_2);
//          }
            
 TIM1_IC_STOP(&htim1);
}




uint32_t Get_Time (void)
{
  return data_tick;
}

/* USER CODE END 1 */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
