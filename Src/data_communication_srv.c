/**
  ******************************************************************************
  * @file           : data_communication_srv.c
  * @author         : 
  * @version        : V 1.0.0
  * @date           :04-July-2019
  * @brief          :This file provides a set of functions needed to manage the
  *                  accelerometer sensor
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
#include "data_communication_srv.h"
#include <stdlib.h>

/** @addtogroup Projects
  * @{
  */

/** @addtogroup DEMONSTRATIONS Demonstrations
  * @{
  */

/** @addtogroup PREDICTIVE_MAINTENANCE_SRV Predictive Maintenance Service UART
  * @{
  */

/** @addtogroup DATA_COMM_SRV Service Data Communication
  * @{
  */

/** @addtogroup DATA_COMM_SRV_PRIVATE_CONSTANTS Service Data Communication Private Constants
  * @brief    This file includes Signal Processing interface functions 
  * @{
  */

/**
  * @}
  */

/** @addtogroup DATA_COMM_SRV_PRIVATE_VARIABLES Service Data Communication Private Variables
  * @{
  */

uint8_t SrvUartTxBuffer[SRV_UART_BUFFER_SIZE];
uint8_t SrvUartRxBuffer[SRV_UART_BUFFER_SIZE];
uint8_t TimeDomainHeaderIsSent = 0;
uint8_t SrvUartRxFilled;

/**
  * @}
  */
    
/** @addtogroup DATA_COMM_SRV_PRIVATE_CONSTANTS Service Data Communication Private Constants
  * @{
  */
    
const char * STATUS_THRESH[] = {
  "  GOOD  ",
  " WARNING",
  "  ALARM ",
  "NO_ALARM",
};

/**
  * @}
  */

/** @addtogroup DATA_COMM_SRV_IMPORTED_VARIABLES Service Data Communication Imported Variables
  * @{
  */

extern SensorAxes_f_t AcceleroValue;
extern sAxesMagBuff_t AccAxesAvgMagBuff;            //!< Array for storing accelerometer magnitude average values
extern sSubrange_t SRAmplitude;
extern sSubrange_t SRBinVal;
extern sAcceleroParam_t sTimeDomain;
extern sSumCnt_t AccSumCnt;
extern sSubrange_t THR_Amplitude;
extern sSubrange_t THR_Check;
extern float Filter_Params[FFT_SIZE_MAX];
extern uint16_t accCircBuffIndexForFft;
extern uint8_t accCircBuffIndexWaitForOvf;
extern sMotionSP_Parameter_t MotionSP_Parameters;
extern __IO uint16_t   TACH_uwFrequency;
/**
  * @}
  */

/** @addtogroup DATA_COMM_SRV_PRIVATE_CONSTANTS Service Data Communication Private Constants
  * @{
  */

/* Store the default STEVAL_IDP005V1 parameters in MCU flash */

#if defined (__ICCARM__)    /* IAR Compiler */
  static const sMotionSP_Parameter_t MotionSP_DefaultParameters@((uint32_t)0x08004000) = {
#elif defined (__CC_ARM)    /* ARM Compiler */
  static const sMotionSP_Parameter_t MotionSP_DefaultParameters __attribute__( (at((uint32_t)0x08004000) ) ) = {
#elif defined (__GNUC__)    /* GNU Compiler */
  static const sMotionSP_Parameter_t MotionSP_DefaultParameters = {
#else
  #error "Toolchain not supported"
#endif
  
  SIZE_DEFAULT,
  OVL_DEFAULT,
  TACQ_DEFAULT,
  TAU_DEFAULT,
  SUBRANGE_DEFAULT,
  WINDOW_DEFAULT,
  TD_DEFAULT,
  ACC_SEND_TIME_SAMPLING,
};

#if defined (__ICCARM__)    /* IAR Compiler */
#pragma required=MotionSP_DefaultParameters
#endif

/**
 * @}
 */



/**
  * @brief Send by UART the Accelerometer data every ACC_SEND_TIME_SAMPLING millisecond
  * @return None
*/
void Accelero_UartDataSend(void)
{
  #define convFact  (G_CONV/1000)
  static uint32_t userTick = 0;
  uint8_t measureUnit[] = "m/S2";
  
  if ( (BSP_GetTick() - userTick) >= ACC_SEND_TIME_SAMPLING ) {
    
    userTick = BSP_GetTick();
    
    // Send data via uart if possible
    if((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) != HAL_UART_STATE_BUSY_TX) {
      
      sprintf((char *)SrvUartTxBuffer, "%8d | X:%7.3f %s | Y:%7.3f %s | Z:%7.3f %s \r\n",\
        userTick, \
          AcceleroValue.AXIS_X*convFact, measureUnit, \
            AcceleroValue.AXIS_Y*convFact, measureUnit, \
              AcceleroValue.AXIS_Z*convFact, measureUnit);
      HAL_UART_Transmit_DMA(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer));
    }
  }
}

/**
  *  @brief Brief description
  *  
  *  @param [in] pAmplitude    Description for pAmplitude
  *  @param [in] pBinAmplitude Description for pBinAmplitude
  *  @param [in] SubSize       Description for SubSize
  *  @return Return description
  *  
  *  @details More details
  */

void TD_Thresholds_DataSend(sTimeDomainAlarm_t *pTdAlarm,
                            sAcceleroParam_t *pTimeDomainVal)
{
  while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
  strcpy((char *)SrvUartTxBuffer, "\r\n*** TIME DOMAIN ACC PEAK THRESHOLDS STATUS X-Y-Z ***\r\n");
  HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer),SRV_UART_TIMEOUT_MAX);
 
    // Send data via uart if possible
    while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
    strcpy((char *)SrvUartTxBuffer, "\r\n| ");
    strcat((char *)SrvUartTxBuffer, STATUS_THRESH[(uint8_t)pTdAlarm->PK_STATUS_AXIS_X]);
    strcat((char *)SrvUartTxBuffer, " | ");
    strcat((char *)SrvUartTxBuffer, STATUS_THRESH[(uint8_t)pTdAlarm->PK_STATUS_AXIS_Y]);
    strcat((char *)SrvUartTxBuffer, " | ");
    strcat((char *)SrvUartTxBuffer, STATUS_THRESH[(uint8_t)pTdAlarm->PK_STATUS_AXIS_Z]);
    strcat((char *)SrvUartTxBuffer, " | ");
   HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer),SRV_UART_TIMEOUT_MAX);
   
   sprintf((char *)SrvUartTxBuffer, "\r\n|%8.3f  |%8.3f  |%8.3f  |\r\n",\
     pTimeDomainVal->AccPeak.AXIS_X,\
       pTimeDomainVal->AccPeak.AXIS_Y,\
         pTimeDomainVal->AccPeak.AXIS_Z);
    HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer),SRV_UART_TIMEOUT_MAX);
}

/**
  *  @brief Brief description
  *  
  *  @param [in] pAmplitude    Description for pAmplitude
  *  @param [in] pBinAmplitude Description for pBinAmplitude
  *  @param [in] SubSize       Description for SubSize
  *  @return Return description
  *  
  *  @details More details
  */
void FD_Thresholds_DataSend(uint8_t subrange_num,
                            sSubrange_t *SRBinVal,
                            sFreqDomainAlarm_t *pFdAlarm,
                            sSubrange_t *pFreqDomVal)
{
  float BinFreqStep;  
  BinFreqStep = (AcceleroODR.Frequency/2)/magSize;
  while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
  strcpy((char *)SrvUartTxBuffer, "\r\n*** FREQUENCY DOMAIN THRESHOLDS STATUS ON SUBRANGE vs X-Y-Z ***\r\n");
  HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
 
  for(int i=0; i<subrange_num; i++)
  {
    // Send data via uart if possible
    while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
    strcpy((char *)SrvUartTxBuffer, "\r\n|     ");
    strcat((char *)SrvUartTxBuffer, STATUS_THRESH[(uint8_t)pFdAlarm->STATUS_AXIS_X[i]]);
    strcat((char *)SrvUartTxBuffer, "      |    ");
    strcat((char *)SrvUartTxBuffer, STATUS_THRESH[(uint8_t)pFdAlarm->STATUS_AXIS_Y[i]]);
    strcat((char *)SrvUartTxBuffer, "      |    ");
    strcat((char *)SrvUartTxBuffer, STATUS_THRESH[(uint8_t)pFdAlarm->STATUS_AXIS_Z[i]]);
    strcat((char *)SrvUartTxBuffer, "      |    ");
   HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer),1000);
   
   sprintf((char *)SrvUartTxBuffer, "\r\n|%7.2f  |%8.3f |%7.2f |%8.3f |%7.2f |%8.3f |\r\n",\
     SRBinVal->AXIS_X[i]*BinFreqStep,\
       pFreqDomVal->AXIS_X[i],\
         SRBinVal->AXIS_Y[i]*BinFreqStep,\
           pFreqDomVal->AXIS_Y[i],\
             SRBinVal->AXIS_Z[i]*BinFreqStep,\
               pFreqDomVal->AXIS_Z[i]);
    HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer),1000);
  }
}

/**
  *  @brief Brief description
  *  
  *  @param [in] pAmplitude    Description for pAmplitude
  *  @param [in] pBinAmplitude Description for pBinAmplitude
  *  @param [in] SubSize       Description for SubSize
  *  @return Return description
  *  
  *  @details More details
  */
void Thresholds_DataSend(Alarm_Type_t *pTotalTDAlarm,
                         Alarm_Type_t *pTotalFDAlarm)
{
  while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
  strcpy((char *)SrvUartTxBuffer, "\r\n|################## TIME DOMAIN STATUS ####################\r\n");
  HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
     // Send data via uart if possible
    while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
    strcpy((char *)SrvUartTxBuffer, "\r\n|     ----------->");
    strcat((char *)SrvUartTxBuffer, STATUS_THRESH[(uint8_t)(*pTotalTDAlarm)]); 
    strcat((char *)SrvUartTxBuffer, "<-----------      |    \r\n");
   HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer),1000);
   
  while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
  strcpy((char *)SrvUartTxBuffer, "\r\n|################## FREQUENCY DOMAIN STATUS ###############\r\n");
  HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
     // Send data via uart if possible
    while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
    strcpy((char *)SrvUartTxBuffer, "\r\n|     ----------->");
    strcat((char *)SrvUartTxBuffer, STATUS_THRESH[(uint8_t)(*pTotalFDAlarm)]);
    strcat((char *)SrvUartTxBuffer, "<-----------      |    \r\n");
   HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer),1000);
}



void FFT_Result_DataSend(sAxesMagResults_t* FftResult)
{
  float BinFreqStep;
  
  BinFreqStep = (AcceleroODR.Frequency/2)/magSize;
  while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
  sprintf((char *)SrvUartTxBuffer,"\r\n FFT AVERAGE Number = %d \r\n\r\n",\
    AccAxesMagResults.X_FFT_AVG);
  HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
  
  sprintf((char *)SrvUartTxBuffer,"Max_Amplitudes  -> Xa:%7.3f| Ya:%7.3f| Za:%7.3f|\r\n",\
    FftResult->X_Value, FftResult->Y_Value, FftResult->Z_Value);
  HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
  
  sprintf((char *)SrvUartTxBuffer,"Bin_Frequencies -> Xf:%7.3f| Yf:%7.3f| Zf:%7.3f|\r\n",\
    FftResult->X_Index*BinFreqStep, FftResult->Y_Index*BinFreqStep, FftResult->Z_Index*BinFreqStep);
  HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
}

/**
  *  @brief Brief description
  *  
  *  @param [in] pAmplitude    Description for pAmplitude
  *  @param [in] pBinAmplitude Description for pBinAmplitude
  *  @param [in] SubSize       Description for SubSize
  *  @return Return description
  *  
  *  @details More details
  */
void FFT_SubRange_DataSend(sSubrange_t *pAmplitude, sSubrange_t *pBinAmplitude, uint8_t SubSize)
{
  float BinFreqStep;  
  BinFreqStep = (AcceleroODR.Frequency/2)/magSize;
  
    // Send Max Peak Time Domain Result values 
  while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
  strcpy((char *)SrvUartTxBuffer, "\r\n*** FFT SUBRANGE RESULTS ON THREE AXES X-Y-Z ***\r\n");
  HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
  
  for(int i=0; i<SubSize; i++) {
    // Send data via uart if possible
    while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
    sprintf((char *)SrvUartTxBuffer, "\r\n|%8.3f|%7.3f |%8.3f|%7.3f |%8.3f|%7.3f|\r\n",\
      pBinAmplitude->AXIS_X[i]*BinFreqStep,pAmplitude->AXIS_X[i],\
        pBinAmplitude->AXIS_Y[i]*BinFreqStep,pAmplitude->AXIS_Y[i],\
          pBinAmplitude->AXIS_Z[i]*BinFreqStep,pAmplitude->AXIS_Z[i]);
    HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
   HAL_Delay(10);
  
  }
}

void FFT_Array_DataSend(sAxesMagBuff_t *ArrayToSend, uint16_t ArraySize)
{
  
  static uint32_t userTick = 0;
  float BinFreqStep;
  
  BinFreqStep = (AcceleroODR.Frequency/2)/magSize;
  if ( (BSP_GetTick() - userTick) >= ACC_SEND_TIME_SAMPLING ) {
    userTick = BSP_GetTick();
    while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
    for(int i=0; i<ArraySize; i++) {
      sprintf((char *)SrvUartTxBuffer, "|%7.2f|%7.3f|%7.3f|%7.3f|\r\n", i*BinFreqStep, \
        ArrayToSend->AXIS_X[i], ArrayToSend->AXIS_Y[i], ArrayToSend->AXIS_Z[i]);
      HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
      HAL_Delay(10); /* work around for octave */
    }
  } 
}

/**
  * @brief Vibration Results
  * @return None
  */    
void SendVibrationResult(void) 
{
  // Send Accelerometer ARRAYs FFT average values 
  while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
  strcpy((char *)SrvUartTxBuffer, "\r\n*** FFT Spectral Analysis ***\r\n|binFreq|    Amplitude[m/s2]    |\r\n|  [Hz] |   X   |   Y   |   Z   |\r\n");
  HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
  FFT_Array_DataSend(&AccAxesAvgMagBuff, MotionSP_Parameters.size/2);

  // Send Accelerometer FFT Result values 
  while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
  strcpy((char *)SrvUartTxBuffer, "\r\n\r\n*** FFT Results ***\r\n");
  HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
  FFT_Result_DataSend(&AccAxesMagResults);
  
#if defined (SUBRANGE)
  // Send ARRAYs FFT Subrange Values just when is used SRV_UART
  FFT_SubRange_DataSend(&SRAmplitude, &SRBinVal,MotionSP_Parameters.subrange_num);
#endif
  // Send Max Peak Time Domain Result values 
  while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
  strcpy((char *)SrvUartTxBuffer, "\r\n*** Acceleration Time Domain Max Peak ***\r\n");
  HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
  SensorPk_DataSend(&sTimeDomain);
}

/**
  * @brief Brief description
  * 
  * @param [in] sTimeDomain Description for sTimeDomain
  * @return Return description
  *  
  * @details More details
  */
void SensorPk_DataSend(sAcceleroParam_t *sTimeDomain) {
  while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
  sprintf((char *)SrvUartTxBuffer,"\r\n| Xpk:%7.3f| Ypk:%7.3f| Zpk:%7.3f|\r\n",\
    sTimeDomain->AccPeak.AXIS_X,sTimeDomain->AccPeak.AXIS_Y,sTimeDomain->AccPeak.AXIS_Z);
  HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
}


/**
  * @brief Send by UART the Time Domain results inside the callback
  * @return None
*/
void TimeDomain_UartDataSend(sAcceleroParam_t *sTimeDomain)
{
  static uint32_t userTick = 0;
  uint32_t deltaTick;
  
  deltaTick = BSP_GetTick() - userTick;
  
  if ( deltaTick >= UART_TD_TIME_SENDING) {
    
    userTick = BSP_GetTick();
    
    // Send data via uart if possible
    if((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) != HAL_UART_STATE_BUSY_TX) {
      
      if(TimeDomainHeaderIsSent == 0) 
      {
        switch (MotionSP_Parameters.td_type) {
        case TD_SPEED:
          // print to screen the TimeDomain header
          strcpy((char *)SrvUartTxBuffer, "\r\n|     *** Time Domain Data ***     |\r\n|   Time   |   Speed RMS [mm/s]    |\r\n|   [ms]   |   X   |   Y   |   Z   |\r\n");
          HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer),SRV_UART_TIMEOUT_MAX);
          TimeDomainHeaderIsSent = 1;
          break;
        case TD_ACCELERO:
          // print to screen the TimeDomain header
          strcpy((char *)SrvUartTxBuffer, "\r\n|     *** Time Domain Data ***     |\r\n|   Time   |  Accelero RMS [m/s2]  |\r\n|   [ms]   |   X   |   Y   |   Z   |\r\n");
          HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer),SRV_UART_TIMEOUT_MAX);
          TimeDomainHeaderIsSent = 1;
          break;
        case TD_BOTH_TAU:
          // print to screen the TimeDomain header
          strcpy((char *)SrvUartTxBuffer, "\r\n|\t\t***  Time Domain Data ***\t\t|\r\n|   Time   |  Accelero RMS [m/s2]  |    Speed RMS [mm/s]   |\r\n|   [ms]   |   X   |   Y   |   Z   |   X   |   Y   |   Z   |\r\n");
          HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer),SRV_UART_TIMEOUT_MAX);
          TimeDomainHeaderIsSent = 1;
          break;
        default:
          break;
        }
      }
      else {
        
        switch (MotionSP_Parameters.td_type) {
        case TD_SPEED:
          sprintf((char *)SrvUartTxBuffer, "|%10lu|%7.3f|%7.3f|%7.3f|\n\r",\
            userTick,\
              sTimeDomain->SpeedRms.AXIS_X*1000,\
                sTimeDomain->SpeedRms.AXIS_Y*1000,\
                  sTimeDomain->SpeedRms.AXIS_Z*1000);    
          break;
        case TD_ACCELERO:
          sprintf((char *)SrvUartTxBuffer, "|%10lu|%7.3f|%7.3f|%7.3f|\n\r",\
            userTick,\
              sTimeDomain->AccRms.AXIS_X,\
                sTimeDomain->AccRms.AXIS_Y,\
                  sTimeDomain->AccRms.AXIS_Z);    
          break;
        case TD_BOTH_TAU:
          sprintf((char *)SrvUartTxBuffer, "|%10lu|%7.3f|%7.3f|%7.3f|%7.3f|%7.3f|%7.3f|\n\r",\
            userTick,\
              sTimeDomain->AccRms.AXIS_X,\
                sTimeDomain->AccRms.AXIS_Y,\
                  sTimeDomain->AccRms.AXIS_Z,\
                    sTimeDomain->SpeedRms.AXIS_X*1000,\
                      sTimeDomain->SpeedRms.AXIS_Y*1000,\
                        sTimeDomain->SpeedRms.AXIS_Z*1000);    
          break;
        default:
          break;
        }
        HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer),SRV_UART_TIMEOUT_MAX);
      }
    }
  }
}

void Temperature_Data_Send(float* STTS751_Temp)
{
   HAL_UART_Transmit(&hSrvUart, "\n\n\r Contact Temperature \t",\
   strlen((char *) "\n\r Contact Temperature\t"),SRV_UART_TIMEOUT_MAX);
 
   sprintf((char *)SrvUartTxBuffer, "%2.1f",STTS751_Temp[0]);

   
HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer),SRV_UART_TIMEOUT_MAX);

HAL_UART_Transmit(&hSrvUart,"Celsius degree\r\n", strlen((char *)"Celsius degree\r\n"),SRV_UART_TIMEOUT_MAX);

}

extern uint16_t Speed_RPM;
void Send_Speed (void)
{
  
  Speed_RPM=Get_FanSpeed(TACH_uwFrequency);
  
  HAL_UART_Transmit(&hSrvUart, "\n\n\r RPM SPPED \t",\
   strlen((char *)"\n\n\r RPM SPPED \t"),SRV_UART_TIMEOUT_MAX);
 
   sprintf((char *)SrvUartTxBuffer, "%4u",Speed_RPM);

   
HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer),SRV_UART_TIMEOUT_MAX);
 
}






/**
  * @}
  */

/**
  * @}
  */

/**
  * @}
  */

/**
  * @}
  */

/**
  * @}
  */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
