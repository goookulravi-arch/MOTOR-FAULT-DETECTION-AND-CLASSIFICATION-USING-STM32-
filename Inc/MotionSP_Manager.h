/**
  ******************************************************************************
  * @file           : MotionSP_Manager.h
  * @author         : 
  * @version        : 
  * @date           : 
  * @brief          : Header for MotionSP_Manager.c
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef _MOTIONSP_MANAGER_H_
#define _MOTIONSP_MANAGER_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "MotionSP_Threshold.h"  
#include "MotionSP.h"

/** @addtogroup Projects
  * @{
  */

/** @addtogroup DEMONSTRATIONS Demonstrations
  * @{
  */

/** @addtogroup PREDICTIVE_MAINTENANCE_SRV Predictive Maintenance Service UART
  * @{
  */

/** @addtogroup MOTIONSP_MANAGER Motion Signal Processing Manager
  * @{
  */

/** @addtogroup MOTIONSP_MANAGER_EXPORTED_DEFINES Motion Signal Processing Manager Exported Defines
  * @{
  */
#define UART_TD_TIME_SENDING    10       //!< Time to send the Time Domain results in ms
#define MOTIONSP_PARAMETER_NRMAX    10

/**
  * @}
  */
  

/** @addtogroup MOTIONSP_MANAGER_EXPORTED_TYPES Motion Signal Processing Manager Exported Types
  * @{
  */ 
    
/**
 * @brief  Arrays for Subranges
 */
typedef struct {
  float AXIS_X[SUBRANGE_MAX];   //!< X Array Subrange datatype
  float AXIS_Y[SUBRANGE_MAX];   //!< Y Array Subrange datatype
  float AXIS_Z[SUBRANGE_MAX];   //!< Z Array Subrange datatype
} sSubrange_t;    

/**
  * @}
  */


/**
 * @brief  Struct for Accelerometer parameters
 */
typedef struct
{
  /* Accelerometer Internal High Pass Filter  */
  uint8_t hw_hpf_cut;
  /* Accelerometer ODR in Hz */
  uint16_t AccOdr;
  /* FIFO ODR in Hz */
  uint16_t FifoOdr;
  /* Accelerometer full scale in g */
  uint16_t fs;
  /* Accelerometer full size to configure */
  uint16_t AccFifoSize;
} sAccelerometer_Parameter_t;










/** @addtogroup MOTIONSP_MANAGER_EXPORTED_FUNCTIONS Motion Signal Processing Manager Exported Functions
 * @{
 */
void MotionSP_VibrationInit(void);  
void MotionSP_Vibration_manager_init(sMotionSP_Parameter_t *pMotionSP_Parameters, uint8_t DoReInit);
void MotionSP_Vibration_Param_Default(sMotionSP_Parameter_t *pMotionSP_Parameters);
void MotionSP_CreateAccCircBuffer(sCircBuffer_t *pCircBuff, SensorVal_f_t buffType);
void MotionSP_SetDefaultVibrationParam(void);
void MotionSP_VibrationAnalysis(void);
void MotionSP_Vibration_manager_run(sMotionSP_Parameter_t *pMotionSP_Parameters);
void MotionSP_FrequencyDomainProcess(void);
void MotionSP_FFT_All_Axes(void);
void MotionSP_evalMaxAmplitudeRange (float *pfftCmplxMagAxis,
                                     uint16_t subrange,
                                     float *SR_Amplitude,
                                     float *SR_Bin_Value);

void MotionSP_TimeDomainAlarmInit (sTimeDomainAlarm_t *pTdAlarm,
                                   sAcceleroParam_t *pTimeDomainVal,
                                   sTimeDomainThresh_t *pTdRmsThreshold,
                                   sTimeDomainThresh_t *pTdPkThreshold);

void MotionSP_TimeDomainAlarm (sTimeDomainAlarm_t *pTdAlarm,
                               sAcceleroParam_t *pTimeDomainVal,
                               sTimeDomainThresh_t *pTdRmsThreshold,
                               sTimeDomainThresh_t *pTdPkThreshold,
                               sAcceleroParam_t *pTimeDomain);

void MotionSP_FreqDomainAlarmInit (float **pWarnThresh,
                                   float **pAlarmThresh,
                                   sFreqDomainAlarm_t *pTHR_Fft_Alarms,
                                   uint8_t subrange_num);

void MotionSP_FreqDomainAlarm (sSubrange_t *pSRAmplitude,
                               float *pFDWarnThresh,
                               float *pFDAlarmThresh,
                               uint8_t subrange_num, 
                               sSubrange_t *pTHR_Check, 
                               sFreqDomainAlarm_t *pTHR_Fft_Alarms);

void MotionSP_TotalStatusAlarm(sTimeDomainAlarm_t *pTdAlarm,
                               sFreqDomainAlarm_t *pTHR_Fft_Alarms,
                               uint8_t subrange_num,
                               Alarm_Type_t *pTotalTDAlarm,
                               Alarm_Type_t *pTotalFDAlarm);


void MotionSP_Accelero_Get_Axis(void);
uint8_t MotionSP_Accelero_MeasurementInit(void);
static uint8_t MotionSP_Acc_ODR_Measuring(sAcceleroODR_t *pAcceleroODR);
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
	
#ifdef __cplusplus
}
#endif

#endif /* _MOTIONSP_MANAGER_H_ */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
