/**
 ******************************************************************************
 * @file    ..\Projects\Demonstrations\Predictive_Maintenance\Src\MotionSP_Manager.c
 * @author  Central LAB
 * @version V1.0.0
 * @date    24-Jan-2018
 * @brief   This file includes activity recognition interface functions
 ******************************************************************************
 * @attention
 *
 * <h2><center>&copy; COPYRIGHT(c) 2019 STMicroelectronics</center></h2>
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
#include "MotionSP_Manager.h"
#include "main.h"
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

/** @addtogroup MOTIONSP_MANAGER_IMPORTED_VARIABLES Motion Signal Processing Manager Imported Variables
  * @{
  */
    
    
    
uint8_t IIS2DH_Drdy = 0;
uint8_t IIS2DH_DataReading = 0;
uint8_t IsFirstTime = 1; 

SensorAxesRaw_t AcceleroAxesRaw;
extern uint8_t RestartFlag;
extern sMotionSP_Parameter_t MotionSP_Parameters;
extern sAcceleroParam_t sTimeDomain;
extern uint16_t magSize;
extern sAxesMagBuff_t AccAxesAvgMagBuff;        //!< Array for storing accelerometer magnitude average values
extern sAccelerometer_Parameter_t Accelerometer_Parameters;
extern void *ACCELERO_handle[];
extern void *TEMPERATURE_handle[];


/**
  * @}
  */

/** @addtogroup MOTIONSP_MANAGER_PRIVATE_VARIABLES Motion Signal Processing Manager Private Variables
  * @{
  */
sTimeDomainAlarm_t sTdAlarm;            //!< X-Y-Z STATUS ALARM for TimeDomain
sTimeDomainThresh_t sTdRmsThresholds;   //!< X-Y-Z ALARM Threshold for Speed RMS TimeDomain
sTimeDomainThresh_t sTdPkThresholds;    //!< X-Y-Z ALARM Threshold for Acc Peak TimeDomain
sAcceleroParam_t sTimeDomainVal;        //!< X-Y-Z parameter measured for TimeDomain  
uint8_t FinishAvgFlag;                  //!< Flag to monitor the FFT Timing
sAccAxesArray_t AccAxesArray_fftIn;
uint8_t fftIsEnabled;                   //!< flag to enable FFT computation
uint32_t StartTick = 0;
sSumCnt_t AccSumCnt;
float fftIn[FFT_SIZE_MAX];              //!< Array for input values for FFT
float fftOut[FFT_SIZE_MAX];             //!< Array for output values for the complex magnitude function
float Filter_Params[FFT_SIZE_MAX];
extern sSubrange_t SRAmplitude;                //!< X-Y-Z Threshold Amplitude Subrange Arrays
extern sSubrange_t SRBinVal;                   //!< X-Y-Z Threshold Bin Frequency Subrange Arrays
extern sSubrange_t THR_Amplitude;              //!< X-Y-Z Threshold Amplitude Subrange Arrays
extern sSubrange_t THR_Check;                  //!< X-Y-Z Amplitude subranges Values that exceed thresholds
extern sFreqDomainAlarm_t THR_Fft_Alarms;      //!< X-Y-Z Frequency domain Subranges Status   
extern void __Error_Handler(void);
/**
  * @}
  */
	
/** @addtogroup MOTIONSP_MANAGER_PRIVATE_FUNCTIONS Motion Signal Processing Manager Private Functions
  * @{
  */


/**
  * @brief  Init the Accelerometer Settings and MotionSP Vibration parameters
  *         using the default values from MotionSP_Config.h & PREDMNT1_config.h         
  * @param  None
  * @return None
  */   
void MotionSP_SetDefaultVibrationParam(void)
{ 

  /* Set default parameters for accelerometer */
  Accelerometer_Parameters.hw_hpf_cut = SENSOR_HPF_CUT_VALUE;
  Accelerometer_Parameters.AccOdr     = SENSOR_ACC_ORD_VALUE;
  Accelerometer_Parameters.fs         = SENSOR_ACC_FS_DEFAULT;

  /* Set default parameters for MotionSP library */
  MotionSP_Parameters.size              = SIZE_DEFAULT;
  MotionSP_Parameters.tau1              = TAU_DEFAULT;
  MotionSP_Parameters.window            = WINDOW_DEFAULT;
  MotionSP_Parameters.td_type           = TD_DEFAULT;
  MotionSP_Parameters.tacq              = TACQ_DEFAULT;
  MotionSP_Parameters.ovl               = OVL_DEFAULT;
  MotionSP_Parameters.subrange_num      = SUBRANGE_DEFAULT;
}




/**
  * @brief  Init the MotionSP Vibration parameters
  * @param  None
  * @return None
  */ 
void MotionSP_VibrationInit(void)
{
 
  if ((MotionSP_Parameters.size) <= FFT_SIZE_MAX) 
  {

    // Reset the real accelero ODR value
    memset((void *)(&AcceleroODR), 0x00, sizeof(sAcceleroODR_t));
    // Reset the accelero circular buffer
    memset((void *)(&AccCircBuffer), 0x00, sizeof(sCircBuffer_t)); 
 
    // Set the initial position of the accelero circular buffer
    AccCircBuffer.IdPos = (uint16_t)(-1);

    /* Create circular buffer and initialize result variables */
    AccCircBuffer.Size = (uint16_t)((float)(MotionSP_Parameters.size*(((float)CIRC_BUFFER_RATIO)/10)));
    
    magSize = MotionSP_Parameters.size/2;

    // Reset the TimeDomain parameter values
    memset((void *)(&sTimeDomain), 0x00, sizeof(sAcceleroParam_t));
    
    // Reset the counters of the number of sums about the calculation of the average
    memset((void *)(&AccSumCnt), 0x00, sizeof(sSumCnt_t));  

   MotionSP_SetWindFiltArray(Filter_Params, MotionSP_Parameters.size, (Filt_Type_t)MotionSP_Parameters.window);

    /* Reset the flag to enable the first FFT computation */
    fftIsEnabled = 0;

    arm_rfft_fast_init_f32(&fftS, MotionSP_Parameters.size);

    /* It is the minimum value to do the first FFT */
    accCircBuffIndexForFft = MotionSP_Parameters.size - 1;

    FinishAvgFlag = 0;
    RestartFlag = 1;    
  }

}

uint8_t MotionSP_Accelero_MeasurementInit(void) {
  
  uint8_t retValue = 1;
//  SensorAxesRaw_t AcceleroAxesRaw;
  extern uint16_t startS;

  
  // Set ODR
  BSP_ACCELERO_Set_ODR_Value( ACCELERO_handle[IIS2DH_X_0], Accelerometer_Parameters.AccOdr);
  
  // Set Full-Scale
  BSP_ACCELERO_Set_FS_Value( ACCELERO_handle[IIS2DH_X_0], Accelerometer_Parameters.fs );
  
  // Set HPF
  if ((Accelerometer_Parameters.hw_hpf_cut<<4) != NONE_HPF) {
    BSP_ACCELERO_Write_Reg( ACCELERO_handle[IIS2DH_X_0], IIS2DH_CTRL_REG2, (uint8_t)IIS2DH_HPF_NORM_MODE | (uint8_t)(Accelerometer_Parameters.hw_hpf_cut<<4) | (uint8_t)IIS2DH_FDS_ENABLED );
  }
  else {
    BSP_ACCELERO_Write_Reg( ACCELERO_handle[IIS2DH_X_0], IIS2DH_CTRL_REG2, 0x00 );
  }
    /* Turn-on time delay */
  HAL_Delay(40);
  
  /* Evaluate the real accelerometer ODR **********************************/
  uint8_t iteration = 0;
  do {
    retValue = MotionSP_Acc_ODR_Measuring(&AcceleroODR);
    
    iteration++;
    
    if ( retValue == 0 ) { /* success */
      
      while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
      sprintf((char *)SrvUartTxBuffer, "IIS2DH (Accelerometer): real ODR %.2f Hz\n\r\n\r", AcceleroODR.Frequency);
      HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
    }
    else { /* error */
      
      while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
      strcpy((char *)SrvUartTxBuffer, "Error with ODR measuring!\n\r\n\r");
      HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
      
      while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
      strcpy((char *)SrvUartTxBuffer, "Please, press reset button!\n\r\n\r");
      HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
      
//      while(1);
    }
  } while( (retValue != 0) && (iteration < 3) );
  /************************************************************************/
  
  if (retValue == 0) {
    
#if defined(SEND_ONLY_AXIS)
    // wait while the UART is transmitting
    while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
    strcpy((char *)SrvUartTxBuffer, "\n\r\n\rStart saving log within 5s...\n\r\n\r");
    HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
    HAL_Delay(50);
#endif
    
  /* Enable data reading by accelerometer *********************************/
  
  /*** Safe IIS2DH interrupt disable ***/
    
  BSP_ACCELERO_Disable_INT1();
 
  /************************************/
  
  IIS2DH_Drdy = 0;
  IIS2DH_DataReading = 1;
  IsFirstTime = 1;
  startS = 0;
  /*** Safe IIS2DH interrupt enable ***/
  
  BSP_ACCELERO_Enable_INT1();
  
  /************************************/

  /************************************************************************/ 
  }
  
  return retValue;
}


/**
  * @brief Brief
  * @param [in] pAcceleroODR To be fill with the new value
  * @return 0 in case of success
  * @return 1 in case of failure
  */
static uint8_t MotionSP_Acc_ODR_Measuring(sAcceleroODR_t *pAcceleroODR) {
  
#define ODRMEASURINGTIME  1000   // in ms
#define TOLERANCE         0.1   // from 0.0 to 1.0
#define INTCNTMIN         (uint16_t)((((Accelerometer_Parameters.AccOdr)*(1.0-TOLERANCE))*ODRMEASURINGTIME)/1000)
#define INTCNTMAX         (uint16_t)((((Accelerometer_Parameters.AccOdr)*(1.0+TOLERANCE))*ODRMEASURINGTIME)/1000)
  
  uint8_t retValue = 1;

  extern uint8_t IsFirstTime;
  uint32_t tkStart;
  
  uint16_t IntCnt;
  
  
  /*** Safe IIS2DH interrupt disable ***/
  
  /* IIS2DH INT1 interrupt disable */    

  BSP_ACCELERO_Disable_INT1();
  
  /************************************/
  
  IIS2DH_Drdy = 0;
  IIS2DH_DataReading = 0;

  IntCnt = 0;
  tkStart = BSP_GetTick();  
  
  /*** Safe IIS2DH interrupt enable ***/
  BSP_ACCELERO_Enable_INT1();
  
  /************************************/

  do {
    
    if (IIS2DH_Drdy) {
      
      IIS2DH_Drdy = 0;
      IntCnt++;
      BSP_ACCELERO_Get_AxesRaw( ACCELERO_handle[IIS2DH_X_0], &AcceleroAxesRaw );
    }
  } while ( (BSP_GetTick() - tkStart) < ODRMEASURINGTIME);
  
  /*** Safe IIS2DH interrupt disable ***/
  
  BSP_ACCELERO_Disable_INT1();
   
  /************************************/

  if ((IntCnt < INTCNTMIN) || (IntCnt > INTCNTMAX)) {
    /* ODR is out of range */
    retValue = 1;
  }
  else {
    /* ODR is valid */
    /* Calculate measured ODR and Exponential parameters*/
    pAcceleroODR->Frequency = (IntCnt * 1000) / ODRMEASURINGTIME;
    pAcceleroODR->Period = 1/(pAcceleroODR->Frequency);
    pAcceleroODR->Tau= exp(-(float)(1000*pAcceleroODR->Period)/MotionSP_Parameters.tau1);
    retValue = 0;
  }
  
  return retValue;
}

/*******************************************************************************
                               USER FUNCTIONS
*******************************************************************************/

void MotionSP_Accelero_Get_Axis(void)
{
  
  /* IIS2DH dummy axes reading to clear DRDY */
  BSP_ACCELERO_Get_AxesRaw( ACCELERO_handle[IIS2DH_X_0], &AcceleroAxesRaw );
  
}


/**
  * @brief  Vibration Analysis Data processing
  * @param  None
  * @retval None
  */
void MotionSP_VibrationAnalysis(void)
{
#define FFTSIZEDELTA  (MotionSP_Parameters.size*((100.0-MotionSP_Parameters.ovl)/100.0))
  static uint8_t accCircBuffIndexForFftOvf = 0;
  static uint16_t accCircBuffIndexPre = (uint16_t)(-1);
  uint32_t ActualTick;
  uint16_t accCircBuffIndexTmp = 0;
  uint16_t accCircBuffIndexForFftTmp = 0;
  
  
  if ( (AccCircBuffer.IdPos != accCircBuffIndexPre) && (AccCircBuffer.IdPos != (uint16_t)(-1)) )
  {
    accCircBuffIndexPre = AccCircBuffer.IdPos;
    
    accCircBuffIndexTmp = AccCircBuffer.IdPos + (AccCircBuffer.Ovf * AccCircBuffer.Size);
    accCircBuffIndexForFftTmp = accCircBuffIndexForFft + (accCircBuffIndexForFftOvf * AccCircBuffer.Size);
    
    if (accCircBuffIndexTmp >= accCircBuffIndexForFftTmp)
    {
      /* Check the Tick value */
      ActualTick = HAL_GetTick(); 
      if ((ActualTick - StartTick) > MotionSP_Parameters.tacq)
      {
        FinishAvgFlag = 1;  
      }
      MotionSP_FrequencyDomainProcess();
      
      accCircBuffIndexForFftOvf = 0;
      accCircBuffIndexForFft += FFTSIZEDELTA;
      if (accCircBuffIndexForFft >= AccCircBuffer.Size)
      {
        accCircBuffIndexForFft -= AccCircBuffer.Size;
        
        if (!AccCircBuffer.Ovf)
          accCircBuffIndexForFftOvf = 1;
      }
      
      AccCircBuffer.Ovf = 0;
    }
  } 
}

/**
  * @brief All axes FFT evaluation
  * @return Return description
  * @details More details
  */
void MotionSP_FFT_All_Axes(void)
{

  uint32_t ActualTick;
  
  static struct {
    uint8_t xAccAvgRdy : 1;
    uint8_t yAccAvgRdy : 1;
    uint8_t zAccAvgRdy : 1;
  } AvgRdy = {0,0,0};
  FinishAvgFlag = 0;
  
  /* ------------------ Freeze the Accelerometer data to analyze--------------*/ 
  MotionSP_fftInBuild(AccAxesArray_fftIn.AXIS_X, MotionSP_Parameters.size, AccCircBuffer.Data.AXIS_X, AccCircBuffer.Size, accCircBuffIndexForFft);        
  MotionSP_fftInBuild(AccAxesArray_fftIn.AXIS_Y, MotionSP_Parameters.size, AccCircBuffer.Data.AXIS_Y, AccCircBuffer.Size, accCircBuffIndexForFft);        
  MotionSP_fftInBuild(AccAxesArray_fftIn.AXIS_Z, MotionSP_Parameters.size, AccCircBuffer.Data.AXIS_Z, AccCircBuffer.Size, accCircBuffIndexForFft);        
  

  ActualTick = HAL_GetTick();
  
  if ((ActualTick- StartTick)> MotionSP_Parameters.tacq) {
   
    /*** Safe Accelerometer interrupt disable ***/

    /* Accelerometer INT1 pin MCU interrupt disable */
    BSP_ACCELERO_Disable_INT1();
    
    /* SYSTICK SW interrupt disable */ 
    HAL_NVIC_DisableIRQ(SYSTICK_SW_IRQn);
    
    IIS2DH_DataReading = 0;
    FinishAvgFlag = 1;
  }

  /* ------------------ First Axis: Analysis on X-Acceleration--------------*/
  /* Apply the Windowing before to perform FFT */
  motionSP_fftUseWindow(fftIn,AccAxesArray_fftIn.AXIS_X,MotionSP_Parameters.size,Filter_Params);
  MotionSP_fftCalc(&fftS, fftIn, fftOut);

  if (MotionSP_arrayAverageCalcTime(AccAxesAvgMagBuff.AXIS_X, fftOut, magSize, &(AccSumCnt.AXIS_X), FinishAvgFlag)) 
  {
    // Save the Max FFT Number evaluated
    AccAxesMagResults.X_FFT_AVG = AccSumCnt.AXIS_X;
    // Reset the FFT AVG Number for axis evaluated
    AccSumCnt.AXIS_X = 0;
    // AVG available
    AvgRdy.xAccAvgRdy = 1;
  }
  
  /* ------------------ Second Axis: Analysis on Y-Acceleration ----------*/
  /* Apply the Windowing before to perform FFT */
  motionSP_fftUseWindow(fftIn,AccAxesArray_fftIn.AXIS_Y,MotionSP_Parameters.size,Filter_Params);  /* Evaluate FFT on Acc Data */
  MotionSP_fftCalc(&fftS, fftIn, fftOut);
  if (MotionSP_arrayAverageCalcTime(AccAxesAvgMagBuff.AXIS_Y, fftOut, magSize, &(AccSumCnt.AXIS_Y), FinishAvgFlag)) 
  {
    // Save the Max FFT Number evaluated
    AccAxesMagResults.Y_FFT_AVG = AccSumCnt.AXIS_Y;
    // Reset the FFT AVG Number for axis evaluated
    AccSumCnt.AXIS_Y = 0;
    // AVG available
    AvgRdy.yAccAvgRdy = 1;
  }
  
  /* ------------------ Third Axis: Analysis on Z-Acceleration--------------*/
  /* Apply the Windowing before to perform FFT */
  motionSP_fftUseWindow(fftIn,AccAxesArray_fftIn.AXIS_Z,MotionSP_Parameters.size,Filter_Params);
  /* Evaluate FFT on Acc Data */
  MotionSP_fftCalc(&fftS, fftIn, fftOut);
  if (MotionSP_arrayAverageCalcTime(AccAxesAvgMagBuff.AXIS_Z, fftOut, magSize, &(AccSumCnt.AXIS_Z), FinishAvgFlag)) 
  {
    // Save the Max FFT Number evaluated
    AccAxesMagResults.Z_FFT_AVG = AccSumCnt.AXIS_Z;
    // Reset the FFT AVG Number for axis evaluated
    AccSumCnt.AXIS_Z = 0;
    // AVG available
    AvgRdy.zAccAvgRdy = 1;
  }

  /* ---------------------------- Finish -------------------------------*/    
  if (AvgRdy.xAccAvgRdy & AvgRdy.yAccAvgRdy & AvgRdy.zAccAvgRdy) {
    MotionSP_fftAdapt(&AccAxesAvgMagBuff, magSize);
 
#if defined (SUBRANGE)
    MotionSP_evalMaxAmplitudeRange (AccAxesAvgMagBuff.AXIS_X, MotionSP_Parameters.subrange_num, SRAmplitude.AXIS_X, SRBinVal.AXIS_X);
    MotionSP_evalMaxAmplitudeRange (AccAxesAvgMagBuff.AXIS_Y, MotionSP_Parameters.subrange_num, SRAmplitude.AXIS_Y, SRBinVal.AXIS_Y);
    MotionSP_evalMaxAmplitudeRange (AccAxesAvgMagBuff.AXIS_Z, MotionSP_Parameters.subrange_num, SRAmplitude.AXIS_Z, SRBinVal.AXIS_Z);
#endif
    AvgRdy.xAccAvgRdy = 0;
    AvgRdy.yAccAvgRdy = 0;
    AvgRdy.zAccAvgRdy = 0;
  } 
}



/**
  * @brief  Frequency Domain Processing starting from the Circular Buffer
  * @param [in] pMotionSP_Parameters: Pointer to board parameters
  * @return None
  */    
void MotionSP_FrequencyDomainProcess(void)
{
MotionSP_FFT_All_Axes();
}


/**
  *  @brief Brief description
  *  Create a circular Buffer from the Accelerometer data to get after
  *     the FFT Input Arrays
  *  @param [in] pCircBuff Description for pCircBuff
  *  @param [in] buffType Description for buffType
  *  @return Return description
  *  
  */
void MotionSP_CreateAccCircBuffer(sCircBuffer_t *pCircBuff, SensorVal_f_t buffType)
{
  float factor = 0.0;
  factor = G_CONV;         // VALUE_IN_m_s2
   pCircBuff->IdPos += 1;
  if (pCircBuff->IdPos == pCircBuff->Size) 
  {    
    pCircBuff->IdPos = 0;
    pCircBuff->Ovf = 1;
  }
  
  pCircBuff->Data.AXIS_X[pCircBuff->IdPos] = buffType.AXIS_X*factor;
  pCircBuff->Data.AXIS_Y[pCircBuff->IdPos] = buffType.AXIS_Y*factor;
  pCircBuff->Data.AXIS_Z[pCircBuff->IdPos] = buffType.AXIS_Z*factor;
 
}

/**
* from accelerometer and calls the Viration Algo
* @param [in] pMotionSP_Parameters: Pointer to board parameters
* @retval None
*/
void MotionSP_Vibration_manager_run(sMotionSP_Parameter_t *pMotionSP_Parameters)
{
  MotionSP_FrequencyDomainProcess();
}

/**
*  @brief Brief description
*  FFT subrange analysis to detect the Max Amplitude and related Bin frequency for each subranges
*  @param [in] pfftCmplxMagAxis: FFT Input Arrays to analyze for each subrange
*  @param [in] subrange:  Subranges number
*  @param [out] SR_Amplitude: Max Amplitude for each Subrange analyzed
*  @param [out] SR_Bin_Value: Bin Frequency related to Max Amplitude detected inside subrange analyzed
*/
void MotionSP_evalMaxAmplitudeRange (float *pfftCmplxMagAxis,
                                     uint16_t subrange,
                                     float *SR_Amplitude,
                                     float *SR_Bin_Value) 
{
  uint8_t winsamples;
  float MaxValue;
  uint32_t MaxIndex;
  uint16_t FFTindex;
  winsamples = magSize/subrange;
  
  for(int i=0; i<subrange; i++) {
    FFTindex = winsamples*i;
    arm_max_f32(&pfftCmplxMagAxis[FFTindex],winsamples , &MaxValue, &MaxIndex);
    SR_Amplitude[i] = MaxValue;
    SR_Bin_Value[i] = MaxIndex+FFTindex;
  } 
}


/**
*  @brief Brief description
*  Time Domain Alarm Analysis based just on Speed RMS FAST Moving Average
*  @param [out] pTdAlarm: Pointer to TimeDomain Alarms Result
*  @param [out] pTimeDomainVal: Pointer to TimeDomain Value Result
*  @param [in] pTdRmsThreshold:  Pointer to TimeDomain RMS Threshlods Configured
*  @param [in] pTdPkThreshold:  Pointer to TimeDomain PK Threshlods Configured
*  @param [in] pTimeDomain:   Pointer to TimeDomain Parameters to monitor
*  @return Return description
*  
*/
void MotionSP_TimeDomainAlarm (sTimeDomainAlarm_t *pTdAlarm,
                               sAcceleroParam_t *pTimeDomainVal,
                               sTimeDomainThresh_t *pTdRmsThreshold,
                               sTimeDomainThresh_t *pTdPkThreshold,
                               sAcceleroParam_t *pTimeDomain) 
{ /* Speed RMS comparison with thresholds */      
  if ((pTimeDomain->SpeedRms.AXIS_X*1000) > pTdRmsThreshold->THR_WARN_AXIS_X)
        pTdAlarm->RMS_STATUS_AXIS_X = WARNING;
        pTimeDomainVal->SpeedRms.AXIS_X = pTimeDomain->SpeedRms.AXIS_X*1000;
  if ((pTimeDomain->SpeedRms.AXIS_Y*1000) > pTdRmsThreshold->THR_WARN_AXIS_Y)
        pTdAlarm->RMS_STATUS_AXIS_Y = WARNING;
        pTimeDomainVal->SpeedRms.AXIS_Y = pTimeDomain->SpeedRms.AXIS_Y*1000;
  if ((pTimeDomain->SpeedRms.AXIS_Z*1000) > pTdRmsThreshold->THR_WARN_AXIS_Z)
        pTdAlarm->RMS_STATUS_AXIS_Z = WARNING;
        pTimeDomainVal->SpeedRms.AXIS_Z = pTimeDomain->SpeedRms.AXIS_Z*1000;
  if ((pTimeDomain->SpeedRms.AXIS_X*1000) > pTdRmsThreshold->THR_ALARM_AXIS_X)
        pTdAlarm->RMS_STATUS_AXIS_X = ALARM;
        pTimeDomainVal->SpeedRms.AXIS_X = pTimeDomain->SpeedRms.AXIS_X*1000;
  if ((pTimeDomain->SpeedRms.AXIS_Y*1000) > pTdRmsThreshold->THR_ALARM_AXIS_Y)
        pTdAlarm->RMS_STATUS_AXIS_Y = ALARM;
        pTimeDomainVal->SpeedRms.AXIS_Y = pTimeDomain->SpeedRms.AXIS_Y*1000;
  if ((pTimeDomain->SpeedRms.AXIS_Z*1000) > pTdRmsThreshold->THR_ALARM_AXIS_Z)
        pTdAlarm->RMS_STATUS_AXIS_Z = ALARM;
        pTimeDomainVal->SpeedRms.AXIS_Z = pTimeDomain->SpeedRms.AXIS_Z*1000;
  /* Accelerometer Peak comparison with thresholds */      
  if ((pTimeDomain->AccPeak.AXIS_X) > pTdPkThreshold->THR_WARN_AXIS_X)
        pTdAlarm->PK_STATUS_AXIS_X = WARNING;
        pTimeDomainVal->AccPeak.AXIS_X = pTimeDomain->AccPeak.AXIS_X;
  if ((pTimeDomain->AccPeak.AXIS_Y) > pTdPkThreshold->THR_WARN_AXIS_Y)
        pTdAlarm->PK_STATUS_AXIS_Y = WARNING;
        pTimeDomainVal->AccPeak.AXIS_Y = pTimeDomain->AccPeak.AXIS_Y;
  if ((pTimeDomain->AccPeak.AXIS_Z) > pTdPkThreshold->THR_WARN_AXIS_Z)
        pTdAlarm->PK_STATUS_AXIS_Z = WARNING;
        pTimeDomainVal->AccPeak.AXIS_Z = pTimeDomain->AccPeak.AXIS_Z;
  if ((pTimeDomain->AccPeak.AXIS_X) > pTdPkThreshold->THR_ALARM_AXIS_X)
        pTdAlarm->PK_STATUS_AXIS_X = ALARM;
        pTimeDomainVal->AccPeak.AXIS_X = pTimeDomain->AccPeak.AXIS_X;
  if ((pTimeDomain->AccPeak.AXIS_Y) > pTdPkThreshold->THR_ALARM_AXIS_Y)
        pTdAlarm->PK_STATUS_AXIS_Y = ALARM;
        pTimeDomainVal->AccPeak.AXIS_Y = pTimeDomain->AccPeak.AXIS_Y;
  if ((pTimeDomain->AccPeak.AXIS_Z) > pTdPkThreshold->THR_ALARM_AXIS_Z)
        pTdAlarm->PK_STATUS_AXIS_Z = ALARM;
        pTimeDomainVal->AccPeak.AXIS_Z = pTimeDomain->AccPeak.AXIS_Z;        
}



/**
*  @brief Brief description
*  Initialization of Alarm Status on Axes, Alarm Values Reported
*  and Thresholds to detect WARNING and ALARM conditions
*  @param [out] pTdAlarm: Pointer to TimeDomain Alarms Result
*  @param [out] pTimeDomainVal: Pointer to TimeDomain Value Result
*  @param [in] pTdRmsThreshold: Pointer to TimeDomain RMS Threshlods to initialize
*  @param [in] pTdPkThreshold:  Pointer to TimeDomain PK Threshlods to initialize
*  @return Return description
*/
void MotionSP_TimeDomainAlarmInit (sTimeDomainAlarm_t *pTdAlarm,
                                   sAcceleroParam_t *pTimeDomainVal,
                                   sTimeDomainThresh_t *pTdRmsThreshold,
                                   sTimeDomainThresh_t *pTdPkThreshold) 
{
  pTdAlarm->RMS_STATUS_AXIS_X = GOOD;  
  pTdAlarm->RMS_STATUS_AXIS_Y = GOOD;  
  pTdAlarm->RMS_STATUS_AXIS_Z = GOOD;  
  pTdAlarm->PK_STATUS_AXIS_X = GOOD;  
  pTdAlarm->PK_STATUS_AXIS_Y = GOOD;  
  pTdAlarm->PK_STATUS_AXIS_Z = GOOD;   
  pTimeDomainVal->SpeedRms.AXIS_X = 0.0f;
  pTimeDomainVal->SpeedRms.AXIS_Y = 0.0f;
  pTimeDomainVal->SpeedRms.AXIS_Z = 0.0f;
  pTimeDomainVal->AccPeak.AXIS_X = 0.0f;
  pTimeDomainVal->AccPeak.AXIS_Y = 0.0f;
  pTimeDomainVal->AccPeak.AXIS_Z = 0.0f;
  pTdRmsThreshold->THR_WARN_AXIS_X = TDSpeedRMSThresh.THR_WARN_AXIS_X;     //0.2f;
  pTdRmsThreshold->THR_WARN_AXIS_Y = TDSpeedRMSThresh.THR_WARN_AXIS_Y;     //0.1f;
  pTdRmsThreshold->THR_WARN_AXIS_Z = TDSpeedRMSThresh.THR_WARN_AXIS_Z;     //1.5f;
  pTdRmsThreshold->THR_ALARM_AXIS_X = TDSpeedRMSThresh.THR_ALARM_AXIS_X;   //0.3f;
  pTdRmsThreshold->THR_ALARM_AXIS_Y = TDSpeedRMSThresh.THR_ALARM_AXIS_Y;   //0.2f;
  pTdRmsThreshold->THR_ALARM_AXIS_Z = TDSpeedRMSThresh.THR_ALARM_AXIS_Z;   //2.0f;
  pTdPkThreshold->THR_WARN_AXIS_X = TDAccPeakThresh.THR_WARN_AXIS_X;     //0.2f;
  pTdPkThreshold->THR_WARN_AXIS_Y = TDAccPeakThresh.THR_WARN_AXIS_Y;     //0.1f;
  pTdPkThreshold->THR_WARN_AXIS_Z = TDAccPeakThresh.THR_WARN_AXIS_Z;     //1.5f;
  pTdPkThreshold->THR_ALARM_AXIS_X = TDAccPeakThresh.THR_ALARM_AXIS_X;   //0.3f;
  pTdPkThreshold->THR_ALARM_AXIS_Y = TDAccPeakThresh.THR_ALARM_AXIS_Y;   //0.2f;
  pTdPkThreshold->THR_ALARM_AXIS_Z = TDAccPeakThresh.THR_ALARM_AXIS_Z;   //2.0f;
}


/**
*  @brief Brief description
*  Initialization of Alarm Status on Axes, Alarm Values Reported
*  and Thresholds to detect WARNING and ALARM conditions
*  @param [out] pWarnThresh: Pointer to TimeDomain Alarms thresholds to use
*  @param [out] pAlarmThresh: Pointer to TimeDomain Alarms thresholds to use
*  @param [out] pTHR_Fft_Alarms: Pointer to Freq Domain Value Arrays Result
*  @param [in] subrange_num:  Subranges numbers
*  @return Return description
*  
*/
void MotionSP_FreqDomainAlarmInit (float **pWarnThresh,
                                   float **pAlarmThresh,
                                   sFreqDomainAlarm_t *pTHR_Fft_Alarms,
                                   uint8_t subrange_num) 
{
  /* Reset status value for FFT alarms */
  memset(pTHR_Fft_Alarms, GOOD, 3*64);
  
  switch (subrange_num){
  case 8:
    *pWarnThresh = (float *)FDWarnThresh_Sub8;
    *pAlarmThresh = (float *)FDAlarmThresh_Sub8;
    break;
    
  case 16:
    *pWarnThresh = (float *)FDWarnThresh_Sub16;
    *pAlarmThresh = (float *)FDAlarmThresh_Sub16;
    break; 
    
  case 32:
    *pWarnThresh = (float *)FDWarnThresh_Sub32;
    *pAlarmThresh = (float *)FDAlarmThresh_Sub32;
    break; 
    
  case 64:
    *pWarnThresh = (float *)FDWarnThresh_Sub64;
    *pAlarmThresh = (float *)FDAlarmThresh_Sub64;
    break; 
  }
}

/**
*  @brief Brief description
*  Compare the Frequency domain subrange comparison with external Threshold Arrays
*  @param [in] pSRAmplitude: Pointer to Amplitude subranges Array resulting after Freq Analysis
*  @param [in] pFDWarnThresh: Pointer to Amplitude Threshold subranges Array
*  @param [in] Subrange: Subranges number
*  @param [out] pTHR_Check: Pointer to Amplitude subranges Values that exceed thresholds
*  @param [out] pTHR_Fft_Alarms: Pointer to Amplitude subranges Threshold Status
*  
*/
void MotionSP_FreqDomainAlarm (sSubrange_t *pSRAmplitude,
                               float *pFDWarnThresh,
                               float *pFDAlarmThresh,
                               uint8_t subrange_num, 
                               sSubrange_t *pTHR_Check, 
                               sFreqDomainAlarm_t *pTHR_Fft_Alarms) 
{
  float warn_thresholds;
  float alarm_thresholds;
  for(int i=0; i<subrange_num; i++)
  {
   for(int j=0; j<3; j++) 
   {
    warn_thresholds = *(pFDWarnThresh+(i*3)+j);
    alarm_thresholds = *(pFDAlarmThresh+(i*3)+j);
    switch (j)
    {
      case 0x00:  /* Axis X */
        pTHR_Check->AXIS_X[i] = pSRAmplitude->AXIS_X[i];        
        if(pSRAmplitude->AXIS_X[i] > warn_thresholds) {
            pTHR_Check->AXIS_X[i] = pSRAmplitude->AXIS_X[i];
            pTHR_Fft_Alarms->STATUS_AXIS_X[i] = WARNING;}
        if(pSRAmplitude->AXIS_X[i] > alarm_thresholds){
          pTHR_Check->AXIS_X[i] = pSRAmplitude->AXIS_X[i];
          pTHR_Fft_Alarms->STATUS_AXIS_X[i] = ALARM;}
       break;

      case 0x01:  /* Axis Y */
        pTHR_Check->AXIS_Y[i] = pSRAmplitude->AXIS_Y[i];
        if(pSRAmplitude->AXIS_Y[i] > warn_thresholds){
          pTHR_Check->AXIS_Y[i] = pSRAmplitude->AXIS_Y[i];
          pTHR_Fft_Alarms->STATUS_AXIS_Y[i] = WARNING;}
        if(pSRAmplitude->AXIS_Y[i] > alarm_thresholds){
          pTHR_Check->AXIS_Y[i] = pSRAmplitude->AXIS_Y[i];
          pTHR_Fft_Alarms->STATUS_AXIS_Y[i] = ALARM;}          
       break;
      case 0x02:  /* Axis Z */
        pTHR_Check->AXIS_Z[i] = pSRAmplitude->AXIS_Z[i];
        if(pSRAmplitude->AXIS_Z[i] > warn_thresholds){
          pTHR_Check->AXIS_Z[i] = pSRAmplitude->AXIS_Z[i];
          pTHR_Fft_Alarms->STATUS_AXIS_Z[i] = WARNING;}
        if(pSRAmplitude->AXIS_Z[i] > alarm_thresholds){
          pTHR_Check->AXIS_Z[i] = pSRAmplitude->AXIS_Z[i];
          pTHR_Fft_Alarms->STATUS_AXIS_Z[i] = ALARM;}  
       break;
      default:
        __NOP();
       break;    
    }
   } 
  }
}


#define MAX(_A_,_B_)            (Alarm_Type_t)(_A_ > _B_?_A_:_B_)
#define MAX4(_A_,_B_,_C_,_D_)   (Alarm_Type_t)(MAX(_A_,_B_)>MAX(_C_,_D_)?MAX(_A_,_B_):MAX(_C_,_D_)) 

/**
*  @brief Brief description
*  Compare the Frequency domain subrange comparison with external Threshold Arrays
*  @param [in] pTdAlarm: Pointer to status array threshold resulting after Time Domain Analysis
*  @param [in] pTHR_Fft_Alarms: Pointer to status array threshold resulting after Freq Domain Analysis
*  @param [in] subrange_num: Subranges number
*  @param [out] pTotalTDAlarm: Pointer to total time domain alarms that exceed thresholds
*  @param [out] pTotalFDAlarm: Pointer to total frequency domain alarms that exceed thresholds
*  
*/
void MotionSP_TotalStatusAlarm(sTimeDomainAlarm_t *pTdAlarm,
                               sFreqDomainAlarm_t *pTHR_Fft_Alarms,
                               uint8_t subrange_num,
                               Alarm_Type_t *pTotalTDAlarm,
                               Alarm_Type_t *pTotalFDAlarm)
{
 Alarm_Type_t TempAlarm = GOOD;
 Alarm_Type_t TempFDAlarm = GOOD;
 
 TempAlarm = MAX4(TempAlarm,
                  pTdAlarm->PK_STATUS_AXIS_X,
                  pTdAlarm->PK_STATUS_AXIS_Y,
                  pTdAlarm->PK_STATUS_AXIS_Z);
 
 
 TempAlarm = MAX4(TempAlarm,
                  pTdAlarm->RMS_STATUS_AXIS_X,
                  pTdAlarm->RMS_STATUS_AXIS_Y,
                  pTdAlarm->RMS_STATUS_AXIS_Z);
 
 for(int i=0; i<subrange_num; i++)
 {
   TempFDAlarm = MAX4(TempFDAlarm,
                      pTHR_Fft_Alarms->STATUS_AXIS_X[i],
                      pTHR_Fft_Alarms->STATUS_AXIS_Y[i],
                      pTHR_Fft_Alarms->STATUS_AXIS_Z[i]);
 }
 
 *pTotalTDAlarm = TempAlarm;
 *pTotalFDAlarm = TempFDAlarm; 
  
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
