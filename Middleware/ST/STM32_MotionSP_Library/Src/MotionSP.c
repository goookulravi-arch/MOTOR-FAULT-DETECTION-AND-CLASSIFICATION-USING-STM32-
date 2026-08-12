/**
  ******************************************************************************
  * @file           : MotionSP.c
  * @author         : SLAB Application Team
  * @version        : 
  * @date           : 
  * @brief          : This file contains definitions for the Motion Signal Processing
  ******************************************************************************
  ** This notice applies to any and all portions of this file
  * that are not between comment pairs USER CODE BEGIN and
  * USER CODE END. Other portions of this file, whether 
  * inserted by the user or by software development tools
  * are owned by their respective copyright owners.
  *
  * COPYRIGHT(c) 2018 STMicroelectronics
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
#include <stdlib.h>
#include "MotionSP.h"

/** @addtogroup MIDDLEWARES Middlewares
  * @{
  */

/** @addtogroup ST ST
  * @{
  */

/** @addtogroup STM32_MOTIONSP_LIB STM32 Motion Signal Processing Library
  * @{
  */


/** @addtogroup STM32_MOTIONSP_LIB_PRIVATE_VARIABLES STM32 Motion Signal Processing Library Private Variables
  * @{
  */
extern sMotionSP_Parameter_t MotionSP_Parameters;      //!< Algorithm Parameters
sAxesMagResults_t AccAxesMagResults;            //!< FFT Final Outputs Array
sCircBuffer_t AccCircBuffer;                    //!< circular buffer for storing input values for FFT
arm_rfft_fast_instance_f32 fftS;                //!< Instance structure for the floating-point RFFT/RIFFT function
sAxesMagBuff_t AccAxesAvgMagBuff;               //!< Array for storing accelerometer magnitude average values
uint16_t magSize = 0;                           //!< to store the actual size of the MAG elements

uint8_t accCircBuffIndexWaitForOvf;             //!< Flag to check the Overflow condition during Circular Buffering
uint16_t accCircBuffIndexForFft;                //!< Flag to check the FFT data avaliability during Circular Buffering

sAcceleroParam_t sTimeDomain;                   //!< Time Domain Structure with parameters to use
sSensorSpeedAxes_t SpeedTimeDomain;             //!< Time Domain Speed Arrays to use during integration
sSensorSpeedAxes_t SpeedTimeDomain_noDC;        //!< Time Domain Speed Arrays without DC Offset to use during integration       
sAcceleroODR_t AcceleroODR;                     //!< Real Accelerometer ODR evaluated

/**
 * @}
 */


/** @addtogroup STM32_MOTIONSP_LIB_PRIVATE_FUNCTIONS STM32 Motion Signal Processing Library Private Functions
  * @{
  */


static void MotionSP_speedDelOffset(sSensorSpeedAxes_t *pDstArr, sSensorSpeedAxes_t *pSrcArr,\
                                    float Smooth,uint8_t Restart);
/**
  *  @brief High Pass Filter to delete Speed Offset
  *  
  *  @param [out] pDstArr pointer to Speed Array without offset
  *  @param [in] pSrcArr pointer to Speed Array with offset
  *  @param [in] Smooth constant
  *  @param [in] Restart flag to reInit internal value
  *  @return Return description
  *  
  */
static void MotionSP_speedDelOffset(sSensorSpeedAxes_t *pDstArr, 
                                    sSensorSpeedAxes_t *pSrcArr, 
                                    float Smooth,
                                    uint8_t Restart) 
{
  static sSensorSpeedAxes_t SpeedPrevSample;
  
  if (Restart == 1)
  {
    pDstArr->SpeedValues[0].AXIS_X = pSrcArr->SpeedValues[0].AXIS_X;
    pDstArr->SpeedValues[0].AXIS_Y = pSrcArr->SpeedValues[0].AXIS_Y;
    pDstArr->SpeedValues[0].AXIS_Z = pSrcArr->SpeedValues[0].AXIS_Z;
    pDstArr->SpeedValues[1].AXIS_X = pSrcArr->SpeedValues[1].AXIS_X;
    pDstArr->SpeedValues[1].AXIS_Y = pSrcArr->SpeedValues[1].AXIS_Y;
    pDstArr->SpeedValues[1].AXIS_Z = pSrcArr->SpeedValues[1].AXIS_Z;
    SpeedPrevSample.SpeedValues[0].AXIS_X = pSrcArr->SpeedValues[0].AXIS_X;
    SpeedPrevSample.SpeedValues[0].AXIS_Y = pSrcArr->SpeedValues[0].AXIS_Y;
    SpeedPrevSample.SpeedValues[0].AXIS_Z = pSrcArr->SpeedValues[0].AXIS_Z;
    SpeedPrevSample.SpeedValues[1].AXIS_X = pSrcArr->SpeedValues[1].AXIS_X;
    SpeedPrevSample.SpeedValues[1].AXIS_Y = pSrcArr->SpeedValues[1].AXIS_Y;
    SpeedPrevSample.SpeedValues[1].AXIS_Z = pSrcArr->SpeedValues[1].AXIS_Z;
  }
  else {
    pDstArr->SpeedValues[0].AXIS_X = (Smooth*pDstArr->SpeedValues[0].AXIS_X)+
                                      Smooth*(pSrcArr->SpeedValues[0].AXIS_X-SpeedPrevSample.SpeedValues[0].AXIS_X);
    pDstArr->SpeedValues[0].AXIS_Y = (Smooth*pDstArr->SpeedValues[0].AXIS_Y)+
                                      Smooth*(pSrcArr->SpeedValues[0].AXIS_Y-SpeedPrevSample.SpeedValues[0].AXIS_Y);
    pDstArr->SpeedValues[0].AXIS_Z = (Smooth*pDstArr->SpeedValues[0].AXIS_Z)+
                                      Smooth*(pSrcArr->SpeedValues[0].AXIS_Z-SpeedPrevSample.SpeedValues[0].AXIS_Z);
    pDstArr->SpeedValues[1].AXIS_X = (Smooth*pDstArr->SpeedValues[1].AXIS_X)+
                                      Smooth*(pSrcArr->SpeedValues[1].AXIS_X-SpeedPrevSample.SpeedValues[1].AXIS_X);
    pDstArr->SpeedValues[1].AXIS_Y = (Smooth*pDstArr->SpeedValues[1].AXIS_Y)+
                                      Smooth*(pSrcArr->SpeedValues[1].AXIS_Y-SpeedPrevSample.SpeedValues[1].AXIS_Y);
    pDstArr->SpeedValues[1].AXIS_Z = (Smooth*pDstArr->SpeedValues[1].AXIS_Z)+
                                      Smooth*(pSrcArr->SpeedValues[1].AXIS_Z-SpeedPrevSample.SpeedValues[1].AXIS_Z);
    
    SpeedPrevSample.SpeedValues[0].AXIS_X = pSrcArr->SpeedValues[0].AXIS_X;
    SpeedPrevSample.SpeedValues[0].AXIS_Y = pSrcArr->SpeedValues[0].AXIS_Y;
    SpeedPrevSample.SpeedValues[0].AXIS_Z = pSrcArr->SpeedValues[0].AXIS_Z;
    SpeedPrevSample.SpeedValues[1].AXIS_X = pSrcArr->SpeedValues[1].AXIS_X;
    SpeedPrevSample.SpeedValues[1].AXIS_Y = pSrcArr->SpeedValues[1].AXIS_Y;
    SpeedPrevSample.SpeedValues[1].AXIS_Z = pSrcArr->SpeedValues[1].AXIS_Z;
  }
}

static void MotionSP_evalSpeedFromAccelero(sSensorSpeedAxes_t *pSpeedTimeDomain,\
                                           sCircBuffer_t *pSrcArr,\
                                           uint8_t Restart);
/**
  *  @brief Brief description
  *  Integration Algorithm to evaluate Speed starting from Accelerometer data
  *  @param [out] pDstArr Speed Value Output
  *  @param [in] pSrcArr Accelero Value from External Circular Buffer
  *  @param [in] Restart Flag
  */
static void MotionSP_evalSpeedFromAccelero(sSensorSpeedAxes_t *pDstArr, sCircBuffer_t *pSrcArr, uint8_t Restart)
{
  uint16_t Index, IndexCurr, IndexPre;
  float DeltaT;
  
  DeltaT = AcceleroODR.Period; 
  Index = pSrcArr->IdPos;
  IndexCurr = Index-1;
  IndexPre  = Index-2;
  
  if (pSrcArr->IdPos == 0) 
  {
    IndexCurr = pSrcArr->Size-1;
    IndexPre  = pSrcArr->Size-2;
  }
  
  if (pSrcArr->IdPos == 1) 
  {
    IndexCurr = pSrcArr->IdPos-1;
    IndexPre  = pSrcArr->Size-1;
  }
  
  if (pSrcArr->IdPos == 2) 
  {
    IndexCurr = pSrcArr->IdPos-1;
    IndexPre  = pSrcArr->IdPos-2;
  }
  
  if (pSrcArr->IdPos == 3) 
  {
    IndexCurr = pSrcArr->IdPos-1;
    IndexPre  = pSrcArr->IdPos-2;
  }
  
  if (Restart == 1) {   // This part could be re-placed inside ParamsInit
    pDstArr->SpeedValues[0].AXIS_X = 0;
    pDstArr->SpeedValues[0].AXIS_Y = 0;
    pDstArr->SpeedValues[0].AXIS_Z = 0;
    pDstArr->SpeedValues[1].AXIS_X = 0;
    pDstArr->SpeedValues[1].AXIS_Y = 0;
    pDstArr->SpeedValues[1].AXIS_Z = 0;
    pDstArr->SpeedValues[2].AXIS_X = 0;
    pDstArr->SpeedValues[2].AXIS_Y = 0;
    pDstArr->SpeedValues[2].AXIS_Z = 0;
  }
  
  else
  {     // vi+1 = vi +[(1-GAMMA)*DELTA_T]*ai + (GAMMA*DELTA_T)*ai+1 /* in mm/s
    pDstArr->SpeedValues[1].AXIS_X = pDstArr->SpeedValues[1].AXIS_X +
      (((1-GAMMA)*DeltaT)*(pSrcArr->Data.AXIS_X[IndexPre]))+
        (GAMMA*DeltaT*(pSrcArr->Data.AXIS_X[IndexCurr]));
    pDstArr->SpeedValues[1].AXIS_Y = pDstArr->SpeedValues[1].AXIS_Y +
      (((1-GAMMA)*DeltaT)*(pSrcArr->Data.AXIS_Y[IndexPre]))+
        (GAMMA*DeltaT*(pSrcArr->Data.AXIS_Y[IndexCurr]));
    pDstArr->SpeedValues[1].AXIS_Z = pDstArr->SpeedValues[1].AXIS_Z +
      (((1-GAMMA)*DeltaT)*(pSrcArr->Data.AXIS_Z[IndexPre]))+
        (GAMMA*DeltaT*(pSrcArr->Data.AXIS_Z[IndexCurr]));
  }
}


/**
 * @}
 */
/** @addtogroup STM32_MOTIONSP_LIB_EXPORTED_FUNCTIONS STM32 Motion Signal Processing Library Exported Functions
 * @{
 */

/**
  * @brief Perform a FFT just for one Axis 
  * @param [in] pfftS Pointer to the instance structure for the floating-point RFFT/RIFFT function
  * @param [in] pfftIn Pointer to the FFT-In array
  * @param [in] pfftOut Pointer to the FFT-Out array
  */
void MotionSP_fftCalc(arm_rfft_fast_instance_f32 *pfftS, float *pfftIn, float *pfftOut)  
{
  static float fftTmp[FFT_SIZE_MAX];
  
  // Compute the Fourier transform of the signal.
  arm_rfft_fast_f32(pfftS, pfftIn, fftTmp, 0);

  // Compute the two-sided spectrum
  arm_cmplx_mag_f32(fftTmp, pfftOut, pfftS->fftLenRFFT);
}

/**
*  @brief Brief description
*  Filter to estimate the Speed Moving RMS Values using FAST Lambda  
*  @param [out] pDstArr: Pointer to RMS Output Arrays
*  @param [in] pSrcArr: Pointer to Input Speed Values
*  @param [in] Lambda:  Smoothing factor
*  @param [in] start: flag to Re-Init first value
*  @return Return description
*  
*  @details More details
*  Reference by MATLAB DSP Toolbox modified with Y(n-1)^2
*/
void MotionSP_SwSpeedRmsFilter (SensorVal_f_t *pDstArr,
                                sSensorSpeedAxes_t *pSrcArr,
                                float Lambda,
                                uint8_t start)
{
 static SensorVal_f_t PreviousData;
 static float WN,WN_1;
 if (start==1) 
 {
    pDstArr->AXIS_X = 0.0f;
    pDstArr->AXIS_Y = 0.0f;
    pDstArr->AXIS_Z = 0.0f;
    PreviousData.AXIS_X = 0.0f;
    PreviousData.AXIS_Y = 0.0f;
    PreviousData.AXIS_Z = 0.0f;  
    WN = 1;
 }  

 else
 {
  pDstArr->AXIS_X = sqrt((1-1/WN)*pow(PreviousData.AXIS_X,2.0)+
                         (1/WN)*pow(pSrcArr->SpeedValues[1].AXIS_X,2.0));  
  pDstArr->AXIS_Y = sqrt((1-1/WN)*pow(PreviousData.AXIS_Y,2.0)+
                         (1/WN)*pow(pSrcArr->SpeedValues[1].AXIS_Y,2.0));
  pDstArr->AXIS_Z = sqrt((1-1/WN)*pow(PreviousData.AXIS_Z,2.0)+
                         (1/WN)*pow(pSrcArr->SpeedValues[1].AXIS_Z,2.0));
  WN_1 =  WN; 
  WN =  Lambda*WN_1+1;
 }

 PreviousData.AXIS_X = pDstArr->AXIS_X;
 PreviousData.AXIS_Y = pDstArr->AXIS_Y;
 PreviousData.AXIS_Z = pDstArr->AXIS_Z;
}
    
/**
*  @brief Brief description
*  Filter to estimate the Accelerometer Moving RMS Values using FAST Lambda
*  @param [out] pDstArr: Pointer to related RMS Output 
*  @param [in] pSrcArr:  Pointer to Accelerometer Circular Buffer
*  @param [in] Lambda: Fast Smoothing factor
*  @param [in] start: flag to Re-Init first value
*  @return Return description
*  
*/
void MotionSP_SwAccRmsFilter (SensorVal_f_t *pDstArr,
                              sCircBuffer_t *pSrcArr,
                              float Lambda,
                              uint8_t start)
{
  uint16_t Index = 0;
  static SensorVal_f_t PreviousData;
  static float WN,WN_1;
  Index = pSrcArr->IdPos;

 if (start==1) 
 {
    pDstArr->AXIS_X = pSrcArr->Data.AXIS_X[Index-1];
    pDstArr->AXIS_Y = pSrcArr->Data.AXIS_Y[Index-1];
    pDstArr->AXIS_Z = pSrcArr->Data.AXIS_Z[Index-1];    

    PreviousData.AXIS_X = pSrcArr->Data.AXIS_X[Index-1];
    PreviousData.AXIS_Y = pSrcArr->Data.AXIS_Y[Index-1];
    PreviousData.AXIS_Z = pSrcArr->Data.AXIS_Z[Index-1];
    WN = 1;
 }  

 else {
  pDstArr->AXIS_X = sqrt((1-1/WN)*pow(PreviousData.AXIS_X,2.0)+
                         (1/WN)*pow(pSrcArr->Data.AXIS_X[Index-1],2.0));  
  pDstArr->AXIS_Y = sqrt((1-1/WN)*pow(PreviousData.AXIS_Y,2.0)+
                         (1/WN)*pow(pSrcArr->Data.AXIS_Y[Index-1],2.0));
  pDstArr->AXIS_Z = sqrt((1-1/WN)*pow(PreviousData.AXIS_Z,2.0)+
                         (1/WN)*pow(pSrcArr->Data.AXIS_Z[Index-1],2.0));
  WN_1 =  WN; 
  WN =  Lambda*WN_1+1;
 }

 PreviousData.AXIS_X = pDstArr->AXIS_X;
 PreviousData.AXIS_Y = pDstArr->AXIS_Y;
 PreviousData.AXIS_Z = pDstArr->AXIS_Z;
}

/**
*  @brief Brief description
*  Peak evaluation for Accelerometer Value stored inside the Circular Buffer
*  @param [out] pDstArr: Pointer to AccPeak Output 
*  @param [in] pSrcArr: Pointer to Input Accelero Circular Buffer
*  @return Return description
*  
*/
void MotionSP_SwAccPkEval(SensorVal_f_t *pDstArr, sCircBuffer_t *pSrcArr) 
{
  uint16_t Index=0;
  
  if ((pSrcArr->IdPos)==0)
    Index = (pSrcArr->Size)-1;
  else
    Index = pSrcArr->IdPos-1;
  
  if (pDstArr->AXIS_X < fabsf(pSrcArr->Data.AXIS_X[Index]))
    pDstArr->AXIS_X = fabsf(pSrcArr->Data.AXIS_X[Index]);
  if (pDstArr->AXIS_Y < fabsf(pSrcArr->Data.AXIS_Y[Index]))
    pDstArr->AXIS_Y = fabsf(pSrcArr->Data.AXIS_Y[Index]);
  if (pDstArr->AXIS_Z < fabsf(pSrcArr->Data.AXIS_Z[Index]))
    pDstArr->AXIS_Z = fabsf(pSrcArr->Data.AXIS_Z[Index]);
}

/**
* @brief Initialize Windowing Coefficient Arrays
* @param [out] Filter_Params: Pointer to Filtering Parameters Array
* @param [in] size: Filtering Parameters Array Size
* @param [in] Ftype: Filtering Method 
*/ 
void MotionSP_SetWindFiltArray(float* Filter_Params, uint16_t size, Filt_Type_t Ftype)
{
  for(int i=0; i<size; i++) {
    if (Ftype == HANNING)
      Filter_Params[i] = (0.5f*(1-arm_cos_f32((2*PIGRECO*i)/
                                             (MotionSP_Parameters.size-1))));
    if (Ftype == HAMMING)
      Filter_Params[i] = 0.54f -(0.46f*(arm_cos_f32((2*PIGRECO*i)/
                                                  (MotionSP_Parameters.size-1))));
    if (Ftype == FLAT_TOP)
      Filter_Params[i] =0.21557895f-\
        (0.41663158f*arm_cos_f32((2*PIGRECO*i)/(MotionSP_Parameters.size-1)))+\
          0.277263158f*(arm_cos_f32((4*PIGRECO*i)/(MotionSP_Parameters.size-1)))-\
            0.083578947f*(arm_cos_f32((6*PIGRECO*i)/(MotionSP_Parameters.size-1)))+\
              0.006947368f*(arm_cos_f32((8*PIGRECO*i)/(MotionSP_Parameters.size-1)));
  }
}  

/**
*  @brief Brief description
*  Windowing Filter applied to the input data before to perform FFT
*  @param [out] pDstArr: Pointer to Output Arrays of Data Filtered
*  @param [in] pSrcArr: Pointer to Input Arrays of Data to be Filtered
*  @param [in] SizeArr: Input/Output Array Size
*  @param [in] Window_Params: Pointer to Windowing coefficients Array
*/
void motionSP_fftUseWindow(float *pDstArr, float *pSrcArr, uint16_t SizeArr, float *Window_Params)
{
  arm_mult_f32(pSrcArr,Window_Params,pDstArr,SizeArr);
}

/**
  *  @brief Brief description
  *  Re-scaling the FFT Output after the RAW frequency Domain processing
  *  @param [in] pfftCmplxMag Description for pfftCmplxMag
  *  @param [in] size         Description for size
  *  @return Return description
  *  
  */
void MotionSP_fftAdapt(sAxesMagBuff_t *pfftCmplxMag, uint16_t size) 
{
  for(int i=0; i<size; i++)
  {
    if( i == 0 )
    {
      pfftCmplxMag->AXIS_X[0] = 0; 
      pfftCmplxMag->AXIS_Y[0] = 0; 
      pfftCmplxMag->AXIS_Z[0] = 0; 
    }
    else // For all the elements with i > 0
    {
      pfftCmplxMag->AXIS_X[i]= (pfftCmplxMag->AXIS_X[i]/(size))*2;
      pfftCmplxMag->AXIS_Y[i]= (pfftCmplxMag->AXIS_Y[i]/(size))*2;  
      pfftCmplxMag->AXIS_Z[i]= (pfftCmplxMag->AXIS_Z[i]/(size))*2;
      
    }
  }
    // Here will be placed the results of FFT_AVERAGE keeping the arrays data
    arm_max_f32(pfftCmplxMag->AXIS_X, size, &AccAxesMagResults.X_Value, &AccAxesMagResults.X_Index);
    arm_max_f32(pfftCmplxMag->AXIS_Y, size, &AccAxesMagResults.Y_Value, &AccAxesMagResults.Y_Index);
    arm_max_f32(pfftCmplxMag->AXIS_Z, size, &AccAxesMagResults.Z_Value, &AccAxesMagResults.Z_Index);
}


/**
* @brief Get the FFT-In array from the circular buffer
* @param [in] pDst: Pointer to the destination array
* @param [in] DstSize: Destination array size
* @param [in] pSrc: Pointer to the source array
* @param [in] SrcSize: Source array size
* @param [in] SrcLastPos: Last index of data to be taken
* @return 0 in case of success
* @return 1 in case of failure
*/
uint8_t MotionSP_fftInBuild(float *pDst, uint16_t DstSize, float *pSrc, uint16_t SrcSize, uint16_t SrcLastPos)
{
  int16_t initPos;
  uint16_t pos2end;
    
  if (SrcLastPos < SrcSize) {
    // Replace the last index of data to be taken with the first one
    initPos = SrcLastPos -  (DstSize - 1);
    if (initPos < 0)
      initPos+=SrcSize;
    
    if (initPos <= (SrcSize - DstSize)) {
      memcpy(pDst, pSrc+initPos, DstSize*sizeof(float));
    }
    else {
      pos2end = SrcSize - initPos;
      memcpy(pDst, pSrc+initPos, pos2end*sizeof(float));
      memcpy(pDst+pos2end, pSrc, (DstSize-pos2end)*sizeof(float));
    }
  }
  else {
    return 1;
  }
  
  return 0;
}

/**
*  @brief High Pass Filter to delete Accelerometer Offset
*  
*  @param [out] pDstArr: pointer to Accelero Array without offset
*  @param [in] pSrcArr: pointer to Accelero Array with offset
*  @param [in] Smooth: smoothing factor
*  @param [in] Restart: flag to Re-Init internal value
*/
void MotionSP_accDelOffset(SensorVal_f_t *pDstArr, SensorVal_f_t *pSrcArr, float Smooth, uint16_t Restart )  
{
  static SensorVal_f_t AccNewSample;
  
  if (Restart == 1)
  {
    pDstArr->AXIS_X = pSrcArr->AXIS_X;
    pDstArr->AXIS_Y = pSrcArr->AXIS_Y;
    pDstArr->AXIS_Z = pSrcArr->AXIS_Z;
    AccNewSample.AXIS_X = pSrcArr->AXIS_X;
    AccNewSample.AXIS_Y = pSrcArr->AXIS_Y;
    AccNewSample.AXIS_Z = pSrcArr->AXIS_Z;
  }
  else 
  {
    pDstArr->AXIS_X = (Smooth*pDstArr->AXIS_X)+Smooth*(pSrcArr->AXIS_X-AccNewSample.AXIS_X);
    pDstArr->AXIS_Y = (Smooth*pDstArr->AXIS_Y)+Smooth*(pSrcArr->AXIS_Y-AccNewSample.AXIS_Y);
    pDstArr->AXIS_Z = (Smooth*pDstArr->AXIS_Z)+Smooth*(pSrcArr->AXIS_Z-AccNewSample.AXIS_Z);
    AccNewSample.AXIS_X = pSrcArr->AXIS_X;
    AccNewSample.AXIS_Y = pSrcArr->AXIS_Y;
    AccNewSample.AXIS_Z = pSrcArr->AXIS_Z;
  }
}

/**
  * @brief Averaging of all the FFT Arrays Outputs based on acquisitions number 
  *  
* @param [out] pDstArr: pointer to Temporary and final Average Arrays Output
* @param [in] pSrcArr: pointer to Input Array
* @param [in] LenArr: Array Size Lenght
* @param [in] pSumCnt: Max number of Samples to process during the average
* @param [in] MaxSumCnt: Description for MaxSumCnt
* @return Return description
* @return 1 in case of success
* @return 0 in case of failure 
*/
uint8_t MotionSP_arrayAverageCalcSamples(float *pDstArr, 
                                         float *pSrcArr,
                                         uint16_t LenArr,
                                         uint16_t *pSumCnt,
                                         uint8_t MaxSumCnt)
{
  uint16_t j;

  if ((*pSumCnt == 0) || (MaxSumCnt <= *pSumCnt)) {
    // reset the destination array
    memset(pDstArr, 0x00, LenArr*sizeof(float));
    
    // reset the number of times
    *pSumCnt = 0;
  }
  
  // add new source values to destination
  for (j=0; j<LenArr; j++)
    *(pDstArr+j) += *(pSrcArr+j);
  
  // increase the number of times
  *pSumCnt += 1;
  
  // check for reaching of max number of times
  if (*pSumCnt == MaxSumCnt) {
    // calculate the average
    for (j=0; j<LenArr; j++)
      *(pDstArr+j) = *(pDstArr+j)/(*pSumCnt);
    
    // reset the number of times
    *pSumCnt = 0;
    
    return 1;
  }
  
  return 0;
}

/**
* @brief Averaging of all the FFT Arrays Outputs based on timing acquisition
*  
*  @param [out] pDstArr:   pDstArr pointer to Temporary and final Average Arrays Output
*  @param [in] pSrcArr:   pSrcArr pointer to Input Array
*  @param [in] LenArr:    LenArr Array Size Lenght
*  @param [in] pSumCnt:   Description for pSumCnt
*  @param [in] FinishAvg: Description for FinishAvg
*  @return Return description
*  @return 1 in case of success
*  @return 0 in case of failure 
*  
*/
uint8_t MotionSP_arrayAverageCalcTime(float *pDstArr,
                                      float *pSrcArr,
                                      uint16_t LenArr,
                                      uint16_t *pSumCnt,
                                      uint8_t FinishAvg)
{
  if ((*pSumCnt == 0)) {
    // reset the destination array
    memset(pDstArr, 0x00, LenArr*sizeof(float));
  }
  
  // add new source values to destination
  for (uint16_t j=0; j<LenArr; j++)
    *(pDstArr+j) += *(pSrcArr+j);
  
  // increase the number of times
  *pSumCnt += 1;
  
  if (FinishAvg) {
    // Process the average
    for (uint16_t j=0; j<LenArr; j++)
      *(pDstArr+j) = *(pDstArr+j)/(*pSumCnt);

    return 1;
  }
  return 0;
}


/**
* @brief Time Domain Processing 
*  From accelerometer to speed estimation to target the final RMS value processing 
*  @param [out] pTimeDomain: Pointer to time domain parameter to evaluate
*  @param [in] td_type: Time domain analysis type
*  @param [in] Restart Flag
*/
//void MotionSP_TimeDomainProcess(sAcceleroParam_t *pTimeDomain, Td_Type_t td_type,uint8_t Restart ) 
//{ 
//  MotionSP_SwAccPkEval(&pTimeDomain->AccPeak, &AccCircBuffer);    
//
//   if (td_type == 0)  
//    {
//      /* TIME DOMAIN ANALYSIS: Speed RMS Moving AVERAGE */
//      MotionSP_evalSpeedFromAccelero(&SpeedTimeDomain,&AccCircBuffer,Restart);
//      // Delete the Speed DC components
//      MotionSP_speedDelOffset(&SpeedTimeDomain_noDC,&SpeedTimeDomain,DC_SMOOTH,Restart);
//      // Evaluate SwExponential Filter by TAU_FILTER on Speed data
//      MotionSP_SwSpeedRmsFilter(&sTimeDomain.SpeedRms,&SpeedTimeDomain_noDC,AcceleroODR.Tau,Restart);
//    }
//
//   if (td_type == 1)  
//    {
//      /* TIME DOMAIN ANALYSIS: Accelerometer RMS Moving AVERAGE */
//      // Evaluate SwExponential Filter by TAU_FILTER on Accelerometer data
//      MotionSP_SwAccRmsFilter(&sTimeDomain.AccRms, &AccCircBuffer,AcceleroODR.Tau, Restart);
//    } 
//    
//   if (td_type == 2)
//    {
//      /* TIME DOMAIN ANALYSIS: Speed and both RMS Moving AVERAGE TAU */
//      MotionSP_evalSpeedFromAccelero(&SpeedTimeDomain,&AccCircBuffer,Restart);
//      // Delete the Speed DC components
//      MotionSP_speedDelOffset(&SpeedTimeDomain_noDC,&SpeedTimeDomain,DC_SMOOTH, Restart);
//      // Evaluate SwExponential Filter by TAU_FILTER on Speed data
//      MotionSP_SwSpeedRmsFilter(&sTimeDomain.SpeedRms,&SpeedTimeDomain_noDC,AcceleroODR.Tau, Restart);
//      // Evaluate SwExponential Filter by TAU_FILTER on Accelerometer data
//      MotionSP_SwAccRmsFilter(&sTimeDomain.AccRms, &AccCircBuffer,AcceleroODR.Tau, Restart);
//    }
//}



void MotionSP_TimeDomainProcess(sAcceleroParam_t *pTimeDomain, Td_Type_t td_type, uint8_t Restart)
{
  MotionSP_SwAccPkEval(&pTimeDomain->AccPeak, &AccCircBuffer);

  if (td_type == TD_SPEED)
  {
    /* TIME DOMAIN ANALYSIS: Speed RMS Moving AVERAGE */
    MotionSP_evalSpeedFromAccelero(&SpeedTimeDomain, &AccCircBuffer, Restart);
    // Delete the Speed DC components
    MotionSP_speedDelOffset(&SpeedTimeDomain_noDC, &SpeedTimeDomain, DC_SMOOTH, Restart);
    // Evaluate SwExponential Filter by TAU_FILTER on Speed data
    MotionSP_SwSpeedRmsFilter(&sTimeDomain.SpeedRms, &SpeedTimeDomain_noDC, AcceleroODR.Tau, Restart);
  }

  if (td_type == TD_ACCELERO)
  {
    /* TIME DOMAIN ANALYSIS: Accelerometer RMS Moving AVERAGE */
    // Evaluate SwExponential Filter by TAU_FILTER on Accelerometer data
    MotionSP_SwAccRmsFilter(&sTimeDomain.AccRms, &AccCircBuffer, AcceleroODR.Tau, Restart);
  }

  if (td_type == TD_BOTH_TAU)
  {
    /* TIME DOMAIN ANALYSIS: Speed and both RMS Moving AVERAGE TAU */
    MotionSP_evalSpeedFromAccelero(&SpeedTimeDomain, &AccCircBuffer, Restart);
    // Delete the Speed DC components
    MotionSP_speedDelOffset(&SpeedTimeDomain_noDC, &SpeedTimeDomain, DC_SMOOTH, Restart);
    // Evaluate SwExponential Filter by TAU_FILTER on Speed data
    MotionSP_SwSpeedRmsFilter(&sTimeDomain.SpeedRms, &SpeedTimeDomain_noDC, AcceleroODR.Tau, Restart);
    // Evaluate SwExponential Filter by TAU_FILTER on Accelerometer data
    MotionSP_SwAccRmsFilter(&sTimeDomain.AccRms, &AccCircBuffer, AcceleroODR.Tau, Restart);
  }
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

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
