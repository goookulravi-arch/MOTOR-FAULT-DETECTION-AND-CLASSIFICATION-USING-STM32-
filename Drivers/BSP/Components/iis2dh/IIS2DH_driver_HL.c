/**
  ******************************************************************************
  * @file    IIS2DH_driver_HL.c
  * @author  
  * @version V0.0.2
  * @date    03-October-2017
  * @brief   This file provides a set of high-level functions needed to manage
  *          the IIS2DH sensor
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2019 STMicroelectronics International N.V. 
  * All rights reserved.</center></h2>
  *
  * Redistribution and use in source and binary forms, with or without 
  * modification, are permitted, provided that the following conditions are met:
  *
  * 1. Redistribution of source code must retain the above copyright notice, 
  *    this list of conditions and the following disclaimer.
  * 2. Redistributions in binary form must reproduce the above copyright notice,
  *    this list of conditions and the following disclaimer in the documentation
  *    and/or other materials provided with the distribution.
  * 3. Neither the name of STMicroelectronics nor the names of other 
  *    contributors to this software may be used to endorse or promote products 
  *    derived from this software without specific written permission.
  * 4. This software, including modifications and/or derivative works of this 
  *    software, must execute solely and exclusively on microcontroller or
  *    microprocessor devices manufactured by or for STMicroelectronics.
  * 5. Redistribution and use of this software other than as permitted under 
  *    this license is void and will automatically terminate your rights under 
  *    this license. 
  *
  * THIS SOFTWARE IS PROVIDED BY STMICROELECTRONICS AND CONTRIBUTORS "AS IS" 
  * AND ANY EXPRESS, IMPLIED OR STATUTORY WARRANTIES, INCLUDING, BUT NOT 
  * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR A 
  * PARTICULAR PURPOSE AND NON-INFRINGEMENT OF THIRD PARTY INTELLECTUAL PROPERTY
  * RIGHTS ARE DISCLAIMED TO THE FULLEST EXTENT PERMITTED BY LAW. IN NO EVENT 
  * SHALL STMICROELECTRONICS OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
  * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
  * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, 
  * OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF 
  * LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING 
  * NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
  * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "IIS2DH_driver_HL.h"
#include <math.h>
#include <stdlib.h>

/** @addtogroup DRIVERS
  * @{
  */
  
/** @addtogroup BSP
  * @{
  */

/** @addtogroup MOTION_SENSOR
  * @{
  */

/** @addtogroup IIS2DH_DRIVER
  * @{
  */

/* Callable Private function prototypes --------------------------------------*/

static DrvStatusTypeDef IIS2DH_X_Init( DrvContextTypeDef *handle );
static DrvStatusTypeDef IIS2DH_X_DeInit( DrvContextTypeDef *handle );
static DrvStatusTypeDef IIS2DH_X_Sensor_Enable( DrvContextTypeDef *handle );
static DrvStatusTypeDef IIS2DH_X_Sensor_Disable( DrvContextTypeDef *handle );
static DrvStatusTypeDef IIS2DH_X_Get_WhoAmI( DrvContextTypeDef *handle, uint8_t *who_am_i );
static DrvStatusTypeDef IIS2DH_X_Check_WhoAmI( DrvContextTypeDef *handle );
static DrvStatusTypeDef IIS2DH_X_Get_Axes( DrvContextTypeDef *handle, SensorVal_f_t *acceleration );
static DrvStatusTypeDef IIS2DH_X_Get_AxesRaw( DrvContextTypeDef *handle, SensorAxesRaw_t *value );
static DrvStatusTypeDef IIS2DH_X_Get_Sensitivity( DrvContextTypeDef *handle, float *sensitivity );
static DrvStatusTypeDef IIS2DH_X_Get_ODR( DrvContextTypeDef *handle, float *odr );
static DrvStatusTypeDef IIS2DH_X_Set_ODR( DrvContextTypeDef *handle, SensorOdr_t odr );
static DrvStatusTypeDef IIS2DH_X_Set_ODR_Value( DrvContextTypeDef *handle, float odr );
static DrvStatusTypeDef IIS2DH_X_Get_FS( DrvContextTypeDef *handle, float *fs );
static DrvStatusTypeDef IIS2DH_X_Set_FS( DrvContextTypeDef *handle, SensorFs_t fs );
static DrvStatusTypeDef IIS2DH_X_Set_FS_Value( DrvContextTypeDef *handle, float fs );
static DrvStatusTypeDef IIS2DH_X_Get_Axes_Status( DrvContextTypeDef *handle, uint8_t *xyz_Status );
static DrvStatusTypeDef IIS2DH_X_Set_Axes_Status( DrvContextTypeDef *handle, uint8_t *xyz_newStatus );
static DrvStatusTypeDef IIS2DH_X_Read_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t *data);
static DrvStatusTypeDef IIS2DH_X_Write_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t data);
static DrvStatusTypeDef IIS2DH_X_Get_DRDY_Status( DrvContextTypeDef *handle, uint8_t *status );
static DrvStatusTypeDef IIS2DH_X_Get_Int1_Src( DrvContextTypeDef *handle, uint8_t *int1_src );
static DrvStatusTypeDef IIS2DH_X_Get_Int2_Src( DrvContextTypeDef *handle, uint8_t *int2_src );

static DrvStatusTypeDef IIS2DH_T_Init( DrvContextTypeDef *handle );
static DrvStatusTypeDef IIS2DH_T_DeInit( DrvContextTypeDef *handle );
static DrvStatusTypeDef IIS2DH_T_Sensor_Enable( DrvContextTypeDef *handle );
static DrvStatusTypeDef IIS2DH_T_Sensor_Disable( DrvContextTypeDef *handle );
static DrvStatusTypeDef IIS2DH_T_Get_WhoAmI( DrvContextTypeDef *handle, uint8_t *who_am_i );
static DrvStatusTypeDef IIS2DH_T_Check_WhoAmI( DrvContextTypeDef *handle );
static DrvStatusTypeDef IIS2DH_T_Get_Temp( DrvContextTypeDef *handle, float *temperature );
static DrvStatusTypeDef IIS2DH_T_Get_ODR( DrvContextTypeDef *handle, float *odr );
static DrvStatusTypeDef IIS2DH_T_Set_ODR( DrvContextTypeDef *handle, SensorOdr_t odr );
static DrvStatusTypeDef IIS2DH_T_Set_ODR_Value( DrvContextTypeDef *handle, float odr );
static DrvStatusTypeDef IIS2DH_T_Read_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t *data );
static DrvStatusTypeDef IIS2DH_T_Write_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t data );
static DrvStatusTypeDef IIS2DH_T_Get_DRDY_Status( DrvContextTypeDef *handle, uint8_t *status );


/* Private function prototypes -----------------------------------------------*/

static DrvStatusTypeDef IIS2DH_Init( DrvContextTypeDef *handle );
static DrvStatusTypeDef IIS2DH_Sensor_Enable( DrvContextTypeDef *handle );
static DrvStatusTypeDef IIS2DH_Sensor_Disable( DrvContextTypeDef *handle );
static DrvStatusTypeDef IIS2DH_Get_WhoAmI( DrvContextTypeDef *handle, uint8_t *who_am_i );
static DrvStatusTypeDef IIS2DH_Check_WhoAmI( DrvContextTypeDef *handle );
static DrvStatusTypeDef IIS2DH_Get_Axes_Raw( DrvContextTypeDef *handle, int16_t *pData );
static DrvStatusTypeDef IIS2DH_Get_Temp( DrvContextTypeDef *handle, float *temperature );
static DrvStatusTypeDef IIS2DH_Get_ODR( DrvContextTypeDef *handle, float *odr );
static DrvStatusTypeDef IIS2DH_Set_ODR( DrvContextTypeDef *handle, SensorOdr_t odr );
static DrvStatusTypeDef IIS2DH_Set_ODR_Value( DrvContextTypeDef *handle, float odr );
static DrvStatusTypeDef IIS2DH_Get_FS( DrvContextTypeDef *handle, float *fs );
static DrvStatusTypeDef IIS2DH_Set_FS( DrvContextTypeDef *handle, SensorFs_t fs );
static DrvStatusTypeDef IIS2DH_Set_FS_Value( DrvContextTypeDef *handle, float fs );
static DrvStatusTypeDef IIS2DH_Read_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t *data);
static DrvStatusTypeDef IIS2DH_Write_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t data);
static DrvStatusTypeDef IIS2DH_Get_Int1_Src( DrvContextTypeDef *handle, uint8_t *int1_src );
static DrvStatusTypeDef IIS2DH_Get_Int2_Src( DrvContextTypeDef *handle, uint8_t *int2_src );

/** @addtogroup IIS2DH_Exported_Variables
  * @{
  */

/**
  * @brief IIS2DH accelero driver structure
  */
ACCELERO_Drv_t IIS2DH_X_Drv =
{
  IIS2DH_X_Init,
  IIS2DH_X_DeInit,
  IIS2DH_X_Sensor_Enable,
  IIS2DH_X_Sensor_Disable,
  IIS2DH_X_Get_WhoAmI,
  IIS2DH_X_Check_WhoAmI,
  IIS2DH_X_Get_Axes,
  IIS2DH_X_Get_AxesRaw,
  IIS2DH_X_Get_Sensitivity,
  IIS2DH_X_Get_ODR,
  IIS2DH_X_Set_ODR,
  IIS2DH_X_Set_ODR_Value,
  IIS2DH_X_Get_FS,
  IIS2DH_X_Set_FS,
  IIS2DH_X_Set_FS_Value,
  IIS2DH_X_Get_Axes_Status,
  IIS2DH_X_Set_Axes_Status,
  IIS2DH_X_Read_Reg,
  IIS2DH_X_Write_Reg,
  IIS2DH_X_Get_DRDY_Status,
  IIS2DH_X_Get_Int1_Src,
  IIS2DH_X_Get_Int2_Src
};

/**
  * @brief IIS2DH temperature driver structure
  */
TEMPERATURE_Drv_t IIS2DH_T_Drv =
{
  IIS2DH_T_Init,
  IIS2DH_T_DeInit,
  IIS2DH_T_Sensor_Enable,
  IIS2DH_T_Sensor_Disable,
  IIS2DH_T_Get_WhoAmI,
  IIS2DH_T_Check_WhoAmI,
  IIS2DH_T_Get_Temp,
  IIS2DH_T_Get_ODR,
  IIS2DH_T_Set_ODR,
  IIS2DH_T_Set_ODR_Value,
  IIS2DH_T_Read_Reg,
  IIS2DH_T_Write_Reg,
  IIS2DH_T_Get_DRDY_Status  
};

/**
  * @brief IIS2DH combo data structure definition
  */
IIS2DH_Combo_Data_t IIS2DH_Combo_Data[IIS2DH_SENSORS_MAX_NUM];

/**
  * @}
  */

/** @brief IIS2DH interrupt structure definition
  * @{
  */

IIS2DH_InterruptTypeDef_st IIS2DH_Interrupt_st;

/**
  * @}
  */

/** @addtogroup IIS2DH_Callable_Private_Functions
  * @{
  */

/**
  * @brief Initialize the IIS2DH accelerometer sensor
  * @param handle the device handle
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Init( DrvContextTypeDef *handle )
{
  
  /* Check if the IIS2DH temperature sensor is already initialized. */
  /* If yes, skip the initialize function, if not call initialize function */
  if((((IIS2DH_X_Data_t *)(((ACCELERO_Data_t *)(handle->pData))->pComponentData))->comboData->isTempInitialized == 0))
  {
    if(IIS2DH_Init(handle) == COMPONENT_ERROR)
    {
      return COMPONENT_ERROR;
    }
  }
  
  ((IIS2DH_X_Data_t *)(((ACCELERO_Data_t *)(handle->pData))->pComponentData))->comboData->isAccInitialized = 1;
  
  handle->isInitialized = 1;
  
  return COMPONENT_OK;
}

/**
  * @brief Deinitialize the IIS2DH accelerometer sensor
  * @param handle the device handle
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_DeInit( DrvContextTypeDef *handle )
{
  
  /* Check if the IIS2DH temperature sensor is already initialized. */
  /* If yes, skip the initialize function, if not call initialize function */
  if((((IIS2DH_X_Data_t *)(((ACCELERO_Data_t *)(handle->pData))->pComponentData))->comboData->isTempInitialized == 0))
  {
    if(IIS2DH_X_Sensor_Disable(handle) == COMPONENT_ERROR)
    {
      return COMPONENT_ERROR;
    }
  }
  
  ((IIS2DH_X_Data_t *)(((ACCELERO_Data_t *)(handle->pData))->pComponentData))->comboData->isAccInitialized = 0;
  
  handle->isInitialized = 0;
  
  return COMPONENT_OK;
}

/**
  * @brief Enable the IIS2DH accelerometer sensor
  * @param handle the device handle
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Sensor_Enable( DrvContextTypeDef *handle )
{
  
  /* Check if the component is already enabled */
  if ( handle->isEnabled == 1 )
  {
    return COMPONENT_OK;
  }
  
  /* Check if the IIS2DH temperature sensor is already enable. */
  /* If yes, skip the enable function, if not call enable function */
  if((((IIS2DH_X_Data_t *)(((ACCELERO_Data_t *)(handle->pData))->pComponentData))->comboData->isTempEnabled == 0))
  {
    if(IIS2DH_Sensor_Enable(handle) == COMPONENT_ERROR)
    {
      return COMPONENT_ERROR;
    }
  }
  
  /* Enable all axes */
  if ( IIS2DH_X_Activate( (void *)handle ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  ((IIS2DH_X_Data_t *)(((ACCELERO_Data_t *)(handle->pData))->pComponentData))->comboData->isAccEnabled = 1;
  
  handle->isEnabled = 1;
  
  return COMPONENT_OK;
}

/**
  * @brief Disable the IIS2DH accelerometer sensor
  * @param handle the device handle
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Sensor_Disable( DrvContextTypeDef *handle )
{
  
  /* Check if the component is already disabled */
  if ( handle->isEnabled == 0 )
  {
    return COMPONENT_OK;
  }
  
  /* Check if the IIS2DH temperature sensor is still enable. */
  /* If yes, skip the disable function, if not call disable function */
  if((((IIS2DH_X_Data_t *)(((ACCELERO_Data_t *)(handle->pData))->pComponentData))->comboData->isTempEnabled == 0))
  {
    if(IIS2DH_Sensor_Disable(handle) == COMPONENT_ERROR)
    {
      return COMPONENT_ERROR;
    }
  }
  
  ((IIS2DH_X_Data_t *)(((ACCELERO_Data_t *)(handle->pData))->pComponentData))->comboData->isAccEnabled = 0;
  
  handle->isEnabled = 0;
  
  return COMPONENT_OK;
}

/**
  * @brief Get the WHO_AM_I ID of the IIS2DH accelerometer sensor
  * @param handle the device handle
  * @param who_am_i pointer to the value of WHO_AM_I register
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Get_WhoAmI( DrvContextTypeDef *handle, uint8_t *who_am_i )
{
  
  return IIS2DH_Get_WhoAmI( handle, who_am_i );
}

/**
  * @brief Check the WHO_AM_I ID of the IIS2DH accelerometer sensor
  * @param handle the device handle
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Check_WhoAmI( DrvContextTypeDef *handle )
{
  
  return IIS2DH_Check_WhoAmI( handle );
}

/**
  * @brief Get the IIS2DH accelerometer sensor axes
  * @param handle the device handle
  * @param acceleration pointer where the values of the axes are written
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Get_Axes( DrvContextTypeDef *handle, SensorVal_f_t *acceleration )
{
  int16_t dataRaw[3];
  float sensitivity = 0;
  
  /* Read raw data from IIS2DH output registers */
  if ( IIS2DH_Get_Axes_Raw( handle, dataRaw ) == COMPONENT_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  /* Get IIS2DH actual sensitivity */
  if ( IIS2DH_X_Get_Sensitivity( handle, &sensitivity ) == COMPONENT_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  /* Calculate the data. */
  acceleration->AXIS_X = ( int32_t )( (float)dataRaw[0] * sensitivity );
  acceleration->AXIS_Y = ( int32_t )( (float)dataRaw[1] * sensitivity );
  acceleration->AXIS_Z = ( int32_t )( (float)dataRaw[2] * sensitivity );
  
  return COMPONENT_OK;
}

/**
  * @brief Get the IIS2DH accelerometer sensor raw axes
  * @param handle the device handle
  * @param value pointer where the raw values of the axes are written
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Get_AxesRaw( DrvContextTypeDef *handle, SensorAxesRaw_t *value )
{
  int16_t dataRaw[3];
  
  /* Read raw data from IIS2DH output register. */
  if ( IIS2DH_Get_Axes_Raw( handle, dataRaw ) == COMPONENT_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  /* Set the raw data. */
  value->AXIS_X = dataRaw[0];
  value->AXIS_Y = dataRaw[1];
  value->AXIS_Z = dataRaw[2];
  
  return COMPONENT_OK;
}

/**
  * @brief Get the IIS2DH accelerometer sensor sensitivity
  * @param handle the device handle
  * @param sensitivity pointer where the sensitivity value is written
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Get_Sensitivity( DrvContextTypeDef *handle, float *sensitivity )
{

  IIS2DH_Fs_et FullScale;
  IIS2DH_Om_et OperatingMode;
  
  /* Read actual full scale selection from sensor */
  if ( IIS2DH_Get_Fs( (void *)handle, &FullScale ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  /* Read actual operating mode selection from sensor */
  if ( IIS2DH_Get_Om( (void *)handle, &OperatingMode ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  /* Store the sensitivity based on actual full scale. */
  switch( FullScale )
  {
  case IIS2DH_FS_2G:
    switch( OperatingMode )
    {
    case IIS2DH_OM_NM:
      *sensitivity = ( float )IIS2DH_ACC_SENSITIVITY_2G_NM;
      break;
    case IIS2DH_OM_HRM:
      *sensitivity = ( float )IIS2DH_ACC_SENSITIVITY_2G_HRM;
      break;
    case IIS2DH_OM_LPM:
      *sensitivity = ( float )IIS2DH_ACC_SENSITIVITY_2G_LPM;
      break;
    case IIS2DH_OM_NOT_ALLOWED:
      return COMPONENT_ERROR;
    }
    break;
  case IIS2DH_FS_4G:
    switch( OperatingMode )
    {
    case IIS2DH_OM_NM:
      *sensitivity = ( float )IIS2DH_ACC_SENSITIVITY_4G_NM;
      break;
    case IIS2DH_OM_HRM:
      *sensitivity = ( float )IIS2DH_ACC_SENSITIVITY_4G_HRM;
      break;
    case IIS2DH_OM_LPM:
      *sensitivity = ( float )IIS2DH_ACC_SENSITIVITY_4G_LPM;
      break;
    case IIS2DH_OM_NOT_ALLOWED:
      return COMPONENT_ERROR;
    }
    break;
  case IIS2DH_FS_8G:
    switch( OperatingMode )
    {
    case IIS2DH_OM_NM:
      *sensitivity = ( float )IIS2DH_ACC_SENSITIVITY_8G_NM;
      break;
    case IIS2DH_OM_HRM:
      *sensitivity = ( float )IIS2DH_ACC_SENSITIVITY_8G_HRM;
      break;
    case IIS2DH_OM_LPM:
      *sensitivity = ( float )IIS2DH_ACC_SENSITIVITY_8G_LPM;
      break;
    case IIS2DH_OM_NOT_ALLOWED:
      return COMPONENT_ERROR;
    }
    break;
  case IIS2DH_FS_16G:
    switch( OperatingMode )
    {
    case IIS2DH_OM_NM:
      *sensitivity = ( float )IIS2DH_ACC_SENSITIVITY_16G_NM;
      break;
    case IIS2DH_OM_HRM:
      *sensitivity = ( float )IIS2DH_ACC_SENSITIVITY_16G_HRM;
      break;
    case IIS2DH_OM_LPM:
      *sensitivity = ( float )IIS2DH_ACC_SENSITIVITY_16G_LPM;
      break;
    case IIS2DH_OM_NOT_ALLOWED:
      return COMPONENT_ERROR;
    }
    break;
  default:
    *sensitivity = -1.0f;
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Get the IIS2DH accelerometer sensor output data rate
  * @param handle the device handle
  * @param odr pointer where the output data rate is written
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Get_ODR( DrvContextTypeDef *handle, float *odr )
{
  return IIS2DH_Get_ODR( handle, odr );
}

/**
  * @brief Set the IIS2DH accelerometer sensor output data rate
  * @param handle the device handle
  * @param odr the functional output data rate to be set
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Set_ODR( DrvContextTypeDef *handle, SensorOdr_t odr )
{
  return IIS2DH_Set_ODR( handle, odr );
}

/**
  * @brief Set the IIS2DH accelerometer sensor output data rate
  * @param handle the device handle
  * @param odr the output data rate value to be set
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Set_ODR_Value( DrvContextTypeDef *handle, float odr )
{
  
  return IIS2DH_Set_ODR_Value( handle, odr );
}

/**
  * @brief Get the IIS2DH accelerometer sensor full scale
  * @param handle the device handle
  * @param fs pointer where the full scale is written
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Get_FS( DrvContextTypeDef *handle, float *fs )
{
  
  return IIS2DH_Get_FS( handle, fs );
}

/**
  * @brief Set the IIS2DH accelerometer sensor full scale
  * @param handle the device handle
  * @param fs the functional full scale to be set
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Set_FS( DrvContextTypeDef *handle, SensorFs_t fs )
{
  
  return IIS2DH_Set_FS( handle, fs );
}

/**
  * @brief Set the IIS2DH accelerometer sensor full scale
  * @param handle the device handle
  * @param fs the full scale value to be set
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Set_FS_Value( DrvContextTypeDef *handle, float fs )
{
  
  return IIS2DH_Set_FS_Value( handle, fs );
}

/**
  * @brief Set the enabled/disabled status of the IIS2DH accelerometer sensor axes
  * @param handle the device handle
  * @param xyz_newStatus vector of the axes enabled/disabled status
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Set_Axes_Status( DrvContextTypeDef *handle, uint8_t *xyz_newStatus )
{

  if ( IIS2DH_Set_AxisX( (void *)handle, ( xyz_newStatus[0] == 1 ) ? IIS2DH_SET : IIS2DH_RESET ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  if ( IIS2DH_Set_AxisY( (void *)handle, ( xyz_newStatus[1] == 1 ) ? IIS2DH_SET : IIS2DH_RESET ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  if ( IIS2DH_Set_AxisZ( (void *)handle, ( xyz_newStatus[2] == 1 ) ? IIS2DH_SET : IIS2DH_RESET ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Get the enabled/disabled status of the IIS2DH accelerometer sensor axes
  * @param handle the device handle
  * @param xyz_Status the pointer of the axes enabled/disabled status
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Get_Axes_Status( DrvContextTypeDef *handle, uint8_t *xyz_Status )
{
  if ( IIS2DH_Get_AxisX( (void *)handle, (IIS2DH_BitStatus_et*)(xyz_Status+0) ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  if ( IIS2DH_Get_AxisY( (void *)handle, (IIS2DH_BitStatus_et*)(xyz_Status+1) ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  if ( IIS2DH_Get_AxisZ( (void *)handle, (IIS2DH_BitStatus_et*)(xyz_Status+2) ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Read the content of n registers of the IIS2DH accelerometer sensor
  * @param handle the device handle
  * @param reg the first register to be read
  * @param pdata the pointer to the data to be filled with the data to be read
  * @param n the number of registers to be read
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Read_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t *data) {
  
  if ( IIS2DH_Read_Reg( handle, reg, data ) == COMPONENT_ERROR ) {
    
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Write the content of n registers of the IIS2DH accelerometer sensor
  * @param handle the device handle
  * @param reg the first register to be written
  * @param pdata the pointer to the data to be written
  * @param n the number of registers to be written
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Write_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t data) {
  
  if ( IIS2DH_Write_Reg( handle, reg, data ) == COMPONENT_ERROR ) {
    
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
 * @brief Get accelerometer data ready status
 * @param handle the device handle
 * @param status the new data available status
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef IIS2DH_X_Get_DRDY_Status( DrvContextTypeDef *handle, uint8_t *status ) {
  
  uint8_t tmp;
  
  if ( IIS2DH_ReadReg( (void *)handle, IIS2DH_STATUS_REG, 1, &tmp ) == IIS2DH_ERROR ) {
    
    return COMPONENT_ERROR;
  }
  
  tmp &= IIS2DH_ZYXDA_MASK;
  
  if( tmp != 0 )
    *status = 1;
  else
    *status = 0;
  
  return COMPONENT_OK;
}

/**
  * @brief Get the INT1_SRC of the IIS2DH accelerometer sensor
  * @param handle the device handle
  * @param int1_src pointer to the value of INT1_SRC register
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Get_Int1_Src( DrvContextTypeDef *handle, uint8_t *int1_src )
{
  return IIS2DH_Get_Int1_Src( handle, int1_src );
}

/**
  * @brief Get the INT2_SRC of the IIS2DH accelerometer sensor
  * @param handle the device handle
  * @param int2_src pointer to the value of INT2_SRC register
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_X_Get_Int2_Src( DrvContextTypeDef *handle, uint8_t *int2_src )
{
  return IIS2DH_Get_Int2_Src( handle, int2_src );
}

/**
  * @brief Initialize the IIS2DH temperature sensor
  * @param handle the device handle
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_T_Init( DrvContextTypeDef *handle )
{

  /* Check if the IIS2DH humidity sensor is already initialized. */
  /* If yes, skip the initialize function, if not call initialize function */
  if((((IIS2DH_T_Data_t *)(((TEMPERATURE_Data_t *)(handle->pData))->pComponentData))->comboData->isAccInitialized == 0))
  {
    if(IIS2DH_Init(handle) == COMPONENT_ERROR)
    {
      return COMPONENT_ERROR;
    }
  }
  
  ((IIS2DH_T_Data_t *)(((TEMPERATURE_Data_t *)(handle->pData))->pComponentData))->comboData->isTempInitialized = 1;
  
  handle->isInitialized = 1;
  
  return COMPONENT_OK;
}

/**
  * @brief Deinitialize the IIS2DH temperature sensor
  * @param handle the device handle
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_T_DeInit( DrvContextTypeDef *handle )
{

  /* Check if the IIS2DH humidity sensor is already initialized. */
  /* If yes, skip the initialize function, if not call initialize function */
  if((((IIS2DH_T_Data_t *)(((TEMPERATURE_Data_t *)(handle->pData))->pComponentData))->comboData->isAccInitialized == 0))
  {
    if(IIS2DH_T_Sensor_Disable(handle) == COMPONENT_ERROR)
    {
      return COMPONENT_ERROR;
    }
  }
  
  ((IIS2DH_T_Data_t *)(((TEMPERATURE_Data_t *)(handle->pData))->pComponentData))->comboData->isTempInitialized = 0;
  
  handle->isInitialized = 0;
  
  return COMPONENT_OK;
}

/**
  * @brief Enable the IIS2DH temperature sensor
  * @param handle the device handle
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_T_Sensor_Enable( DrvContextTypeDef *handle )
{

  /* Check if the component is already enabled */
  if ( handle->isEnabled == 1 )
  {
    return COMPONENT_OK;
  }
  
  /* Check if the IIS2DH humidity sensor is already enabled. */
  /* If yes, skip the enable function, if not call enable function */
  if((((IIS2DH_T_Data_t *)(((TEMPERATURE_Data_t *)(handle->pData))->pComponentData))->comboData->isAccEnabled == 0))
  {
    if(IIS2DH_Sensor_Enable(handle) == COMPONENT_ERROR)
    {
      return COMPONENT_ERROR;
    }
  }
  
  /* Enable temperature sensor */
  if ( IIS2DH_T_Activate( (void *)handle ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  ((IIS2DH_T_Data_t *)(((TEMPERATURE_Data_t *)(handle->pData))->pComponentData))->comboData->isTempEnabled = 1;
  
  handle->isEnabled = 1;
  
  return COMPONENT_OK;
}

/**
  * @brief Disable the IIS2DH temperature sensor
  * @param handle the device handle
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_T_Sensor_Disable( DrvContextTypeDef *handle )
{

  /* Check if the component is already disabled */
  if ( handle->isEnabled == 0 )
  {
    return COMPONENT_OK;
  }
  
  /* Check if the IIS2DH humidity sensor is still enabled. */
  /* If yes, skip the disable function, if not call disable function */
  if((((IIS2DH_T_Data_t *)(((TEMPERATURE_Data_t *)(handle->pData))->pComponentData))->comboData->isAccEnabled == 0))
  {
    if(IIS2DH_Sensor_Disable(handle) == COMPONENT_ERROR)
    {
      return COMPONENT_ERROR;
    }
  }
  
  ((IIS2DH_T_Data_t *)(((TEMPERATURE_Data_t *)(handle->pData))->pComponentData))->comboData->isTempEnabled = 0;
  
  handle->isEnabled = 0;
  
  return COMPONENT_OK;
}

/**
  * @brief Get the WHO_AM_I ID of the IIS2DH temperature sensor
  * @param handle the device handle
  * @param who_am_i pointer to the value of WHO_AM_I register
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_T_Get_WhoAmI( DrvContextTypeDef *handle, uint8_t *who_am_i )
{

  return IIS2DH_Get_WhoAmI( handle, who_am_i );
}

/**
  * @brief Check the WHO_AM_I ID of the IIS2DH temperature sensor
  * @param handle the device handle
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_T_Check_WhoAmI( DrvContextTypeDef *handle )
{

  return IIS2DH_Check_WhoAmI( handle );
}

/**
  * @brief Get the temperature value of the IIS2DH temperature sensor
  * @param handle the device handle
  * @param temperature pointer where the value is written
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_T_Get_Temp( DrvContextTypeDef *handle, float *temperature )
{
  return IIS2DH_Get_Temp( handle, temperature );
}

/**
  * @brief Get the IIS2DH temperature sensor output data rate
  * @param handle the device handle
  * @param odr pointer where the output data rate is written
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_T_Get_ODR( DrvContextTypeDef *handle, float *odr )
{

  return IIS2DH_Get_ODR( handle, odr );
}

/**
  * @brief Set the IIS2DH temperature sensor output data rate
  * @param handle the device handle
  * @param odr the functional output data rate to be set
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_T_Set_ODR( DrvContextTypeDef *handle, SensorOdr_t odr )
{

  return IIS2DH_Set_ODR( handle, odr );
}

/**
  * @brief Set the IIS2DH temperature sensor output data rate
  * @param handle the device handle
  * @param odr the output data rate value to be set
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_T_Set_ODR_Value( DrvContextTypeDef *handle, float odr )
{

  return IIS2DH_Set_ODR_Value( handle, odr );
}

/**
 * @brief Read the data from register
 * @param handle the device handle
 * @param reg register address
 * @param data register data
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef IIS2DH_T_Read_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t *data ) {

  if ( IIS2DH_Read_Reg( handle, reg, data ) == COMPONENT_ERROR ) {
    
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
 * @brief Write the data to register
 * @param handle the device handle
 * @param reg register address
 * @param data register data
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef IIS2DH_T_Write_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t data ) {

  if ( IIS2DH_Write_Reg( handle, reg, data ) == COMPONENT_ERROR ) {
    
    return COMPONENT_ERROR;
  }

  return COMPONENT_OK;
}

/**
 * @brief Get temperature data ready status
 * @param handle the device handle
 * @param status the data ready status
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef IIS2DH_T_Get_DRDY_Status( DrvContextTypeDef *handle, uint8_t *status ) {
  
  uint8_t tmp;
  
  if ( IIS2DH_ReadReg( (void *)handle, IIS2DH_STATUS_REG_AUX, 1, &tmp ) == IIS2DH_ERROR ) {
    
    return COMPONENT_ERROR;
  }
  
  tmp &= IIS2DH_TDA_MASK;
  
  if( tmp != 0 )
    *status = 1;
  else
    *status = 0;
  
  return COMPONENT_OK;
}

/**
  * @}
  */

/** @addtogroup IIS2DH_Private_Functions
  * @{
  */

/**
  * @brief Initialize the IIS2DH sensor
  * @param handle the device handle
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_Init( DrvContextTypeDef *handle )
{
  /* Set SPI mode */
  if ( IIS2DH_Set_SpiInterface( (void *)handle, IIS2DH_SPI_4_WIRE ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
//  /* Reboot memory content */
//  if ( IIS2DH_MemoryBoot( handle ) == IIS2DH_ERROR )
//  {
//    return COMPONENT_ERROR;
//  }
  
  /* Check the Device Identification */
  if ( IIS2DH_Check_WhoAmI( handle ) == COMPONENT_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  /* Put the device in Power-down mode */
  if ( IIS2DH_Set_PowerDownMode( (void *)handle ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  /* Switch off all axes */
  if ( IIS2DH_X_DeActivate( (void *)handle ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  /* Switch off temperature */
  if ( IIS2DH_T_DeActivate( (void *)handle ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  /* High-pass filter disabled */
  if ( IIS2DH_Set_Hpf( (void *)handle, 0x00 ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
//  /* High-pass filter enabled */
//  if ( IIS2DH_Set_Hpf( (void *)handle, ((uint8_t)IIS2DH_HPF_NORM_MODE | (uint8_t)IIS2DH_HPFCF_3 | (uint8_t)IIS2DH_FDS_ENABLED) ) == IIS2DH_ERROR )
//  {
//    return COMPONENT_ERROR;
//  }
  
  /* Block data update configuration */
  if ( IIS2DH_Set_Bdu( (void *)handle, IIS2DH_BDU_NO_UPDATE ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  /* Big/Little Endian data selection configuration */
  if ( IIS2DH_Set_Ble( (void *)handle, IIS2DH_BLE_LE ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  /* Set the Full-Scale */
  if ( IIS2DH_Set_Fs( (void *)handle, IIS2DH_FS_2G ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }

  /* Operation Mode configuration */
  if ( IIS2DH_Set_Om( (void *)handle, IIS2DH_OM_LPM ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  /* Reset the interruput structure to be used */
  memset(&IIS2DH_Interrupt_st, 0, sizeof(IIS2DH_Interrupt_st));
  
  /* Set interrupt structure for DRDY ***************************************/
  IIS2DH_Interrupt_st.I1_DRDY1 = IIS2DH_ENABLE;     // DRDY1 interrupt on INT1 pin
  IIS2DH_Interrupt_st.H_LACTIVE = 0;                // Interrupt active-high
  IIS2DH_Interrupt_st.LIR_INT1 = IIS2DH_ENABLE;     // Latch interrupt request on INT1
  /* ********************************************************************** */
  
  if ( IIS2DH_Set_InterruptConfig( (void *)handle, &IIS2DH_Interrupt_st ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }

  return COMPONENT_OK;
}

/**
  * @brief Enable the IIS2DH sensor
  * @param handle the device handle
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_Sensor_Enable( DrvContextTypeDef *handle )
{
//  /* Enable all axes */
//  if ( IIS2DH_X_Activate( (void *)handle ) == IIS2DH_ERROR )
//  {
//    return COMPONENT_ERROR;
//  }
//  
//  /* Enable temperature sensor */
//  if ( IIS2DH_T_Activate( (void *)handle ) == IIS2DH_ERROR )
//  {
//    return COMPONENT_ERROR;
//  }
  
  /* Set the output data rate */
  if ( IIS2DH_Set_Odr((void *)handle, IIS2DH_ODR_5376HZ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Disable the IIS2DH sensor
  * @param handle the device handle
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_Sensor_Disable( DrvContextTypeDef *handle )
{
  /* Put the device in Power-down mode */
  if ( IIS2DH_Set_PowerDownMode( (void *)handle ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  /* Enable temperature sensor */
  if ( IIS2DH_T_Activate( (void *)handle ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  /* Disable all axes */
  if ( IIS2DH_X_DeActivate( (void *)handle ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Get the WHO_AM_I ID of the IIS2DH sensor
  * @param handle the device handle
  * @param who_am_i pointer to the value of WHO_AM_I register
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_Get_WhoAmI( DrvContextTypeDef *handle, uint8_t *who_am_i )
{
  
  /* Read WHO AM I register */
  if ( IIS2DH_Get_DeviceID( (void *)handle, who_am_i ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Check the WHO_AM_I ID of the IIS2DH sensor
  * @param handle the device handle
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_Check_WhoAmI( DrvContextTypeDef *handle )
{
  uint8_t who_am_i = 0x00;
  
  if ( IIS2DH_Get_WhoAmI( handle, &who_am_i ) == COMPONENT_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  if ( who_am_i != handle->who_am_i )
  {
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Get the IIS2DH accelerometer sensor raw axes
  * @param handle the device handle
  * @param pData pointer where the raw values of the axes are written
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_Get_Axes_Raw(DrvContextTypeDef *handle, int16_t *pData)
{

  uint8_t regValue[6] = {0, 0, 0, 0, 0, 0};
  IIS2DH_Om_et OperatingMode = IIS2DH_OM_NOT_ALLOWED;
  uint8_t ShiftBits = 0;
  
  uint16_t x_raw;
  uint16_t y_raw;
  uint16_t z_raw;
  uint16_t sign_bit;
  
  /* Read output registers from IIS2DH_ACC_GYRO_OUT_X_L_XL to IIS2DH_ACC_GYRO_OUT_Z_H_XL. */
  if ( IIS2DH_Get_Acceleration( (void *)handle, ( uint8_t* )regValue ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  /* Format the data */
  
  /* Check for the actual Operating Mode */
  if ( IIS2DH_Get_Om((void *)handle, &OperatingMode) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  switch (OperatingMode)
  {
  case IIS2DH_OM_LPM:
    ShiftBits = 8;  //16 - 8
    break;
  case IIS2DH_OM_NM:
    ShiftBits = 6;  //16 - 10
    break;
  case IIS2DH_OM_HRM:
    ShiftBits = 4;  //16 - 12
    break;
  case IIS2DH_OM_NOT_ALLOWED:
    return COMPONENT_ERROR;
  }
  
  // only for BLE = 0
  /* Not adjusted raw data */
  x_raw = ((((uint16_t)regValue[1])<<8) + ((uint16_t)regValue[0])); // X-Axis
  y_raw = ((((uint16_t)regValue[3])<<8) + ((uint16_t)regValue[2])); // Y-Axis
  z_raw = ((((uint16_t)regValue[5])<<8) + ((uint16_t)regValue[4])); // Z-Axis
  
  /* Adjusted raw data **************************************************** */
  
  /* X-Axis */
  sign_bit = x_raw >> 15;
  x_raw >>= ShiftBits;
  if (sign_bit)
  {
    x_raw |= (0xFFFF << (16-ShiftBits));
  }
  pData[0] = (int16_t)x_raw;
  
  /* Y-Axis */
  sign_bit = y_raw >> 15;
  y_raw >>= ShiftBits;
  if (sign_bit)
  {
    y_raw |= (0xFFFF << (16-ShiftBits));
  }
  pData[1] = (int16_t)y_raw;
  
  /* Z-Axis */
  sign_bit = z_raw >> 15;
  z_raw >>= ShiftBits;
  if (sign_bit)
  {
    z_raw |= (0xFFFF << (16-ShiftBits));
  }
  pData[2] = (int16_t)z_raw;
  /* ********************************************************************** */
  
  return COMPONENT_OK;
}

/**
  * @brief Get the temperature value of the IIS2DH sensor
  * @param handle the device handle
  * @param temperature pointer where the value is written
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_Get_Temp( DrvContextTypeDef *handle, float *temperature )
{
  int16_t int16data = 0;
  
  /* Read data from IIS2DH. */
  if ( IIS2DH_Get_Temperature( (void *)handle, &int16data ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  *temperature = (float)int16data;

  return COMPONENT_OK;
}

/**
  * @brief Get the IIS2DH sensor output data rate
  * @param handle the device handle
  * @param odr pointer where the output data rate is written
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_Get_ODR( DrvContextTypeDef *handle, float *odr )
{
  
  IIS2DH_Odr_et odr_low_level;
  
  if ( IIS2DH_Get_Odr( (void *)handle, &odr_low_level ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  switch( odr_low_level )
  {
  case IIS2DH_ODR_POWER_DOWN:
    *odr =  0.0f;
    break;
  case IIS2DH_ODR_1HZ:
    *odr =  1.0f;
    break;
  case IIS2DH_ODR_10HZ:
    *odr =  10.0f;
    break;
  case IIS2DH_ODR_25HZ:
    *odr = 25.0f;
    break;
  case IIS2DH_ODR_50HZ:
    *odr = 50.0f;
    break;
  case IIS2DH_ODR_100HZ:
    *odr = 100.0f;
    break;
  case IIS2DH_ODR_200HZ:
    *odr = 200.0f;
    break;
  case IIS2DH_ODR_400HZ:
    *odr = 400.0f;
    break;
  case IIS2DH_ODR_1620HZ:
    *odr = 1620.0f;
    break;
//  case IIS2DH_ODR_1344HZ:
//    *odr = 1344.0f;
//    break;
        case IIS2DH_ODR_5376HZ:
          *odr = 5376.0f;
          break;
  default:
    *odr = -1.0f;
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Set the IIS2DH sensor output data rate
  * @param handle the device handle
  * @param odr the functional output data rate to be set
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_Set_ODR( DrvContextTypeDef *handle, SensorOdr_t odr )
{
  
  IIS2DH_Odr_et new_odr;
  
  switch( odr )
  {
  case ODR_LOW:
    new_odr = IIS2DH_ODR_1HZ;
    break;
  case ODR_MID_LOW:
    new_odr = IIS2DH_ODR_10HZ;
    break;
  case ODR_MID:
    new_odr = IIS2DH_ODR_50HZ;
    break;
  case ODR_MID_HIGH:
    new_odr = IIS2DH_ODR_200HZ;
    break;
  case ODR_HIGH:
    new_odr = IIS2DH_ODR_400HZ;
    break;
  default:
    return COMPONENT_ERROR;
  }
  
  if ( IIS2DH_Set_Odr( (void *)handle, new_odr ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Set the IIS2DH sensor output data rate
  * @param handle the device handle
  * @param odr the output data rate value to be set
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_Set_ODR_Value( DrvContextTypeDef *handle, float odr )
{
  
  IIS2DH_Odr_et new_odr;
  
  new_odr = ( odr <=     1.0f ) ? IIS2DH_ODR_1HZ
          : ( odr <=    10.0f ) ? IIS2DH_ODR_10HZ
          : ( odr <=    25.0f ) ? IIS2DH_ODR_25HZ
          : ( odr <=    50.0f ) ? IIS2DH_ODR_50HZ
          : ( odr <=   100.0f ) ? IIS2DH_ODR_100HZ
          : ( odr <=   200.0f ) ? IIS2DH_ODR_200HZ
          : ( odr <=   400.0f ) ? IIS2DH_ODR_400HZ
          : ( odr <=  1620.0f ) ? IIS2DH_ODR_1620HZ
          : ( odr <=  1344.0f ) ? IIS2DH_ODR_1344HZ
          :                       IIS2DH_ODR_5376HZ;
  
  if ( IIS2DH_Set_Odr( (void *)handle, new_odr ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Get the IIS2DH sensor Full-Scale
  * @param handle the device handle
  * @param fs pointer where the output data rate is written
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_Get_FS( DrvContextTypeDef *handle, float *fs )
{
  
  IIS2DH_Fs_et fs_low_level;
  
  if ( IIS2DH_Get_Fs( (void *)handle, &fs_low_level ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  switch( fs_low_level )
  {
  case IIS2DH_FS_2G:
    *fs =  2.0f;
    break;
  case IIS2DH_FS_4G:
    *fs =  4.0f;
    break;
  case IIS2DH_FS_8G:
    *fs =  8.0f;
    break;
  case IIS2DH_FS_16G:
    *fs = 16.0f;
    break;
  default:
    *fs = -1.0f;
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Set the IIS2DH sensor Full-Scale
  * @param handle the device handle
  * @param fs the functional Full-Scale to be set
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_Set_FS( DrvContextTypeDef *handle, SensorFs_t fs )
{
  
  IIS2DH_Fs_et new_fs;
  
  switch( fs )
  {
  case FS_LOW:
    new_fs = IIS2DH_FS_2G;
    break;
  case FS_MID:
    new_fs = IIS2DH_FS_4G;
    break;
  case FS_HIGH:
    new_fs = IIS2DH_FS_8G;
    break;
  default:
    return COMPONENT_ERROR;
  }
  
  if ( IIS2DH_Set_Fs( (void *)handle, new_fs ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Set the IIS2DH sensor Full-Scale
  * @param handle the device handle
  * @param fs the output data rate value to be set
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_Set_FS_Value( DrvContextTypeDef *handle, float fs )
{
  
  IIS2DH_Fs_et new_fs;
  
  new_fs = ( fs <= 2.0f ) ? IIS2DH_FS_2G
         : ( fs <= 4.0f ) ? IIS2DH_FS_4G
         : ( fs <= 8.0f ) ? IIS2DH_FS_8G
         :                  IIS2DH_FS_16G;
  
  if ( IIS2DH_Set_Fs( (void *)handle, new_fs ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Read the content of n registers of the IIS2DH accelerometer sensor
  * @param handle the device handle
  * @param reg the first register to be read
  * @param pdata the pointer to the data to be filled with the data to be read
  * @param n the number of registers to be read
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_Read_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t *data) {
  
  if ( IIS2DH_ReadReg( (void *)handle, reg, 1, data ) == IIS2DH_ERROR ) {
    
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Write the content of n registers of the IIS2DH accelerometer sensor
  * @param handle the device handle
  * @param reg the first register to be written
  * @param pdata the pointer to the data to be written
  * @param n the number of registers to be written
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_Write_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t data) {
  
  if ( IIS2DH_WriteReg( (void *)handle, reg, 1, &data ) == IIS2DH_ERROR ) {
    
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Get the INT1_SRC of the IIS2DH accelerometer sensor
  * @param handle the device handle
  * @param int1_src pointer to the value of INT1_SRC register
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_Get_Int1_Src( DrvContextTypeDef *handle, uint8_t *int1_src )
{
  
  /* Read INT1_SRC register */
  if ( IIS2DH_Get_Int1Source( (void *)handle, int1_src ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Get the INT2_SRC of the IIS2DH accelerometer sensor
  * @param handle the device handle
  * @param int2_src pointer to the value of INT2_SRC register
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef IIS2DH_Get_Int2_Src( DrvContextTypeDef *handle, uint8_t *int2_src )
{
  
  /* Read INT2_SRC register */
  if ( IIS2DH_Get_Int2Source( (void *)handle, int2_src ) == IIS2DH_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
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
