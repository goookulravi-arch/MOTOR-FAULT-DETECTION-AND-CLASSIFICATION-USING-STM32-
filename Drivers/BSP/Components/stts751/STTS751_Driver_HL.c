/**
  ******************************************************************************
  * @file    STTS751_Driver_HL.c
  * @author  System LAB
  * @version V0.0.1
  * @date    07-August-2017
  * @brief   This file provides a set of high-level functions needed to manage
             the STTS751 sensor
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
#include "STTS751_Driver_HL.h"
#include <math.h>

/** @addtogroup BSP BSP
 * @{
 */

/** @addtogroup COMPONENTS COMPONENTS
 * @{
 */

/** @addtogroup STTS751 STTS751
 * @{
 */

/** @addtogroup STTS751_Callable_Private_FunctionPrototypes Callable private function prototypes
 * @{
 */

static DrvStatusTypeDef STTS751_T_Init( DrvContextTypeDef *handle );
static DrvStatusTypeDef STTS751_T_DeInit( DrvContextTypeDef *handle );
static DrvStatusTypeDef STTS751_T_Sensor_Enable( DrvContextTypeDef *handle );
static DrvStatusTypeDef STTS751_T_Sensor_Disable( DrvContextTypeDef *handle );
static DrvStatusTypeDef STTS751_T_Get_WhoAmI( DrvContextTypeDef *handle, uint8_t *who_am_i );
static DrvStatusTypeDef STTS751_T_Check_WhoAmI( DrvContextTypeDef *handle );
static DrvStatusTypeDef STTS751_T_Get_Temp( DrvContextTypeDef *handle, float *temperature );
static DrvStatusTypeDef STTS751_T_Get_ODR( DrvContextTypeDef *handle, float *odr );
static DrvStatusTypeDef STTS751_T_Set_ODR( DrvContextTypeDef *handle, SensorOdr_t odr );
static DrvStatusTypeDef STTS751_T_Set_ODR_Value( DrvContextTypeDef *handle, float odr );
//static DrvStatusTypeDef STTS751_T_Get_RES( DrvContextTypeDef *handle, STTS751_Res_et *res );
//static DrvStatusTypeDef STTS751_T_Set_RES( DrvContextTypeDef *handle, STTS751_Res_et res );
static DrvStatusTypeDef STTS751_T_Read_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t *data );
static DrvStatusTypeDef STTS751_T_Write_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t data );
static DrvStatusTypeDef STTS751_T_Get_DRDY_Status( DrvContextTypeDef *handle, uint8_t *status );

/**
 * @}
 */

/** @addtogroup STTS751_Private_Function_Prototypes Private function prototypes
 * @{
 */

static DrvStatusTypeDef STTS751_Init( DrvContextTypeDef *handle );
static DrvStatusTypeDef STTS751_Sensor_Enable( DrvContextTypeDef *handle );
static DrvStatusTypeDef STTS751_Sensor_Disable( DrvContextTypeDef *handle );
static DrvStatusTypeDef STTS751_Get_WhoAmI( DrvContextTypeDef *handle, uint8_t *who_am_i );
static DrvStatusTypeDef STTS751_Check_WhoAmI( DrvContextTypeDef *handle );
static DrvStatusTypeDef STTS751_Get_Temp( DrvContextTypeDef *handle, float *temperature );
static DrvStatusTypeDef STTS751_Get_ODR( DrvContextTypeDef *handle, float *odr );
static DrvStatusTypeDef STTS751_Set_ODR( DrvContextTypeDef *handle, SensorOdr_t odr );
static DrvStatusTypeDef STTS751_Set_ODR_Value( DrvContextTypeDef *handle, float odr );
static DrvStatusTypeDef STTS751_Get_RES( DrvContextTypeDef *handle, STTS751_Res_et *res );
static DrvStatusTypeDef STTS751_Set_RES( DrvContextTypeDef *handle, STTS751_Res_et res );
static DrvStatusTypeDef STTS751_Read_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t *data );
static DrvStatusTypeDef STTS751_Write_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t data );

/**
 * @}
 */

/** @addtogroup STTS751_Private_Variables Private variables
 * @{
 */

/**
 * @brief STTS751 temperature driver structure
 */
TEMPERATURE_Drv_t STTS751_T_Drv =
{
  STTS751_T_Init,
  STTS751_T_DeInit,
  STTS751_T_Sensor_Enable,
  STTS751_T_Sensor_Disable,
  STTS751_T_Get_WhoAmI,
  STTS751_T_Check_WhoAmI,
  STTS751_T_Get_Temp,
  STTS751_T_Get_ODR,
  STTS751_T_Set_ODR,
  STTS751_T_Set_ODR_Value,
  STTS751_T_Read_Reg,
  STTS751_T_Write_Reg,
  STTS751_T_Get_DRDY_Status
};

/**
 * @brief STTS751 combo data structure definition
 */
STTS751_Combo_Data_t STTS751_Combo_Data[STTS751_SENSORS_MAX_NUM];

/**
 * @}
 */

/** @addtogroup STTS751_Callable_Private_Functions Callable private functions
 * @{
 */

/**
 * @brief Initialize the STTS751 temperature sensor
 * @param handle the device handle
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_T_Init( DrvContextTypeDef *handle ) {
  
  /* Call initialize function */
  if(STTS751_Init(handle) == COMPONENT_ERROR)
  {
    return COMPONENT_ERROR;
  }
  
  ((STTS751_T_Data_t *)(((TEMPERATURE_Data_t *)(handle->pData))->pComponentData))->comboData->isTempInitialized = 1;
  
  handle->isInitialized = 1;
  
  return COMPONENT_OK;
}


/**
 * @brief Deinitialize the STTS751 temperature sensor
 * @param handle the device handle
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_T_DeInit( DrvContextTypeDef *handle ) {
  
  /* Call deinitialize function */
  if(STTS751_T_Sensor_Disable(handle) == COMPONENT_ERROR)
  {
    return COMPONENT_ERROR;
  }
  
  ((STTS751_T_Data_t *)(((TEMPERATURE_Data_t *)(handle->pData))->pComponentData))->comboData->isTempInitialized = 0;
  
  handle->isInitialized = 0;
  
  return COMPONENT_OK;
}


/**
 * @brief Enable the STTS751 temperature sensor
 * @param handle the device handle
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_T_Sensor_Enable( DrvContextTypeDef *handle ) {
  
  /* Check if the component is already enabled */
  if ( handle->isEnabled == 1 )
  {
    return COMPONENT_OK;
  }
  
  /* Call enable function */
  if(STTS751_Sensor_Enable(handle) == COMPONENT_ERROR)
  {
    return COMPONENT_ERROR;
  }
  
  ((STTS751_T_Data_t *)(((TEMPERATURE_Data_t *)(handle->pData))->pComponentData))->comboData->isTempEnabled = 1;
  
  handle->isEnabled = 1;
  
  return COMPONENT_OK;
}


/**
 * @brief Disable the STTS751 temperature sensor
 * @param handle the device handle
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_T_Sensor_Disable( DrvContextTypeDef *handle ) {

  /* Check if the component is already disabled */
  if ( handle->isEnabled == 0 )
  {
    return COMPONENT_OK;
  }
  
  /* Call disable function */
  if(STTS751_Sensor_Disable(handle) == COMPONENT_ERROR)
  {
    return COMPONENT_ERROR;
  }
  
  ((STTS751_T_Data_t *)(((TEMPERATURE_Data_t *)(handle->pData))->pComponentData))->comboData->isTempEnabled = 0;
  
  handle->isEnabled = 0;
  
  return COMPONENT_OK;
}

/**
 * @brief Get the WHO_AM_I ID of the STTS751 temperature sensor
 * @param handle the device handle
 * @param who_am_i pointer to the value of WHO_AM_I register
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_T_Get_WhoAmI( DrvContextTypeDef *handle, uint8_t *who_am_i ) {

  return STTS751_Get_WhoAmI( handle, who_am_i );
}

/**
 * @brief Check the WHO_AM_I ID of the STTS751 temperature sensor
 * @param handle the device handle
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_T_Check_WhoAmI( DrvContextTypeDef *handle ) {

  return STTS751_Check_WhoAmI( handle );
}

/**
 * @brief Get the temperature value of the STTS751 temperature sensor
 * @param handle the device handle
 * @param temperature pointer where the value is written
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_T_Get_Temp( DrvContextTypeDef *handle, float *temperature ) {

  return STTS751_Get_Temp( handle, temperature );
}

/**
 * @brief Get the STTS751 temperature sensor output data rate
 * @param handle the device handle
 * @param odr pointer where the output data rate is written
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_T_Get_ODR( DrvContextTypeDef *handle, float *odr ) {

  return STTS751_Get_ODR( handle, odr );
}

/**
 * @brief Set the STTS751 temperature sensor output data rate
 * @param handle the device handle
 * @param odr the functional output data rate to be set
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_T_Set_ODR( DrvContextTypeDef *handle, SensorOdr_t odr ) {

  return STTS751_Set_ODR( handle, odr );
}

/**
 * @brief Set the STTS751 temperature sensor output data rate
 * @param handle the device handle
 * @param odr the output data rate value to be set
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_T_Set_ODR_Value( DrvContextTypeDef *handle, float odr ) {

  return STTS751_Set_ODR_Value( handle, odr );
}

///**
//  * @brief Get the STTS751 temperature sensor resolution
//  * @param handle the device handle
//  * @param res pointer where the resolution is written
//  * @retval COMPONENT_OK in case of success
//  * @retval COMPONENT_ERROR in case of failure
//  */
//static DrvStatusTypeDef STTS751_T_Get_RES( DrvContextTypeDef *handle, STTS751_Res_et *res ) {
//  
//  return STTS751_Get_RES( handle, res );
//}

///**
//  * @brief Set the STTS751 temperature sensor resolution
//  * @param handle the device handle
//  * @param res the functional resolution to be set
//  * @retval COMPONENT_OK in case of success
//  * @retval COMPONENT_ERROR in case of failure
//  */
//static DrvStatusTypeDef STTS751_T_Set_RES( DrvContextTypeDef *handle, STTS751_Res_et res )
//{
//  
//  return STTS751_Set_RES( handle, res );
//}

/**
 * @brief Read the data from register
 * @param handle the device handle
 * @param reg register address
 * @param data register data
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_T_Read_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t *data ) {

  if ( STTS751_Read_Reg( handle, reg, data ) == COMPONENT_ERROR )
  {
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
static DrvStatusTypeDef STTS751_T_Write_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t data ) {

  if ( STTS751_Write_Reg( handle, reg, data ) == COMPONENT_ERROR )
  {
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
static DrvStatusTypeDef STTS751_T_Get_DRDY_Status( DrvContextTypeDef *handle, uint8_t *status ) {

  STTS751_BitStatus_et Busy;

  if ( STTS751_Get_BusyStatus( (void *)handle, &Busy ) == STTS751_ERROR )
  {
    return COMPONENT_ERROR;
  }

  switch( Busy )
  {
    case STTS751_SET:
      *status = 0;
      break;
    case STTS751_RESET:
      *status = 1;
      break;
    default:
      return COMPONENT_ERROR;
  }

  return COMPONENT_OK;
}

/**
 * @}
 */

/** @addtogroup STTS751_Private_Functions Private functions
 * @{
 */

/**
 * @brief Initialize the STTS751 sensor
 * @param handle the device handle
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_Init( DrvContextTypeDef *handle ) {

  if ( STTS751_Check_WhoAmI( handle ) == COMPONENT_ERROR )
  {
    return COMPONENT_ERROR;
  }

  /* Power down the device */
  if ( STTS751_DeActivate( (void *)handle ) == STTS751_ERROR )
  {
    return COMPONENT_ERROR;
  }

  /* Set default ODR */
  if ( STTS751_Set_ODR( handle, ODR_MID_HIGH ) == COMPONENT_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  /* Set the resolution for temperature data */
  if ( STTS751_Set_RES( handle, STTS751_RES_12b ) == COMPONENT_ERROR )
  {
    return COMPONENT_ERROR;
  }

  return COMPONENT_OK;
}

/**
 * @brief Enable the STTS751 sensor
 * @param handle the device handle
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_Sensor_Enable( DrvContextTypeDef *handle ) {
  
  /* Power up the device */
  if ( STTS751_Activate( (void *)handle ) == STTS751_ERROR ) {
    
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
 * @brief Disable the STTS751 sensor
 * @param handle the device handle
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_Sensor_Disable( DrvContextTypeDef *handle ) {

  /* Power down the device */
  if ( STTS751_DeActivate( (void *)handle ) == STTS751_ERROR ) {
    
    return COMPONENT_ERROR;
  }

  return COMPONENT_OK;
}

/**
 * @brief Get the WHO_AM_I ID of the STTS751 sensor
 * @param handle the device handle
 * @param who_am_i pointer to the value of WHO_AM_I register
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_Get_WhoAmI( DrvContextTypeDef *handle, uint8_t *who_am_i ) {
  
  STTS751_DeviceId_st deviceid;
  
  /* Read WHO AM I register */
  if ( STTS751_Get_DeviceID( (void *)handle, &deviceid ) == STTS751_ERROR )
  {
    return COMPONENT_ERROR;
  }
  
  *who_am_i = deviceid.Manufacturer;

  return COMPONENT_OK;
}

/**
 * @brief Check the WHO_AM_I ID of the STTS751 sensor
 * @param handle the device handle
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_Check_WhoAmI( DrvContextTypeDef *handle ) {

  uint8_t who_am_i = 0x00;

  if ( STTS751_Get_WhoAmI( handle, &who_am_i ) == COMPONENT_ERROR ) {
    
    return COMPONENT_ERROR;
  }
  if ( who_am_i != handle->who_am_i ) {
    
    return COMPONENT_ERROR;
  }

  return COMPONENT_OK;
}

/**
 * @brief Get the temperature value of the STTS751 sensor
 * @param handle the device handle
 * @param temperature pointer where the value is written
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_Get_Temp( DrvContextTypeDef *handle, float *temperature ) {

  float tmp = 0.0;
  
  /* Read data from STTS751. */
  if ( STTS751_Get_Temperature( (void *)handle, &tmp ) == STTS751_ERROR ) {
    
    return COMPONENT_ERROR;
  }
  
  *temperature = tmp;
  
  return COMPONENT_OK;
}

/**
 * @brief Get the STTS751 sensor output data rate
 * @param handle the device handle
 * @param odr pointer where the output data rate is written
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_Get_ODR( DrvContextTypeDef *handle, float *odr ) {

  STTS751_Odr_et odr_low_level;

  if ( STTS751_Get_Odr( (void *)handle, &odr_low_level ) == STTS751_ERROR )
  {
    return COMPONENT_ERROR;
  }

  switch( odr_low_level )
  {
    case STTS751_CONV_0HZ0625:
      *odr =  0.0625f;
      break;
    case STTS751_CONV_0HZ125     :
      *odr =  0.125f;
      break;
    case STTS751_CONV_0HZ25     :
      *odr =  0.25f;
      break;
    case STTS751_CONV_0HZ5  :
      *odr = 0.5f;
      break;
    case STTS751_CONV_1HZ:
      *odr =  1.0f;
      break;
    case STTS751_CONV_2HZ     :
      *odr =  2.0f;
      break;
    case STTS751_CONV_4HZ     :
      *odr =  4.0f;
      break;
    case STTS751_CONV_8HZ  :
      *odr = 8.0f;
      break;
    case STTS751_CONV_16HZ  :
      *odr = 16.0f;
      break;
    case STTS751_CONV_32HZ  :
      *odr = 32.0f;
      break;
    default                 :
      *odr = -1.0f;
      return COMPONENT_ERROR;
  }

  return COMPONENT_OK;
}

/**
 * @brief Set the STTS751 sensor output data rate
 * @param handle the device handle
 * @param odr the functional output data rate to be set
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_Set_ODR( DrvContextTypeDef *handle, SensorOdr_t odr ) {

  STTS751_Odr_et new_odr;

  switch( odr )
  {
    case ODR_LOW:
      new_odr = STTS751_CONV_0HZ0625;
      break;
    case ODR_MID_LOW:
      new_odr = STTS751_CONV_0HZ25;
      break;
    case ODR_MID:
      new_odr = STTS751_CONV_1HZ;
      break;
    case ODR_MID_HIGH:
      new_odr = STTS751_CONV_8HZ;
      break;
    case ODR_HIGH:
      new_odr = STTS751_CONV_32HZ;
      break;
    default:
      return COMPONENT_ERROR;
  }

  if ( STTS751_Set_Odr( (void *)handle, new_odr ) == STTS751_ERROR )
  {
    return COMPONENT_ERROR;
  }

  return COMPONENT_OK;
}

/**
 * @brief Set the STTS751 sensor output data rate
 * @param handle the device handle
 * @param odr the output data rate value to be set
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_Set_ODR_Value( DrvContextTypeDef *handle, float odr ) {

  STTS751_Odr_et new_odr;

  new_odr = ( odr <= 0.0625f )  ? STTS751_CONV_0HZ0625
            : ( odr <= 0.125f ) ? STTS751_CONV_0HZ125
            : ( odr <= 0.25f )  ? STTS751_CONV_0HZ25
            : ( odr <= 0.5f )   ? STTS751_CONV_0HZ5
            : ( odr <= 1.0f )   ? STTS751_CONV_1HZ
            : ( odr <= 2.0f )   ? STTS751_CONV_2HZ
            : ( odr <= 4.0f )   ? STTS751_CONV_4HZ
            : ( odr <= 8.0f )   ? STTS751_CONV_8HZ
            : ( odr <= 16.0f )  ? STTS751_CONV_16HZ
            :                     STTS751_CONV_32HZ;

  if ( STTS751_Set_Odr( (void *)handle, new_odr ) == STTS751_ERROR ) {
    
    return COMPONENT_ERROR;
  }

  return COMPONENT_OK;
}

/**
  * @brief Get the STTS751 sensor resolution
  * @param handle the device handle
  * @param res pointer where the resolution is written
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef STTS751_Get_RES( DrvContextTypeDef *handle, STTS751_Res_et *res ) {
  
  if ( STTS751_Get_Res( (void *)handle, res ) == STTS751_ERROR ) {
    
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
  * @brief Set the STTS751 sensor resolution
  * @param handle the device handle
  * @param res the functional resolution to be set
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
  */
static DrvStatusTypeDef STTS751_Set_RES( DrvContextTypeDef *handle, STTS751_Res_et res ) {
  
  if ( STTS751_Set_Res( (void *)handle, res ) == STTS751_ERROR ) {
    
    return COMPONENT_ERROR;
  }
  
  return COMPONENT_OK;
}

/**
 * @brief Read the data from register
 * @param handle the device handle
 * @param reg register address
 * @param data register data
 * @retval COMPONENT_OK in case of success
 * @retval COMPONENT_ERROR in case of failure
 */
static DrvStatusTypeDef STTS751_Read_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t *data ) {

  if ( STTS751_ReadReg( (void *)handle, reg, 1, data ) == STTS751_ERROR ) {
    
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
static DrvStatusTypeDef STTS751_Write_Reg( DrvContextTypeDef *handle, uint8_t reg, uint8_t data ) {

  if ( STTS751_WriteReg( (void *)handle, reg, 1, &data ) == STTS751_ERROR ) {
    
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

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
