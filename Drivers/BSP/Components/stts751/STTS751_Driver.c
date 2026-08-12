/**
  ******************************************************************************
  * @file    STTS751_Driver.c
  * @author  System LAB
  * @version V0.0.1
  * @date    07-August-2017
  * @brief   STTS751 driver file
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; COPYRIGHT(c) 2017 STMicroelectronics</center></h2>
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
#include "STTS751_Driver.h"

#ifdef  USE_FULL_ASSERT_STTS751
#include <stdio.h>
#endif

/** @addtogroup Environmental_Sensor
* @{
*/

/** @defgroup STTS751_DRIVER
* @brief STTS751 DRIVER
* @{
*/

/** @defgroup STTS751_Imported_Function_Prototypes
* @{
*/

extern uint8_t Sensor_IO_Write( void *handle, uint8_t WriteAddr, uint8_t *pBuffer, uint16_t nBytesToWrite );
extern uint8_t Sensor_IO_Read( void *handle, uint8_t ReadAddr, uint8_t *pBuffer, uint16_t nBytesToRead );

/**
* @}
*/

/** @defgroup STTS751_Private_Function_Prototypes
* @{
*/

/**
* @}
*/

/** @defgroup STTS751_Private_Functions
* @{
*/

/**
* @}
*/

/** @defgroup STTS751_Public_Functions
* @{
*/

/*******************************************************************************
* Function Name   : STTS751_ReadReg
* Description   : Generic Reading function. It must be fullfilled with either
*         : I2C or SPI reading functions
* Input       : Register Address
* Output      : Data Read
* Return      : None
*******************************************************************************/
STTS751_Error_et STTS751_ReadReg( void *handle, uint8_t RegAddr, uint16_t NumByteToRead, uint8_t *Data ) {

  if ( NumByteToRead > 1 ) RegAddr |= 0x80;

  if ( Sensor_IO_Read( handle, RegAddr, Data, NumByteToRead ) )
    return STTS751_ERROR;
  else
    return STTS751_OK;
}

/*******************************************************************************
* Function Name   : STTS751_WriteReg
* Description   : Generic Writing function. It must be fullfilled with either
*         : I2C or SPI writing function
* Input       : Register Address, Data to be written
* Output      : None
* Return      : None
*******************************************************************************/
STTS751_Error_et STTS751_WriteReg( void *handle, uint8_t RegAddr, uint16_t NumByteToWrite, uint8_t *Data ) {

  if ( NumByteToWrite > 1 ) RegAddr |= 0x80;

  if ( Sensor_IO_Write( handle, RegAddr, Data, NumByteToWrite ) )
    return STTS751_ERROR;
  else
    return STTS751_OK;
}

/**
* @brief  Get the version of this driver.
* @param  pxVersion pointer to a STTS751_DriverVersion_st structure that contains the version information.
*         This parameter is a pointer to @ref STTS751_DriverVersion_st.
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
STTS751_Error_et STTS751_Get_DriverVersion(STTS751_DriverVersion_st* version) {
  
  version->Major = STTS751_DRIVER_VERSION_MAJOR;
  version->Minor = STTS751_DRIVER_VERSION_MINOR;
  version->Point = STTS751_DRIVER_VERSION_POINT;

  return STTS751_OK;
}

/**
* @brief  Get device type ID.
* @param  *handle Device handle.
* @param  deviceid pointer to the returned device type ID.
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
STTS751_Error_et STTS751_Get_DeviceID(void *handle, STTS751_DeviceId_st* DeviceId) {
  
  STTS751_Error_et retval = STTS751_ERROR;
  
  if((STTS751_ReadReg(handle, STTS751_PRODUCT_ID_REG, 1, &DeviceId->Product)) != STTS751_ERROR)
    if((STTS751_ReadReg(handle, STTS751_MANUFACTURER_ID_REG, 1, &DeviceId->Manufacturer)) != STTS751_ERROR)
      if((STTS751_ReadReg(handle, STTS751_REVISION_ID_REG, 1, &DeviceId->Revision)) != STTS751_ERROR)
        retval = STTS751_OK;
        
  return retval;
}

/**
* @brief  Read STTS751 output registers, and calculate humidity and temperature.
* @param  *handle Device handle.
* @param  humidity pointer to the returned humidity value that must be divided by 10 to get the value in [%].
* @param  temperature pointer to the returned temperature value that must be divided by 10 to get the value in ['C].
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
STTS751_Error_et STTS751_Get_Measurement(void *handle, uint16_t* humidity, int16_t* temperature) {
  
  // if ( STTS751_Get_Temperature( handle, temperature ) == STTS751_ERROR )
    // return STTS751_ERROR;

  return STTS751_OK;
}

/**
* @brief  Read STTS751 output registers. Humidity and temperature.
* @param  *handle Device handle.
* @param  humidity pointer to the returned humidity raw value.
* @param  temperature pointer to the returned temperature raw value.
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
STTS751_Error_et STTS751_Get_RawMeasurement(void *handle, int16_t* humidity, int16_t* temperature)
{
  // uint8_t buffer[4];

  // if(STTS751_ReadReg(handle, STTS751_HR_OUT_L_REG, 4, buffer))
    // return STTS751_ERROR;

  // *humidity = (int16_t)((((uint16_t)buffer[1]) << 8) | (uint16_t)buffer[0]);
  // *temperature = (int16_t)((((uint16_t)buffer[3]) << 8) | (uint16_t)buffer[2]);

  return STTS751_OK;
}

/**
* @brief  Read STTS751 temperature output registers, and calculate temperature.
* @param  *handle Device handle.
* @param  Pointer to the returned temperature value.
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
STTS751_Error_et STTS751_Get_Temperature(void *handle, float *value) {
  
  uint8_t T_int_raw;
  uint8_t T_dec_raw;
  float T_dec = 0.0;
  
  if(STTS751_ReadReg(handle, STTS751_TEMPERATURE_HB, 1, &T_int_raw))
    return STTS751_ERROR;
  
  if(STTS751_ReadReg(handle, STTS751_TEMPERATURE_LB, 1, &T_dec_raw))
    return STTS751_ERROR;
  
  if (T_dec_raw & 0x80)
    T_dec += 0.5;
  if (T_dec_raw & 0x40)
    T_dec += 0.25;
  if (T_dec_raw & 0x20)
    T_dec += 0.125;
  if (T_dec_raw & 0x10)
    T_dec += 0.0625;
  
  *value = (float)((int8_t)T_int_raw) + T_dec;

  return STTS751_OK;
}

/**
* @brief  Read STTS751 temperature output registers.
* @param  *handle Device handle.
* @param  Pointer to the returned temperature raw value.
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
STTS751_Error_et STTS751_Get_TemperatureRaw(void *handle, int16_t* value)
{
  // uint8_t buffer[2];

  // if(STTS751_ReadReg(handle, STTS751_TEMP_OUT_L_REG, 2, buffer))
    // return STTS751_ERROR;

  // *value = (int16_t)((((uint16_t)buffer[1]) << 8) | (uint16_t)buffer[0]);

  return STTS751_OK;
}

/**
* @brief  Get the availability of new data for temperature.
* @param  *handle Device handle.
* @param  busy pointer to the returned status [STTS751_SET/STTS751_RESET].
*         This parameter is a pointer to @ref STTS751_BitStatus_et.
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
STTS751_Error_et STTS751_Get_BusyStatus(void *handle, STTS751_BitStatus_et* busy) {
  
  uint8_t tmp;
  
  if(STTS751_ReadReg(handle, STTS751_STATUS_REG, 1, &tmp))
    return STTS751_ERROR;
  
  *busy = (STTS751_BitStatus_et)((tmp & STTS751_BUSY_MASK)>>STTS751_BUSY_BIT);
  
  return STTS751_OK;
}

/**
* @brief  Exit from power down mode.
* @param  *handle Device handle.
* @param  void.
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
STTS751_Error_et STTS751_Activate(void *handle) {
  
  uint8_t tmp;
  
  if(STTS751_ReadReg(handle, STTS751_CONFIGURATION_REG, 1, &tmp))
    return STTS751_ERROR;
  
  tmp &= ~STTS751_RUN_STOP_MASK;
  
  if(STTS751_WriteReg(handle, STTS751_CONFIGURATION_REG, 1, &tmp))
    return STTS751_ERROR;
  
  return STTS751_OK;
}

/**
* @brief  Put the sensor in power down mode.
* @param  *handle Device handle.
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
STTS751_Error_et STTS751_DeActivate(void *handle) {
  
  uint8_t tmp;
  
  if(STTS751_ReadReg(handle, STTS751_CONFIGURATION_REG, 1, &tmp))
    return STTS751_ERROR;
  
  tmp |= STTS751_RUN_STOP_MASK;
  
  if(STTS751_WriteReg(handle, STTS751_CONFIGURATION_REG, 1, &tmp))
    return STTS751_ERROR;
  
  return STTS751_OK;
}


/**
* @brief  Check if the single measurement has completed.
* @param  *handle Device handle.
* @param  tmp is set to 1, when the measure is completed
* @retval Status [STTS751_ERROR, STTS751_OK]
*/
STTS751_Error_et STTS751_IsMeasurementCompleted(void *handle, STTS751_BitStatus_et* Is_Measurement_Completed) {
  
  uint8_t tmp;
  
  if(STTS751_ReadReg(handle, STTS751_STATUS_REG, 1, &tmp))
    return STTS751_ERROR;
  
  if((tmp & STTS751_BUSY_MASK) == STTS751_BUSY_MASK)
    *Is_Measurement_Completed = STTS751_RESET;
  else
    *Is_Measurement_Completed = STTS751_SET;
  
  return STTS751_OK;
}

/**
* @brief  Set_ humidity and temperature average mode.
* @param  *handle Device handle.
* @param  avgh is the average mode for humidity, this parameter is @ref STTS751_Avgh_et.
* @param  avgt is the average mode for temperature, this parameter is @ref STTS751_Avgt_et.
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
//STTS751_Error_et STTS751_Set_AvgHT(void *handle, STTS751_Avgh_et avgh, STTS751_Avgt_et avgt)
//{
  // uint8_t tmp;

  // STTS751_assert_param(IS_STTS751_AVGH(avgh));
  // STTS751_assert_param(IS_STTS751_AVGT(avgt));

  // if(STTS751_ReadReg(handle, STTS751_AV_CONF_REG, 1, &tmp))
    // return STTS751_ERROR;

  // tmp &= ~(STTS751_AVGH_MASK | STTS751_AVGT_MASK);
  // tmp |= (uint8_t)avgh;
  // tmp |= (uint8_t)avgt;

  // if(STTS751_WriteReg(handle, STTS751_AV_CONF_REG, 1, &tmp))
    // return STTS751_ERROR;

//  return STTS751_OK;
//}

/**
* @brief  Set humidity average mode.
* @param  *handle Device handle.
* @param  avgh is the average mode for humidity, this parameter is @ref STTS751_Avgh_et.
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
//STTS751_Error_et STTS751_Set_AvgH(void *handle, STTS751_Avgh_et avgh)
//{
  // uint8_t tmp;

  // STTS751_assert_param(IS_STTS751_AVGH(avgh));

  // if(STTS751_ReadReg(handle, STTS751_AV_CONF_REG, 1, &tmp))
    // return STTS751_ERROR;

  // tmp &= ~STTS751_AVGH_MASK;
  // tmp |= (uint8_t)avgh;

  // if(STTS751_WriteReg(handle, STTS751_AV_CONF_REG, 1, &tmp))
    // return STTS751_ERROR;

//  return STTS751_OK;
//}

/**
* @brief  Set temperature average mode.
* @param  *handle Device handle.
* @param  avgt is the average mode for temperature, this parameter is @ref STTS751_Avgt_et.
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
//STTS751_Error_et STTS751_Set_AvgT(void *handle, STTS751_Avgt_et avgt)
//{
  // uint8_t tmp;

  // STTS751_assert_param(IS_STTS751_AVGT(avgt));

  // if(STTS751_ReadReg(handle, STTS751_AV_CONF_REG, 1, &tmp))
    // return STTS751_ERROR;

  // tmp &= ~STTS751_AVGT_MASK;
  // tmp |= (uint8_t)avgt;

  // if(STTS751_WriteReg(handle, STTS751_AV_CONF_REG, 1, &tmp))
    // return STTS751_ERROR;

//  return STTS751_OK;
//}

/**
* @brief  Get humidity and temperature average mode.
* @param  *handle Device handle.
* @param  avgh pointer to the returned value with the humidity average mode.
* @param  avgt pointer to the returned value with the temperature average mode.
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
//STTS751_Error_et STTS751_Get_AvgHT(void *handle, STTS751_Avgh_et* avgh, STTS751_Avgt_et* avgt)
//{
  // uint8_t tmp;

  // if(STTS751_ReadReg(handle, STTS751_AV_CONF_REG, 1, &tmp))
    // return STTS751_ERROR;

  // *avgh = (STTS751_Avgh_et)(tmp & STTS751_AVGH_MASK);
  // *avgt = (STTS751_Avgt_et)(tmp & STTS751_AVGT_MASK);

//  return STTS751_OK;
//}

/**
* @brief  Enter or exit from power down mode.
* @param  *handle Device handle.
* @param  status can be STTS751_SET: STTS751 in power down mode.
* @param  status can be STTS751_RESET: STTS751 in active mode.
*         This parameter is a @ref STTS751_BitStatus_et.
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
STTS751_Error_et STTS751_Set_PowerDownMode(void *handle, STTS751_BitStatus_et status) {
  
   uint8_t tmp;

   STTS751_assert_param(IS_STTS751_BitStatus(status));

   if(STTS751_ReadReg(handle, STTS751_CONFIGURATION_REG, 1, &tmp))
     return STTS751_ERROR;

   tmp &= ~STTS751_nRUN_STOP_BIT;
   tmp |= ((uint8_t)(!status)) << STTS751_nRUN_STOP_BIT;

   if(STTS751_WriteReg(handle, STTS751_CONFIGURATION_REG, 1, &tmp))
     return STTS751_ERROR;

  return STTS751_OK;
}

/**
* @brief  Get if STTS751 is in active mode or in power down mode.
* @param  *handle Device handle.
* @param  Pointer to the returned value with STTS751 status.
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
STTS751_Error_et STTS751_Get_PowerDownMode(void *handle, STTS751_BitStatus_et* status) {
  
   uint8_t tmp;

   if(STTS751_ReadReg(handle, STTS751_CONFIGURATION_REG, 1, &tmp))
     return STTS751_ERROR;

   *status = (STTS751_BitStatus_et)(!((tmp & STTS751_nRUN_STOP_BIT) >> STTS751_nRUN_STOP_BIT));

  return STTS751_OK;
}

/**
* @brief  Set the output data rate mode.
* @param  *handle Device handle.
* @param  odr is the output data rate mode.
*         This parameter is a @ref STTS751_Odr_et.
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
STTS751_Error_et STTS751_Set_Odr(void *handle, STTS751_Odr_et odr) {
  
   uint8_t tmp;

   STTS751_assert_param(IS_STTS751_ODR(odr));

   if(STTS751_ReadReg(handle, STTS751_CONVERSION_RATE_REG, 1, &tmp))
     return STTS751_ERROR;

   tmp &= ~STTS751_CONV_MASK;
   tmp |= (uint8_t)odr;

   if(STTS751_WriteReg(handle, STTS751_CONVERSION_RATE_REG, 1, &tmp))
     return STTS751_ERROR;

  return STTS751_OK;
}

/**
* @brief  Get the output data rate mode.
* @param  *handle Device handle.
* @param  Pointer to the returned value with output data rate mode.
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
STTS751_Error_et STTS751_Get_Odr(void *handle, STTS751_Odr_et* odr) {
  
   uint8_t tmp;

   if(STTS751_ReadReg(handle, STTS751_CONVERSION_RATE_REG, 1, &tmp))
     return STTS751_ERROR;

   tmp &= STTS751_CONV_MASK;
   *odr = (STTS751_Odr_et)tmp;

  return STTS751_OK;
}

/**
  * @brief  Set STTS751 resolution for temperature data.
  * @param  *handle Device handle
  * @param  res Resolution
  * @retval Status [STTS751_ERROR, STTS751_OK]
  */
STTS751_Error_et STTS751_Set_Res(void *handle, STTS751_Res_et res) {
  
  uint8_t tmp;
  
  STTS751_assert_param(IS_STTS751_RES(res));
  
  if(STTS751_ReadReg(handle, STTS751_CONFIGURATION_REG, 1, &tmp))
    return STTS751_ERROR;
    
  tmp &= ~STTS751_TRES_MASK;
  tmp |= ((uint8_t)res) << STTS751_TRES_BIT;
  
  if(STTS751_WriteReg(handle, STTS751_CONFIGURATION_REG, 1, &tmp))
    return STTS751_ERROR;
    
  return STTS751_OK;
}

/**
  * @brief  Get STTS751 resolutions for temperature data.
  * @param  *handle Device handle.
  * @param  Buffer to fill with resolution
  * @retval Status [STTS751_ERROR, STTS751_OK]
  */
STTS751_Error_et STTS751_Get_Res(void *handle, STTS751_Res_et* res) {
  
  uint8_t tmp;
  
  if(STTS751_ReadReg(handle, STTS751_CONFIGURATION_REG, 1, &tmp))
    return STTS751_ERROR;
    
  *res = (STTS751_Res_et)((tmp & STTS751_TRES_MASK) >> STTS751_TRES_BIT);
  
  return STTS751_OK;
}

/**
* @brief  Write into the One-Shot register to start a new conversion (nRUN/STOP bit has to be 1).
*         Once the measurement is done, One-Shot register is self-cleared.
* @param  *handle Device handle.
* @retval Error code [STTS751_OK, STTS751_ERROR].
*/
STTS751_Error_et STTS751_StartOneShotMeasurement(void *handle) {
  
  uint8_t tmp = 0xFF;
  
  if(STTS751_WriteReg(handle, STTS751_ONE_SHOT_REG, 1, &tmp))
    return STTS751_ERROR;
  
  return STTS751_OK;
}

#ifdef  USE_FULL_ASSERT_STTS751
/**
* @brief  Reports the name of the source file and the source line number
*         where the assert_param error has occurred.
* @param file: pointer to the source file name
* @param line: assert_param error line source number
* @retval : None
*/
void STTS751_assert_failed(uint8_t* file, uint32_t line)
{
  /* User can add his own implementation to report the file name and line number */
  printf("Wrong parameters value: file %s on line %d\r\n", file, (int)line);

  /* Infinite loop */
  while (1)
  {
  }
}
#endif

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
