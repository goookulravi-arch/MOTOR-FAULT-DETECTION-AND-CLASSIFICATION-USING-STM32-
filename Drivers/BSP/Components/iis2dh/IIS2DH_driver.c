/**
  ******************************************************************************
  * @file    IIS2DH_driver.c
  * @author  
  * @version V0.0.1
  * @date    12-April-2016
  * @brief   IIS2DH Platform Independent Driver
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
#include "IIS2DH_driver.h"

#ifdef  USE_FULL_ASSERT_IIS2DH
#include <stdio.h>
#endif

/** @addtogroup DRIVERS
  * @{
  */
  
/** @addtogroup BSP
  * @{
  */

/** @addtogroup MOTION_SENSOR
  * @{
  */

/** @defgroup IIS2DH_DRIVER
  * @{
  */

/** @defgroup IIS2DH_Imported_Functions
  * @{
  */

extern uint8_t Sensor_IO_Write( void *handle, uint8_t WriteAddr, uint8_t *pBuffer, uint16_t nBytesToWrite );
extern uint8_t Sensor_IO_Read( void *handle, uint8_t ReadAddr, uint8_t *pBuffer, uint16_t nBytesToRead );
extern uint32_t BSP_GetTick( void );

/**
  * @}
  */

/** @defgroup IIS2DH_Private_Functions
  * @{
  */

/*******************************************************************************
  * Function Name : IIS2DH_ReadReg
  * Description   : Generic Reading function. It must be fullfilled with either
  *               : I2C or SPI reading functions
  * Input         : Register Address
  * Output        : Data Read
  * Return        : None
  *******************************************************************************/
IIS2DH_Error_et IIS2DH_ReadReg( void *handle, uint8_t RegAddr, uint16_t NumByteToRead, uint8_t *Data )
{

  if ( NumByteToRead > 1 ) RegAddr |= 0x80;
  
  if ( Sensor_IO_Read( handle, RegAddr, Data, NumByteToRead ) )
    return IIS2DH_ERROR;
  else
    return IIS2DH_OK;
}

/*******************************************************************************
  * Function Name   : IIS2DH_WriteReg
  * Description   : Generic Writing function. It must be fullfilled with either
  *         : I2C or SPI writing function
  * Input       : Register Address, Data to be written
  * Output      : None
  * Return      : None
  *******************************************************************************/
IIS2DH_Error_et IIS2DH_WriteReg( void *handle, uint8_t RegAddr, uint16_t NumByteToWrite, uint8_t *Data )
{

  if ( NumByteToWrite > 1 ) RegAddr |= 0x80;
  
  if ( Sensor_IO_Write( handle, RegAddr, Data, NumByteToWrite ) )
    return IIS2DH_ERROR;
  else
    return IIS2DH_OK;
}

/**
  * @brief  Read identification code by WHO_AM_I register
  * @param  *handle Device handle.
  * @param  Buffer to fill by Device identification Value.
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Get_DeviceID(void *handle, uint8_t* deviceid)
{
  if(IIS2DH_ReadReg(handle, IIS2DH_WHO_AM_I_REG, 1, deviceid))
    return IIS2DH_ERROR;
    
  return IIS2DH_OK;
}

/**
  * @brief  Get the IIS2DH driver version.
  * @param  Version Driver version
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Get_DriverVersion(IIS2DH_DriverVersion_st *Version)
{
  Version->Major = IIS2DH_DriverVersion_Major;
  Version->Minor = IIS2DH_DriverVersion_Minor;
  Version->Point = IIS2DH_DriverVersion_Point;
  
  return IIS2DH_OK;
}

/**
  * @brief  Read IIS2DH temperature output registers, and calculate temperature.
  * @param  *handle Device handle.
  * @param  Pointer to the returned temperature value that must be divided by 10 to get the value in ['C].
  * @retval Error code [IIS2DH_OK, IIS2DH_ERROR].
  */
IIS2DH_Error_et IIS2DH_Get_Temperature(void *handle, int16_t *value) {
  uint8_t buffer[2];
  int16_t T_out;
  
  if(IIS2DH_ReadReg(handle, IIS2DH_OUT_TEMP_L, 2, buffer))
    return IIS2DH_ERROR;
  
  T_out = (*(uint16_t *)buffer)>>8;
    
  *value = T_out;
  
  return IIS2DH_OK;
}

/**
  * @brief  Enable all IIS2DH Axes.
  * @param  *handle Device handle.
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_X_Activate(void *handle)
{
  if( IIS2DH_Set_AxisX(handle, IIS2DH_SET) )
    return IIS2DH_ERROR;
  
  if( IIS2DH_Set_AxisY(handle, IIS2DH_SET) )
    return IIS2DH_ERROR;
  
  if( IIS2DH_Set_AxisZ(handle, IIS2DH_SET) )
    return IIS2DH_ERROR;
  
  return IIS2DH_OK;
}

/**
  * @brief  Disable all IIS2DH Axes.
  * @param  *handle Device handle.
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_X_DeActivate(void *handle)
{
  if( IIS2DH_Set_AxisX(handle, IIS2DH_RESET) )
    return IIS2DH_ERROR;
  
  if( IIS2DH_Set_AxisY(handle, IIS2DH_RESET) )
    return IIS2DH_ERROR;
  
  if( IIS2DH_Set_AxisZ(handle, IIS2DH_RESET) )
    return IIS2DH_ERROR;
    
  return IIS2DH_OK;
}

/**
  * @brief  Enable IIS2DH temperature sensor.
  * @param  *handle Device handle.
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_T_Activate(void *handle) {
  uint8_t tmp = IIS2DH_TEMP_ENABLED;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_TEMP_CFG_REG, 1, &tmp))
    return IIS2DH_ERROR;

  return IIS2DH_OK;
}

/**
  * @brief  Disable IIS2DH temperature sensor.
  * @param  *handle Device handle.
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_T_DeActivate(void *handle) {
  
  uint8_t tmp = IIS2DH_TEMP_DISABLED;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_TEMP_CFG_REG, 1, &tmp))
    return IIS2DH_ERROR;

  return IIS2DH_OK;
}

/**
  * @brief  Reboot memory content
  * @param  *handle Device handle.
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_MemoryBoot(void *handle)
{
  uint8_t tmp;
  uint32_t tk0;
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG5, 1, &tmp))
    return IIS2DH_ERROR;
  
  tmp |= IIS2DH_BOOT_MASK;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_CTRL_REG5, 1, &tmp))
    return IIS2DH_ERROR;
  
  tk0 = BSP_GetTick();

  do
  {
    IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG5, 1, &tmp);
    tmp &= IIS2DH_BOOT_MASK;
  } while ( (tmp != 0x00) && (BSP_GetTick()-tk0) < 1000);  // wait 1000 ms
  
  return IIS2DH_OK;
}

/**
  * @brief  SET/RESET IIS2DH Power Down Mode
  * @param  *handle Device handle.
  * @param  IIS2DH_SET (Active Mode)/IIS2DH_RESET (Power Down Mode)
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Set_PowerDownMode(void *handle)
{
  IIS2DH_assert_param(IS_IIS2DH_BitStatus(pd));
  
  return IIS2DH_Set_Odr(handle, IIS2DH_ODR_POWER_DOWN);
}

/**
  * @brief  Set the IIS2DH High-pass filter
  * @param  *handle Device handle.
  * @param  hpf Register value
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Set_Hpf(void *handle, uint8_t hpf)
{
  uint8_t tmp;
  
  tmp = hpf;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_CTRL_REG2, 1, &tmp))
    return IIS2DH_ERROR;
    
  return IIS2DH_OK;
}

/**
  * @brief  Get the IIS2DH High-pass filter
  * @param  *handle Device handle.
  * @param  hpf Buffer to empty with the register value
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Get_Hpf(void *handle, uint8_t* hpf)
{
  uint8_t tmp;
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG1, 1, &tmp))
    return IIS2DH_ERROR;
    
  *hpf = tmp;
  
  return IIS2DH_OK;
}

/**
  * @brief  Set IIS2DH Output Data Rate
  * @param  *handle Device handle.
  * @param  Output Data Rate
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Set_Odr(void *handle, IIS2DH_Odr_et odr)
{
  uint8_t tmp;
  
  IIS2DH_assert_param(IS_IIS2DH_ODR(odr));
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG1, 1, &tmp))
    return IIS2DH_ERROR;
    
  tmp &= ~IIS2DH_ODR_MASK;
  tmp |= (uint8_t)odr;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_CTRL_REG1, 1, &tmp))
    return IIS2DH_ERROR;
    
  return IIS2DH_OK;
}

/**
  * @brief  Get IIS2DH Output Data Rate
  * @param  *handle Device handle.
  * @param  Buffer to empty with Output Data Rate
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Get_Odr(void *handle, IIS2DH_Odr_et* odr)
{
  uint8_t tmp;
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG1, 1, &tmp))
    return IIS2DH_ERROR;
    
  *odr = (IIS2DH_Odr_et)(tmp & IIS2DH_ODR_MASK);
  
  return IIS2DH_OK;
}

/**
  * @brief  Set IIS2DH Full-Scale
  * @param  *handle Device handle
  * @param  Full-Scale
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Set_Fs(void *handle, IIS2DH_Fs_et fs)
{
  uint8_t tmp;
  
  IIS2DH_assert_param(IS_IIS2DH_FS(fs));
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG4, 1, &tmp))
    return IIS2DH_ERROR;
    
  tmp &= ~IIS2DH_FS_MASK;
  tmp |= (uint8_t)fs;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_CTRL_REG4, 1, &tmp))
    return IIS2DH_ERROR;
    
  return IIS2DH_OK;
}

/**
  * @brief  Get IIS2DH Full-Scale
  * @param  *handle Device handle.
  * @param  Buffer to empty with Full-Scale
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Get_Fs(void *handle, IIS2DH_Fs_et* fs)
{
  uint8_t tmp;
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG4, 1, &tmp))
    return IIS2DH_ERROR;
    
  *fs = (IIS2DH_Fs_et)(tmp & IIS2DH_FS_MASK);
  
  return IIS2DH_OK;
}

/**
  * @brief  Set SPI mode: 3 Wire Interface or 4 Wire Interface
  * @param  *handle Device handle.
  * @param  IIS2DH_SPI_3_WIRE, IIS2DH_SPI_4_WIRE
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Set_SpiInterface(void *handle, IIS2DH_SPIMode_et spimode)
{
  uint8_t tmp;
  
  IIS2DH_assert_param(IS_IIS2DH_SPIMode(spimode));
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG4, 1, &tmp))
    return IIS2DH_ERROR;
    
  tmp &= ~IIS2DH_SIM_MASK;
  tmp |= (uint8_t)spimode;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_CTRL_REG4, 1, &tmp))
    return IIS2DH_ERROR;
    
  return IIS2DH_OK;
}

/**
  * @brief  Get SPI mode: 3 Wire Interface or 4 Wire Interface
  * @param  *handle Device handle.
  * @param  Buffet to empty with spi mode read from Sensor
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Get_SpiInterface(void *handle, IIS2DH_SPIMode_et* spimode)
{
  uint8_t tmp;
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG4, 1, &tmp))
    return IIS2DH_ERROR;
    
  *spimode = (IIS2DH_SPIMode_et)(tmp & IIS2DH_SIM_MASK);
  
  return IIS2DH_OK;
}

/**
  * @brief  Set Operation Mode
  * @param  *handle Device handle.
  * @param  IIS2DH_OM_NM, IIS2DH_OM_LPM, IIS2DH_OM_HRM
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Set_Om(void *handle, IIS2DH_Om_et om)
{
  uint8_t lp_status;
  uint8_t hr_status;
  uint8_t tmp;
  
  IIS2DH_assert_param(IS_IIS2DH_OM(om));
  
  switch (om)
  {
  case IIS2DH_OM_NM:
    lp_status = 0;
    hr_status = 0;
    break;
  case IIS2DH_OM_LPM:
    lp_status = 1;
    hr_status = 0;
    break;
  case IIS2DH_OM_HRM:
    lp_status = 0;
    hr_status = 1;
    break;
  case IIS2DH_OM_NOT_ALLOWED:
	return IIS2DH_ERROR;
  }
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG1, 1, &tmp))
    return IIS2DH_ERROR;

  tmp &= ~IIS2DH_LPEN_MASK;
  tmp |= lp_status << IIS2DH_LPEN_BIT;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_CTRL_REG1, 1, &tmp))
    return IIS2DH_ERROR;
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG4, 1, &tmp))
    return IIS2DH_ERROR;
    
  tmp &= ~IIS2DH_HR_MASK;
  tmp |= hr_status << IIS2DH_HR_BIT;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_CTRL_REG4, 1, &tmp))
    return IIS2DH_ERROR;
    
  return IIS2DH_OK;
}

/**
  * @brief  Get Operating Mode
  * @param  *handle Device handle.
  * @param  Buffer to empty with thw operatim mode read from sensor
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Get_Om(void *handle, IIS2DH_Om_et* om)
{
  uint8_t lp_status;
  uint8_t hr_status;
  uint8_t tmp;
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG1, 1, &tmp))
    return IIS2DH_ERROR;
    
  lp_status = (tmp & IIS2DH_LPEN_MASK) >> IIS2DH_LPEN_BIT ;
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG4, 1, &tmp))
    return IIS2DH_ERROR;
    
  hr_status = (tmp & IIS2DH_HR_MASK) >> IIS2DH_HR_BIT ;
  
  switch (lp_status)
  {
  case 0:
    switch (hr_status)
    {
    case 0:
      *om = IIS2DH_OM_NM;
      break;
    case 1:
      *om = IIS2DH_OM_HRM;
      break;
    }
    break;
  case 1:
    switch (hr_status)
    {
    case 0:
      *om = IIS2DH_OM_LPM;
      break;
    case 1:
      *om = IIS2DH_OM_NOT_ALLOWED;
      break;
    }
    break;
  }
  
  return IIS2DH_OK;
}

/**
  * @brief  Set Block Data Mode
  * @detail It is recommended to set BDU bit to '1'.
  * @detail This feature avoids reading LSB and MSB related to different samples.
  * @param  *handle Device handle.
  * @param  IIS2DH_BDU_CONTINUOUS_UPDATE, IIS2DH_BDU_NO_UPDATE
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Set_Bdu(void *handle, IIS2DH_Bdu_et bdu)
{
  uint8_t tmp;
  
  IIS2DH_assert_param(IS_IIS2DH_BDUMode(bdu));
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG4, 1, &tmp))
    return IIS2DH_ERROR;
    
  tmp &= ~IIS2DH_BDU_MASK;
  tmp |= ((uint8_t)bdu);
  
  if(IIS2DH_WriteReg(handle, IIS2DH_CTRL_REG4, 1, &tmp))
    return IIS2DH_ERROR;
    
  return IIS2DH_OK;
}

/**
  * @brief  Get Block Data Mode
  * @param  *handle Device handle.
  * @param  Buffer to empty with the bdu mode read from sensor
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Get_Bdu(void *handle, IIS2DH_Bdu_et* bdu)
{
  uint8_t tmp;
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG4, 1, &tmp))
    return IIS2DH_ERROR;
    
  *bdu = (IIS2DH_Bdu_et)(tmp & IIS2DH_BDU_MASK);
  
  return IIS2DH_OK;
}

/**
  * @brief  Set Big/Little Endian data selection
  * @detail The BLE function can be activated only in high-resolution mode.
  * @param  *handle Device handle.
  * @param  IIS2DH_BLE_LE, IIS2DH_BLE_BE
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Set_Ble(void *handle, IIS2DH_Ble_et ble)
{
  uint8_t tmp;
  
  IIS2DH_assert_param(IS_IIS2DH_BLEMode(bdu));
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG4, 1, &tmp))
    return IIS2DH_ERROR;
    
  tmp &= ~IIS2DH_BLE_MASK;
  tmp |= ((uint8_t)ble);
  
  if(IIS2DH_WriteReg(handle, IIS2DH_CTRL_REG4, 1, &tmp))
    return IIS2DH_ERROR;
    
  return IIS2DH_OK;
}

/**
  * @brief  Get Big/Little Endian data selection
  * @param  *handle Device handle.
  * @param  Buffer to empty with the Big/Little Endian data selection mode read from sensor
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Get_Ble(void *handle, IIS2DH_Ble_et* ble)
{
  uint8_t tmp;
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG4, 1, &tmp))
    return IIS2DH_ERROR;
    
  *ble = (IIS2DH_Ble_et)(tmp & IIS2DH_BLE_MASK);
  
  return IIS2DH_OK;
}

/**
  * @brief  Set IIS2DH X-Axis Status
  * @param  *handle Device handle.
  * @param  newValue for the axis status
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Set_AxisX(void *handle, IIS2DH_BitStatus_et newValue)
{
  uint8_t tmp;
  
  IIS2DH_assert_param(IS_IIS2DH_BitStatus(newValue));
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG1, 1, &tmp))
    return IIS2DH_ERROR;
    
  tmp &= ~IIS2DH_XEN_MASK;
  tmp |= (((uint8_t)newValue) << IIS2DH_XEN_BIT);
  
  if(IIS2DH_WriteReg(handle, IIS2DH_CTRL_REG1, 1, &tmp))
    return IIS2DH_ERROR;
    
  return IIS2DH_OK;
}

/**
  * @brief  Get IIS2DH X-Axis Status
  * @param  *handle Device handle.
  * @param  Buffer to empty with the axis status read from sensor
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Get_AxisX(void *handle, IIS2DH_BitStatus_et* value)
{
  uint8_t tmp;
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG1, 1, &tmp))
    return IIS2DH_ERROR;
    
  *value = (IIS2DH_BitStatus_et)((tmp & IIS2DH_XEN_MASK) >> IIS2DH_XEN_BIT);
  
  return IIS2DH_OK;
}

/**
  * @brief  Set IIS2DH Y-Axis Status
  * @param  *handle Device handle.
  * @param  newValue for the axis status
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Set_AxisY(void *handle, IIS2DH_BitStatus_et newValue)
{
  uint8_t tmp;
  
  IIS2DH_assert_param(IS_IIS2DH_BitStatus(newValue));
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG1, 1, &tmp))
    return IIS2DH_ERROR;
    
  tmp &= ~IIS2DH_YEN_MASK;
  tmp |= (((uint8_t)newValue) << IIS2DH_YEN_BIT);
  
  if(IIS2DH_WriteReg(handle, IIS2DH_CTRL_REG1, 1, &tmp))
    return IIS2DH_ERROR;
    
  return IIS2DH_OK;
}

/**
  * @brief  Get IIS2DH Y-Axis Status
  * @param  *handle Device handle.
  * @param  Buffer to empty with the axis status read from sensor
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Get_AxisY(void *handle, IIS2DH_BitStatus_et* value)
{
  uint8_t tmp;
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG1, 1, &tmp))
    return IIS2DH_ERROR;
    
  *value = (IIS2DH_BitStatus_et)((tmp & IIS2DH_YEN_MASK) >> IIS2DH_YEN_BIT);
  
  return IIS2DH_OK;
}

/**
  * @brief  Set IIS2DH Z-Axis Status
  * @param  *handle Device handle.
  * @param  newValue for the axis status
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Set_AxisZ(void *handle, IIS2DH_BitStatus_et newValue)
{
  uint8_t tmp;
  
  IIS2DH_assert_param(IS_IIS2DH_BitStatus(newValue));
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG1, 1, &tmp))
    return IIS2DH_ERROR;
    
  tmp &= ~IIS2DH_ZEN_MASK;
  tmp |= (((uint8_t)newValue) << IIS2DH_ZEN_BIT);
  
  if(IIS2DH_WriteReg(handle, IIS2DH_CTRL_REG1, 1, &tmp))
    return IIS2DH_ERROR;
    
  return IIS2DH_OK;
}

/**
  * @brief  Get IIS2DH Z-Axis Status
  * @param  *handle Device handle.
  * @param  Buffer to empty with the axis status read from sensor
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Get_AxisZ(void *handle, IIS2DH_BitStatus_et* value)
{
  uint8_t tmp;
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG1, 1, &tmp))
    return IIS2DH_ERROR;
    
  *value = (IIS2DH_BitStatus_et)((tmp & IIS2DH_ZEN_MASK) >> IIS2DH_ZEN_BIT);
  
  return IIS2DH_OK;
}

/**
  * @brief  Read Acceleration output register
  * @param  *handle Device handle
  * @param  Buffer to empty with the accelerations read from sensor
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Get_Acceleration(void *handle, uint8_t *buff)
{
  if( IIS2DH_ReadReg(handle, IIS2DH_OUT_X_L, 6, buff))
    return IIS2DH_ERROR;
  
  return IIS2DH_OK;
}

/**
  * @brief  Read value by INT1_SRC register
  * @param  *handle Device handle.
  * @param  Source to fill by the register value
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Get_Int1Source(void *handle, uint8_t* Source)
{
  if(IIS2DH_ReadReg(handle, IIS2DH_INT1_SRC, 1, Source))
    return IIS2DH_ERROR;
    
  return IIS2DH_OK;
}

/**
  * @brief  Read value by INT2_SRC register
  * @param  *handle Device handle.
  * @param  Source to fill by the register value
  * @retval Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Get_Int2Source(void *handle, uint8_t* Source)
{
  if(IIS2DH_ReadReg(handle, IIS2DH_INT2_SRC, 1, Source))
    return IIS2DH_ERROR;
    
  return IIS2DH_OK;
}

/**
  * @brief   Set Interrupt Configuration
  * @param  *handle Device handle.
  * @param  IIS2DH Interrupt configuration structure
  * @retval  Status [IIS2DH_ERROR, IIS2DH_OK]
  */
IIS2DH_Error_et IIS2DH_Set_InterruptConfig(void *handle, IIS2DH_InterruptTypeDef_st* pIIS2DHInt)
{
  uint8_t buff;
  
  /* CTRL_REG3 (22h) ****************************************************** */
  buff = 0x00;
  buff |= pIIS2DHInt->I1_OVERRUN << IIS2DH_I1_OVERRUN_BIT;
  buff |= pIIS2DHInt->I1_WTM << IIS2DH_I1_WTM_BIT;
  buff |= pIIS2DHInt->I1_DRDY2 << IIS2DH_I1_DRDY2_BIT;
  buff |= pIIS2DHInt->I1_DRDY1 << IIS2DH_I1_DRDY1_BIT;
  buff |= pIIS2DHInt->I1_AOI2 << IIS2DH_I1_AOI2_BIT;
  buff |= pIIS2DHInt->I1_AOI1 << IIS2DH_I1_AOI1_BIT;
  buff |= pIIS2DHInt->I1_CLICK << IIS2DH_I1_CLICK_BIT;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_CTRL_REG3, 1, &buff))
    return IIS2DH_ERROR;
  
  /* CTRL_REG5 (24h) ****************************************************** */
  
  if(IIS2DH_ReadReg(handle, IIS2DH_CTRL_REG5, 1, &buff))
    return IIS2DH_ERROR;
  
  buff &= 0xC0;
  buff |= pIIS2DHInt->LIR_INT1 << IIS2DH_LIR_INT1_BIT;
  buff |= pIIS2DHInt->D4D_INT1 << IIS2DH_D4D_INT1_BIT;
  buff |= pIIS2DHInt->LIR_INT2 << IIS2DH_LIR_INT2_BIT;
  buff |= pIIS2DHInt->D4D_INT2 << IIS2DH_D4D_INT2_BIT;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_CTRL_REG5, 1, &buff))
    return IIS2DH_ERROR;
  
  /* CTRL_REG6 (25h) ***************************************************** */
  buff = 0x00;
  buff |= pIIS2DHInt->I2_CLICKen << IIS2DH_I2_CLICKen_BIT;
  buff |= pIIS2DHInt->I2_INT1 << IIS2DH_I2_INT1_BIT;
  buff |= pIIS2DHInt->I2_INT2 << IIS2DH_I2_INT2_BIT;
  buff |= pIIS2DHInt->BOOT_I2 << IIS2DH_BOOT_I2_BIT;
  buff |= pIIS2DHInt->P2_ACT << IIS2DH_P2_ACT_BIT;
  buff |= pIIS2DHInt->H_LACTIVE << IIS2DH_H_LACTIVE_BIT;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_CTRL_REG6, 1, &buff))
    return IIS2DH_ERROR;
  
  /* INT1_CFG (30h) ****************************************************** */
  buff = 0x00;
  buff |= pIIS2DHInt->AOI_6D_INT1 << IIS2DH_AOI_6D_BIT;
  buff |= pIIS2DHInt->ZHIE_ZUPE_INT1 << IIS2DH_ZHIE_BIT;
  buff |= pIIS2DHInt->ZLIE_ZDOWNE_INT1 << IIS2DH_ZLIE_BIT;
  buff |= pIIS2DHInt->YHIE_YUPE_INT1 << IIS2DH_YHIE_BIT;
  buff |= pIIS2DHInt->YLIE_YDOWNE_INT1 << IIS2DH_YLIE_BIT;
  buff |= pIIS2DHInt->XHIE_XUPE_INT1 << IIS2DH_XHIE_BIT;
  buff |= pIIS2DHInt->XLIE_XDOWNE_INT1 << IIS2DH_XLIE_BIT;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_INT1_CFG, 1, &buff))
    return IIS2DH_ERROR;
  
  /* INT1_THS (32h) ****************************************************** */
  buff = pIIS2DHInt->INT1_THS;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_INT1_THS, 1, &buff))
    return IIS2DH_ERROR;

  /* INT1_DURATION (33h) ************************************************** */
  buff = pIIS2DHInt->INT1_DURATION;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_INT1_DURATION, 1, &buff))
    return IIS2DH_ERROR;

  /* INT2_CFG (34h) ******************************************************* */
  buff = 0x00;
  buff |= pIIS2DHInt->AOI_6D_INT2 << IIS2DH_AOI_6D_BIT;
  buff |= pIIS2DHInt->ZHIE_INT2 << IIS2DH_ZHIE_BIT;
  buff |= pIIS2DHInt->ZLIE_INT2 << IIS2DH_ZLIE_BIT;
  buff |= pIIS2DHInt->YHIE_INT2 << IIS2DH_YHIE_BIT;
  buff |= pIIS2DHInt->YLIE_INT2 << IIS2DH_YLIE_BIT;
  buff |= pIIS2DHInt->XHIE_INT2 << IIS2DH_XHIE_BIT;
  buff |= pIIS2DHInt->XLIE_INT2 << IIS2DH_XLIE_BIT;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_INT2_CFG, 1, &buff))
    return IIS2DH_ERROR;
  
  /* INT2_THS (36h) ****************************************************** */
  buff = pIIS2DHInt->INT2_THS;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_INT2_THS, 1, &buff))
    return IIS2DH_ERROR;

  /* INT2_DURATION (37h) ************************************************** */
  buff = pIIS2DHInt->INT2_DURATION;
  
  if(IIS2DH_WriteReg(handle, IIS2DH_INT2_DURATION, 1, &buff))
    return IIS2DH_ERROR;

  return IIS2DH_OK;
}

/**
* @brief   Get Interrupt Configuration
* @param  *handle Device handle.
* @param  IIS2DH Interrupt configuration structure
* @retval  Status [IIS2DH_ERROR, IIS2DH_OK]
*/
IIS2DH_Error_et IIS2DH_Get_InterruptConfig(void *handle, IIS2DH_InterruptTypeDef_st* pIIS2DHInt)
{
  return IIS2DH_OK;
}

#ifdef  USE_FULL_ASSERT_IIS2DH
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param file: pointer to the source file name
  * @param line: assert_param error line source number
  * @retval : None
  */
void IIS2DH_assert_failed(uint8_t* file, uint32_t line)
{
  /* User can add his own implementation to report the file name and line number */
  printf("Wrong parameters tmp: file %s on line %d\r\n", file, (int)line);
  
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

/**
  * @}
  */

/**
  * @}
  */

/******************* (C) COPYRIGHT 2016 STMicroelectronics *****END OF FILE****/
