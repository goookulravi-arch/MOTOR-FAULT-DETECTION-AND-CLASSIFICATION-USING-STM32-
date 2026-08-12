/**
  ******************************************************************************
  * @file    IIS2DH_driver_HL.h
  * @author  
  * @version V0.0.1
  * @date    12-April-2016
  * @brief   This file contains definitions for the IIS2DH_driver_HL.c firmware driver
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; COPYRIGHT(c) 2016 STMicroelectronics</center></h2>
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
#ifndef __IIS2DH_DRIVER_HL_H
#define __IIS2DH_DRIVER_HL_H

#ifdef __cplusplus
extern "C" {
#endif



/* Includes ------------------------------------------------------------------*/
#include "accelerometer.h"
#include "temperature.h"
#include "IIS2DH_driver.h"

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

/** @addtogroup IIS2DH_Exported_Constants
 * @{
 */

#define IIS2DH_SENSORS_MAX_NUM  2     //!< IIS2DH max number of instances

/** @addtogroup IIS2DH_I2C_Addresses IIS2DH I2C Addresses
  * @{
  */

#define IIS2DH_ADDRESS_LOW      0x30  //!< IIS2DH I2C with SAD[0] = 0
#define IIS2DH_ADDRESS_HIGH     0x32  //!< IIS2DH I2C with SAD[0] = 1

/**
  * @}
  */

/** @addtogroup IIS2DH_ACC_SENSITIVITY
  * @{
  */

#define IIS2DH_ACC_SENSITIVITY_2G_NM      3.91f //!< Sensitivity value for 2g full scale in normal mode [mg/digit]
#define IIS2DH_ACC_SENSITIVITY_2G_HRM     0.98f //!< Sensitivity value for 2g full scale in high-resolution mode [mg/digit]
#define IIS2DH_ACC_SENSITIVITY_2G_LPM    15.63f //!< Sensitivity value for 2g full scale in low-power mode [mg/digit]
#define IIS2DH_ACC_SENSITIVITY_4G_NM      7.81f //!< Sensitivity value for 4g full scale in normal mode [mg/digit]
#define IIS2DH_ACC_SENSITIVITY_4G_HRM     1.95f //!< Sensitivity value for 4g full scale in high-resolution mode [mg/digit]
#define IIS2DH_ACC_SENSITIVITY_4G_LPM    31.25f //!< Sensitivity value for 4g full scale in low-power mode [mg/digit]
#define IIS2DH_ACC_SENSITIVITY_8G_NM     15.63f //!< Sensitivity value for 8g full scale in normal mode [mg/digit]
#define IIS2DH_ACC_SENSITIVITY_8G_HRM     3.91f //!< Sensitivity value for 8g full scale in high-resolution mode [mg/digit]
#define IIS2DH_ACC_SENSITIVITY_8G_LPM    62.50f //!< Sensitivity value for 8g full scale in low-power mode [mg/digit]
#define IIS2DH_ACC_SENSITIVITY_16G_NM    46.95f //!< Sensitivity value for 2g full scale in normal mode [mg/digit]
#define IIS2DH_ACC_SENSITIVITY_16G_HRM   11.72f //!< Sensitivity value for 2g full scale in high-resolution mode [mg/digit]
#define IIS2DH_ACC_SENSITIVITY_16G_LPM  188.68f //!< Sensitivity value for 2g full scale in low-power mode [mg/digit]

/**
  * @}
  */
  
/** @addtogroup IIS2DH_INT_THS_LSB
  * @{
  */

#define IIS2DH_INT_THS_LSB_2G    16             //!< 1 LSb = 16 mg @ FS = 2 g
#define IIS2DH_INT_THS_LSB_4G    32             //!< 1 LSb = 32 mg @ FS = 4 g
#define IIS2DH_INT_THS_LSB_8G    62             //!< 1 LSb = 62 mg @ FS = 8 g
#define IIS2DH_INT_THS_LSB_16G  186             //!< 1 LSb = 186 mg @ FS = 16 g

/**
  * @}
  */

/**
  * @}
  */

/** @addtogroup IIS2DH_Exported_Types
  * @{
  */

/**
  * @brief IIS2DH combo specific data internal structure definition
  */

typedef struct
{
  uint8_t isAccInitialized;
  uint8_t isTempInitialized;
  uint8_t isAccEnabled;
  uint8_t isTempEnabled;
} IIS2DH_Combo_Data_t;

/**
  * @brief IIS2DH accelero specific data internal structure definition
  */

typedef struct
{
  IIS2DH_Combo_Data_t *comboData;       /* Combo data to manage in software enable/disable of the combo sensors */
} IIS2DH_X_Data_t;

/**
  * @brief IIS2DH temperature specific data internal structure definition
  */

typedef struct
{
  IIS2DH_Combo_Data_t *comboData;       /* Combo data to manage in software enable/disable of the combo sensors */
} IIS2DH_T_Data_t;

/**
  * @}
  */

/** @addtogroup IIS2DH_Exported_Variables
  * @{
  */

extern ACCELERO_Drv_t IIS2DH_X_Drv;
extern TEMPERATURE_Drv_t IIS2DH_T_Drv;
extern IIS2DH_Combo_Data_t IIS2DH_Combo_Data[IIS2DH_SENSORS_MAX_NUM];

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

#endif /* __IIS2DH_DRIVER_HL_H */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
