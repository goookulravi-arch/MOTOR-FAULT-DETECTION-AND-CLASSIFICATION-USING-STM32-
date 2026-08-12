/**
  ******************************************************************************
  * @file    STTS751_Driver_HL.h
  * @author  System LAB
  * @version V0.0.1
  * @date    07-August-2017
  * @brief   This file contains definitions for the STTS751_Driver_HL.c firmware driver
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __STTS751_DRIVER_HL_H
#define __STTS751_DRIVER_HL_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "temperature.h"

/* Include sensor component drivers. */
#include "STTS751_Driver.h"

/** @addtogroup BSP BSP
 * @{
 */

/** @addtogroup COMPONENTS COMPONENTS
 * @{
 */

/** @addtogroup STTS751 STTS751
 * @{
 */

/** @addtogroup STTS751_Public_Constants Public constants
 * @{
 */

#define STTS751_SENSORS_MAX_NUM  1      //!< STTS751 max number of instances

/** @addtogroup STTS751_SMBus_Addresses STTS751 SMBus Addresses
 * @{
 */

#define STTS751_ADDRESS_DEFAULT  0x94   //!< STTS751 SMBus Address */

/**
 * @}
 */

/**
 * @}
 */

/** @addtogroup STTS751_Public_Types STTS751 Public Types
 * @{
 */

/**
 * @brief STTS751 combo specific data internal structure definition
 */
typedef struct
{
  uint8_t isTempInitialized;
  uint8_t isTempEnabled;
} STTS751_Combo_Data_t;

/**
 * @brief STTS751 temperature specific data internal structure definition
 */
typedef struct
{
  STTS751_Combo_Data_t *comboData;       /* Combo data to manage in software enable/disable of the combo sensors */
} STTS751_T_Data_t;

/**
 * @}
 */

/** @addtogroup STTS751_Public_Variables Public variables
 * @{
 */

extern TEMPERATURE_Drv_t STTS751_T_Drv;
extern STTS751_Combo_Data_t STTS751_Combo_Data[STTS751_SENSORS_MAX_NUM];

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

#endif /* __STTS751_DRIVER_HL_H */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
