/**
  ******************************************************************************
  * @file    STTS751_Driver.h
  * @author  System LAB
  * @version V0.0.1
  * @date    07-August-2017
  * @brief   STTS751 driver header file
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
#ifndef __STTS751_DRIVER__H
#define __STTS751_DRIVER__H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Uncomment the line below to expanse the "assert_param" macro in the drivers code */
#define USE_FULL_ASSERT_STTS751

/* Exported macro ------------------------------------------------------------*/
#ifdef  USE_FULL_ASSERT_STTS751

/**
* @brief  The assert_param macro is used for function's parameters check.
* @param  expr: If expr is false, it calls assert_failed function which reports
*         the name of the source file and the source line number of the call
*         that failed. If expr is true, it returns no value.
* @retval None
*/
#define STTS751_assert_param(expr) ((expr) ? (void)0 : STTS751_assert_failed((uint8_t *)__FILE__, __LINE__))
/* Exported functions ------------------------------------------------------- */
void STTS751_assert_failed(uint8_t* file, uint32_t line);
#else
#define STTS751_assert_param(expr) ((void)0)
#endif /* USE_FULL_ASSERT_STTS751 */

/** @addtogroup Environmental_Sensor
* @{
*/

/** @addtogroup STTS751_DRIVER
* @{
*/

/* Exported Types -------------------------------------------------------------*/
/** @defgroup STTS751_Exported_Types
* @{
*/

/**
* @brief  Error code type.
*/
typedef enum {STTS751_OK = (uint8_t)0, STTS751_ERROR = !STTS751_OK} STTS751_Error_et;

/**
* @brief  State type.
*/
typedef enum {STTS751_DISABLE = (uint8_t)0, STTS751_ENABLE = !STTS751_DISABLE} STTS751_State_et;
#define IS_STTS751_State(MODE) ((MODE == STTS751_ENABLE) || (MODE == STTS751_DISABLE))

/**
* @brief  Bit status type.
*/
typedef enum {STTS751_RESET = (uint8_t)0, STTS751_SET = !STTS751_RESET} STTS751_BitStatus_et;
#define IS_STTS751_BitStatus(MODE) ((MODE == STTS751_RESET) || (MODE == STTS751_SET))

/**
* @brief  Conversion rate configuration.
*/
typedef enum {
  
  STTS751_CONV_0HZ0625  = (uint8_t)0x00,  //!< 0.0625 conversions per second
  STTS751_CONV_0HZ125   = (uint8_t)0x01,  //!< 0.125 conversions per second
  STTS751_CONV_0HZ25    = (uint8_t)0x02,  //!< 0.25 conversions per second
  STTS751_CONV_0HZ5     = (uint8_t)0x03,  //!< 0.5 conversions per second
  STTS751_CONV_1HZ      = (uint8_t)0x04,  //!< 1 conversions per second
  STTS751_CONV_2HZ      = (uint8_t)0x05,  //!< 2 conversions per second
  STTS751_CONV_4HZ      = (uint8_t)0x06,  //!< 4 conversions per second
  STTS751_CONV_8HZ      = (uint8_t)0x07,  //!< 8 conversions per second
  STTS751_CONV_16HZ     = (uint8_t)0x08,  //!< 16 conversions per second
  STTS751_CONV_32HZ     = (uint8_t)0x09   //!< 32 conversions per second
} STTS751_Odr_et;
#define IS_STTS751_ODR(CONV) ( (CONV == STTS751_CONV_0HZ0625) || (CONV == STTS751_CONV_0HZ125) || \
                                  (CONV == STTS751_CONV_0HZ25) || (CONV == STTS751_CONV_0HZ5) || \
                                    (CONV == STTS751_CONV_1HZ) || (CONV == STTS751_CONV_2HZ) || \
                                      (CONV == STTS751_CONV_4HZ) || (CONV == STTS751_CONV_8HZ) || \
                                        (CONV == STTS751_CONV_16HZ) || (CONV == STTS751_CONV_32HZ) )

/**
  * @brief  Resolution selection.
  */
typedef enum
{
  STTS751_RES_10b       = (uint8_t)0x00,  //!< 10 bits (default)
  STTS751_RES_11b       = (uint8_t)0x01,  //!< 11 bits
  STTS751_RES_12b       = (uint8_t)0x03,  //!< 12 bits
  STTS751_RES_9b        = (uint8_t)0x04   //!< 9 bits
} STTS751_Res_et;

#define IS_STTS751_RES(RES) ((RES == STTS751_RES_10b) || (RES == STTS751_RES_11b) || \
                          (RES == STTS751_RES_12b) || (RES == STTS751_RES_9b))

/**
* @brief  Driver Version Info structure definition.
*/
typedef struct
{
  uint8_t   Major;
  uint8_t   Minor;
  uint8_t   Point;
} STTS751_DriverVersion_st;

/**
* @brief  STTS751 Device ID structure definition.
*/
typedef struct
{
  uint8_t Product;
  uint8_t Manufacturer;
  uint8_t Revision;
} STTS751_DeviceId_st;

/**
* @}
*/

/* Exported Constants ---------------------------------------------------------*/
/** @defgroup STTS751_Exported_Constants
* @{
*/

/**
* @brief  Bitfield positioning.
*/
#define STTS751_BIT(x) ((uint8_t)x)

/**
* @brief  I2C address.
*/
#define STTS751_I2C_ADDRESS  (uint8_t)0x90

/**
* @brief  Driver version.
*/
#define STTS751_DRIVER_VERSION_MAJOR (uint8_t)0
#define STTS751_DRIVER_VERSION_MINOR (uint8_t)0
#define STTS751_DRIVER_VERSION_POINT (uint8_t)1

/**
* @addtogroup STTS751_Registers
* @{
*/

/**
  * @brief STTS751 Temperature value high byte register
  */
#define STTS751_TEMPERATURE_HB          (uint8_t)0x00

/**
  * @brief STTS751 Status register
  */
#define STTS751_STATUS_REG              (uint8_t)0x01

#define STTS751_BUSY_BIT                STTS751_BIT(7)
#define STTS751_THIGH_BIT               STTS751_BIT(6)
#define STTS751_TLOW_BIT                STTS751_BIT(5)
#define STTS751_THRM_BIT                STTS751_BIT(0)

#define STTS751_BUSY_MASK               (uint8_t)0x80
#define STTS751_THIGH_MASK              (uint8_t)0x40
#define STTS751_TLOW_MASK               (uint8_t)0x20
#define STTS751_THRM_MASK               (uint8_t)0x01

/**
  * @brief STTS751 Temperature value low byte register
  */
#define STTS751_TEMPERATURE_LB          (uint8_t)0x02

/**
  * @brief STTS751 Configuration register
  */
#define STTS751_CONFIGURATION_REG       (uint8_t)0x03

#define STTS751_MASK1_BIT               STTS751_BIT(7)
#define STTS751_nRUN_STOP_BIT           STTS751_BIT(6)
#define STTS751_TRES_BIT                STTS751_BIT(2)

#define STTS751_MASK1_MASK              (uint8_t)0x80
#define STTS751_RUN_STOP_MASK           (uint8_t)0x40
#define STTS751_TRES_MASK               (uint8_t)0x0C

/**
  * @brief STTS751 Conversion rate register
  */
#define STTS751_CONVERSION_RATE_REG     (uint8_t)0x04

#define STTS751_CONV_BIT                STTS751_BIT(0)

#define STTS751_CONV_MASK               (uint8_t)0x0F

/**
  * @brief STTS751 Temperature high limit high byte register
  */
#define STTS751_TEMPERATURE_HL_HB       (uint8_t)0x05

/**
  * @brief STTS751 Temperature high limit low byte register
  */
#define STTS751_TEMPERATURE_HL_LB       (uint8_t)0x06

/**
  * @brief STTS751 Temperature low limit high byte register
  */
#define STTS751_TEMPERATURE_LL_HB       (uint8_t)0x07

/**
  * @brief STTS751 Temperature low limit low byte register
  */
#define STTS751_TEMPERATURE_LL_LB       (uint8_t)0x08

/**
  * @brief STTS751 One-shot register
  */
#define STTS751_ONE_SHOT_REG            (uint8_t)0x0F

/**
  * @brief STTS751 Therm limit register
  */
#define STTS751_THERM_LIMIT_REG         (uint8_t)0x20

#define STTS751_TL_SIGN_BIT             STTS751_BIT(7)
#define STTS751_TL_64C_BIT              STTS751_BIT(6)
#define STTS751_TL_32C_BIT              STTS751_BIT(5)
#define STTS751_TL_16C_BIT              STTS751_BIT(4)
#define STTS751_TL_8C_BIT               STTS751_BIT(3)
#define STTS751_TL_4C_BIT               STTS751_BIT(2)
#define STTS751_TL_2C_BIT               STTS751_BIT(1)
#define STTS751_TL_1C_BIT               STTS751_BIT(0)

/**
  * @brief STTS751 Therm hysteresis register
  */
#define STTS751_THERM_HYSTERESIS_REG    (uint8_t)0x21

#define STTS751_TH_SIGN_BIT             STTS751_BIT(7)
#define STTS751_TH_64C_BIT              STTS751_BIT(6)
#define STTS751_TH_32C_BIT              STTS751_BIT(5)
#define STTS751_TH_16C_BIT              STTS751_BIT(4)
#define STTS751_TH_8C_BIT               STTS751_BIT(3)
#define STTS751_TH_4C_BIT               STTS751_BIT(2)
#define STTS751_TH_2C_BIT               STTS751_BIT(1)
#define STTS751_TH_1C_BIT               STTS751_BIT(0)

/**
  * @brief STTS751 SMBus timeout register
  */
#define STTS751_SMBUS_TIMEOUT_REG       (uint8_t)0x22

#define STTS751_SMBUS_TIMEOUT_BIT       STTS751_BIT(7)

#define STTS751_SMBUS_TIMEOUT_MASK      (uint8_t)0x80

/**
  * @brief STTS751 product ID register
  */
#define STTS751_PRODUCT_ID_REG          (uint8_t)0xFD
#define STTS751_0_PRODUCT_ID_VALUE      (uint8_t)0x00
#define STTS751_1_PRODUCT_ID_VALUE      (uint8_t)0x01

/**
  * @brief STTS751 manufacturer’s ID register
  */
#define STTS751_MANUFACTURER_ID_REG     (uint8_t)0xFE
#define STTS751_MANUFACTURER_ID_VALUE   (uint8_t)0x53

/**
  * @brief STTS751 revision ID register
  */
#define STTS751_REVISION_ID_REG         (uint8_t)0xFF

/**
* @}
*/

/**
* @}
*/

/* Exported Functions -------------------------------------------------------------*/
/** @defgroup STTS751_Exported_Functions
* @{
*/

STTS751_Error_et STTS751_ReadReg( void *handle, uint8_t RegAddr, uint16_t NumByteToRead, uint8_t *Data );
STTS751_Error_et STTS751_WriteReg( void *handle, uint8_t RegAddr, uint16_t NumByteToWrite, uint8_t *Data );

STTS751_Error_et STTS751_Get_DriverVersion(STTS751_DriverVersion_st* version);
STTS751_Error_et STTS751_Get_DeviceID(void *handle, STTS751_DeviceId_st* DeviceId);

STTS751_Error_et STTS751_IsMeasurementCompleted(void *handle, STTS751_BitStatus_et* Is_Measurement_Completed);
//
//STTS751_Error_et STTS751_Get_Measurement(void *handle, uint16_t* humidity, int16_t* temperature);
//STTS751_Error_et STTS751_Get_RawMeasurement(void *handle, int16_t* humidity, int16_t* temperature);
//STTS751_Error_et STTS751_Get_TemperatureRaw(void *handle, int16_t* value);
STTS751_Error_et STTS751_Get_Temperature(void *handle, float* value);
STTS751_Error_et STTS751_Get_BusyStatus(void *handle, STTS751_BitStatus_et* busy);
STTS751_Error_et STTS751_Activate(void *handle);
STTS751_Error_et STTS751_DeActivate(void *handle);
//
STTS751_Error_et STTS751_Set_PowerDownMode(void *handle, STTS751_BitStatus_et status);
STTS751_Error_et STTS751_Get_PowerDownMode(void *handle, STTS751_BitStatus_et* status);
STTS751_Error_et STTS751_Set_Odr(void *handle, STTS751_Odr_et odr);
STTS751_Error_et STTS751_Get_Odr(void *handle, STTS751_Odr_et* odr);
STTS751_Error_et STTS751_Set_Res(void *handle, STTS751_Res_et res);
STTS751_Error_et STTS751_Get_Res(void *handle, STTS751_Res_et* res);
STTS751_Error_et STTS751_StartOneShotMeasurement(void *handle);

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

#endif /* __STTS751_DRIVER__H */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
