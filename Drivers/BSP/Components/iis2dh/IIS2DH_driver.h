/**
  ******************************************************************************
  * @file    IIS2DH_driver.h
  * @author  
  * @version V0.0.1
  * @date    12-April-2016
  * @brief   This file contains definitions for the IIS2DH_driver.c firmware driver
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2017 STMicroelectronics International N.V. 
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __IIS2DH_DRIVER__H
#define __IIS2DH_DRIVER__H

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>

/* Uncomment the line below to expanse the "assert_param" macro in the  drivers code */
//#define USE_FULL_ASSERT_IIS2DH

/* Exported macro ------------------------------------------------------------*/
#ifdef  USE_FULL_ASSERT_IIS2DH

/**
  * @brief  The assert_param macro is used for function's parameters check.
  * @param  expr: If expr is false, it calls assert_failed function which reports
  *         the name of the source file and the source line number of the call
  *         that failed. If expr is true, it returns no value.
  * @retval None
  */
#define IIS2DH_assert_param(expr) ((expr) ? (void)0 : IIS2DH_assert_failed((uint8_t *)__FILE__, __LINE__))

/* Exported functions ------------------------------------------------------- */
void IIS2DH_assert_failed(uint8_t* file, uint32_t line);
#else
#define IIS2DH_assert_param(expr) ((void)0)
#endif /* USE_FULL_ASSERT_IIS2DH */


#ifdef __cplusplus
extern "C" {
#endif

/** @addtogroup DRIVERS
  * @{
  */
  
/** @addtogroup BSP
  * @{
  */

/** @addtogroup MOTION_SENSOR MOTION SENSOR
  * @{
  */

/** @addtogroup IIS2DH_DRIVER
  * @{
  */

/* Exported Types -------------------------------------------------------------*/

/** @defgroup IIS2DH_Exported_Types
  * @{
  */

/**
  * @brief  Error type.
  */
typedef enum {IIS2DH_OK = (uint8_t)0, IIS2DH_ERROR = !IIS2DH_OK} IIS2DH_Error_et;

/**
  * @brief  Enable/Disable type.
  */
typedef enum {IIS2DH_DISABLE = (uint8_t)0, IIS2DH_ENABLE = !IIS2DH_DISABLE} IIS2DH_State_et;
#define IS_IIS2DH_State(MODE) ((MODE == IIS2DH_ENABLE) || (MODE == IIS2DH_DISABLE) )

/**
  * @brief  Bit status type.
  */
typedef enum {IIS2DH_RESET = (uint8_t)0, IIS2DH_SET = !IIS2DH_RESET} IIS2DH_BitStatus_et;
#define IS_IIS2DH_BitStatus(MODE) ((MODE == IIS2DH_RESET) || (MODE == IIS2DH_SET))

/**
  * @brief  Output data rate configuration.
  */
typedef enum
{
  IIS2DH_ODR_POWER_DOWN = (uint8_t)0x00,    //!< Power-down mode
  IIS2DH_ODR_1HZ        = (uint8_t)0x10,    //!< HR / Normal / Low-power mode (1 Hz)
  IIS2DH_ODR_10HZ       = (uint8_t)0x20,    //!< HR / Normal / Low-power mode (10 Hz)
  IIS2DH_ODR_25HZ       = (uint8_t)0x30,    //!< HR / Normal / Low-power mode (25 Hz)
  IIS2DH_ODR_50HZ       = (uint8_t)0x40,    //!< HR / Normal / Low-power mode (50 Hz)
  IIS2DH_ODR_100HZ      = (uint8_t)0x50,    //!< HR / Normal / Low-power mode (100 Hz)
  IIS2DH_ODR_200HZ      = (uint8_t)0x60,    //!< HR / Normal / Low-power mode (200 Hz)
  IIS2DH_ODR_400HZ      = (uint8_t)0x70,    //!< HR / Normal / Low-power mode (400 Hz)
  IIS2DH_ODR_1620HZ     = (uint8_t)0x80,    //!< Low-power mode (1.620 kHz)
  IIS2DH_ODR_1344HZ     = (uint8_t)0x90,    //!< HR / Normal (1.344 kHz)
  IIS2DH_ODR_5376HZ     = (uint8_t)0x90,    //!< Low-power mode (5.376 kHz)
} IIS2DH_Odr_et;

#define IS_IIS2DH_ODR(ODR) ((ODR == IIS2DH_ODR_POWER_DOWN) || (ODR == IIS2DH_ODR_1HZ) || \
                            (ODR == IIS2DH_ODR_10HZ) || (ODR == IIS2DH_ODR_25HZ) || \
                            (ODR == IIS2DH_ODR_50HZ) || (ODR == IIS2DH_ODR_100HZ) || \
                            (ODR == IIS2DH_ODR_200HZ) || (ODR == IIS2DH_ODR_400HZ) || \
                            (ODR == IIS2DH_ODR_1620HZ) || (ODR == IIS2DH_ODR_1344HZ) || \
                            (ODR == IIS2DH_ODR_5376HZ))

/**
  * @brief  High-pass filter mode selection
  */
typedef enum
{

  IIS2DH_HPF_NORM_MODE_DEF  = (uint8_t)0x00,    //!< Normal mode (reset by reading REFERENCE/DATACAPTURE (26h) register)
  IIS2DH_HPF_REF_SIGN       = (uint8_t)0x40,    //!< Reference signal for filtering
  IIS2DH_HPF_NORM_MODE      = (uint8_t)0x80,    //!< Normal mode
  IIS2DH_HPF_AUTO_RES       = (uint8_t)0xC0,    //!< Autoreset on interrupt event
} IIS2DH_Hpf_et;

#define IS_IIS2DH_HPF(MODE) ((MODE == IIS2DH_HPF_NORM_MODE_DEF) || (MODE == IIS2DH_HPF_REF_SIGN) || \
                             (MODE == IIS2DH_HPF_NORM_MODE) || (MODE == IIS2DH_HPF_AUTO_RES))

/**
  * @brief  High-pass filter cutoff frequency selection
  */
typedef enum {
  IIS2DH_HPFCF_0            = (uint8_t)0x00,    //!< ft = ODR/50  [Hz] 
  IIS2DH_HPFCF_1            = (uint8_t)0x10,    //!< ft = ODR/100 [Hz] 
  IIS2DH_HPFCF_2            = (uint8_t)0x20,    //!< ft = ODR/200 [Hz] 
  IIS2DH_HPFCF_3            = (uint8_t)0x30     //!< ft = ODR/400 [Hz] 
} IIS2DH_HPFCutOffFreq_et;

/**
  * @brief  Filtered data selection
  */
typedef enum
{
  IIS2DH_FDS_BYPASSED       = (uint8_t)0x00,
  IIS2DH_FDS_ENABLED        = (uint8_t)0x08
} IIS2DH_Fds_et;

/**
  * @brief  Block data update.
  */
typedef enum
{
  IIS2DH_BDU_CONTINUOUS_UPDATE  =  (uint8_t)0x00,  //!< Data updated continuously
  IIS2DH_BDU_NO_UPDATE          =  (uint8_t)0x80   //!< Data updated after a read operation
} IIS2DH_Bdu_et;

#define IS_IIS2DH_BDUMode(MODE) ((MODE == IIS2DH_BDU_CONTINUOUS_UPDATE) || (MODE == IIS2DH_BDU_NO_UPDATE))

/**
  * @brief  Big/Little Endian data selection.
  */
typedef enum
{
  IIS2DH_BLE_LE     =  (uint8_t)0x00,  //!< data LSb at lower address
  IIS2DH_BLE_BE     =  (uint8_t)0x40   //!< data MSb at lower address
} IIS2DH_Ble_et;

#define IS_IIS2DH_BLE(BLE) ((BLE == IIS2DH_BLE_LE) || (BLE == IIS2DH_BLE_BE))

/**
  * @brief  Full-scale selection.
  */
typedef enum
{
  IIS2DH_FS_2G     =  (uint8_t)0x00,  //!< 2g as Full-scale
  IIS2DH_FS_4G     =  (uint8_t)0x10,  //!< 4g as Full-scale
  IIS2DH_FS_8G     =  (uint8_t)0x20,  //!< 8g as Full-scale
  IIS2DH_FS_16G    =  (uint8_t)0x30   //!< 16g as Full-scale
} IIS2DH_Fs_et;

#define IS_IIS2DH_FS(FS) ((FS == IIS2DH_FS_2G) || (FS == IIS2DH_FS_4G) || \
                          (FS == IIS2DH_FS_8G) || (FS == IIS2DH_FS_16G))

/**
  * @brief  Operating mode selection.
  */
typedef enum
{
  IIS2DH_OM_LPM = 0,      //!< Low-power mode (8-bit data output)
  IIS2DH_OM_NM,           //!< Normal mode (10-bit data output)
  IIS2DH_OM_HRM,          //!< High-resolution mode (12-bit data output)
  IIS2DH_OM_NOT_ALLOWED   //!< Not allowed
} IIS2DH_Om_et;

#define IS_IIS2DH_OM(MODE) ((MODE == IIS2DH_OM_NM) || (MODE == IIS2DH_OM_LPM) || \
                            (MODE == IIS2DH_OM_HRM) || (MODE == IIS2DH_OM_NOT_ALLOWED))

/**
  * @brief  IIS2DH Spi Mode configuration.
  */
typedef enum
{
  IIS2DH_SPI_4_WIRE   =  (uint8_t)0x00, //!< 4-wire interface
  IIS2DH_SPI_3_WIRE   =  (uint8_t)0x01  //!< 3-wire interface
} IIS2DH_SPIMode_et;

#define IS_IIS2DH_SPIMode(MODE) ((MODE == IIS2DH_SPI_4_WIRE) || (MODE == IIS2DH_SPI_3_WIRE))

/**
  * @brief  IIS2DH Interrupt mode definition.
  */
typedef enum
{
  IIS2DH_OR     = (uint8_t)0x00,  //!< OR combination of interrupt events
  IIS2DH_6D_MOV = (uint8_t)0x01,  //!< 6-direction movement recognition
  IIS2DH_AND    = (uint8_t)0x02,  //!< AND combination of interrupt events
  IIS2DH_6D_POS = (uint8_t)0x03,  //!< 6-direction position recognition
} IIS2DH_InterruptMode_et;

/**
  * @brief  IIS2DH Measure Type definition.
  */
typedef struct
{
  int16_t Xout;
  int16_t Yout;
  int16_t Zout;
  int16_t Tout;
} IIS2DH_MeasureTypeDef_st;

/**
  * @brief  IIS2DH Interrupt structure definition.
  */
typedef struct
{
  // CTRL_REG3 (22h)
  IIS2DH_State_et I1_CLICK;     //!< CLICK interrupt on INT1 pin
  IIS2DH_State_et I1_AOI1;      //!< AOI1 interrupt on INT1 pin
  IIS2DH_State_et I1_AOI2;      //!< AOI2 interrupt on INT1 pin
  IIS2DH_State_et I1_DRDY1;     //!< DRDY1 interrupt on INT1 pin
  IIS2DH_State_et I1_DRDY2;     //!< DRDY2 interrupt on INT1 pin
  IIS2DH_State_et I1_WTM;       //!< FIFO watermark interrupt on INT1 pin
  IIS2DH_State_et I1_OVERRUN;   //!< FIFO overrun interrupt on INT1 pin
  
  // CTRL_REG5 (24h)
  IIS2DH_State_et LIR_INT1;     //!< Latch interrupt request on INT1 (0: interrupt request not latched; 1: interrupt request latched)
  IIS2DH_State_et D4D_INT1;     //!< 4D detection on INT1
  IIS2DH_State_et LIR_INT2;     //!< Latch interrupt request on INT2 (0: interrupt request not latched; 1: interrupt request latched)
  IIS2DH_State_et D4D_INT2;     //!< 4D detection on INT2
  
  // CTRL_REG6 (25h)
  IIS2DH_State_et I2_CLICKen;   //!< Click interrupt on INT2 pin
  IIS2DH_State_et I2_INT1;      //!< Interrupt 1 function enable on INT2 pin
  IIS2DH_State_et I2_INT2;      //!< Interrupt 2 function enable on INT2 pin
  IIS2DH_State_et BOOT_I2;      //!< Boot on INT2 pin enable
  IIS2DH_State_et P2_ACT;       //!< Activity interrupt enable on INT2 pin
  uint8_t         H_LACTIVE;    //!< Interrupt active level (0: interrupt active-high; 1: interrupt active-low)
  
  // INT1_CFG (30h)
  IIS2DH_InterruptMode_et AOI_6D_INT1;  //!< INT1 And/Or combination plus 6-direction detection
  IIS2DH_State_et ZHIE_ZUPE_INT1;       //!< INT1 Enable interrupt generation on Z high event or on direction recognition
  IIS2DH_State_et ZLIE_ZDOWNE_INT1;     //!< INT1 Enable interrupt generation on Z low event or on direction recognition
  IIS2DH_State_et YHIE_YUPE_INT1;       //!< INT1 Enable interrupt generation on Y high event or on direction recognition
  IIS2DH_State_et YLIE_YDOWNE_INT1;     //!< INT1 Enable interrupt generation on Y low event or on direction recognition
  IIS2DH_State_et XHIE_XUPE_INT1;       //!< INT1 Enable interrupt generation on X high event or on direction recognition
  IIS2DH_State_et XLIE_XDOWNE_INT1;     //!< INT1 Enable interrupt generation on X low event or on direction recognition
  
  // INT1_THS (32h)
  uint8_t         INT1_THS;             //!< INT1 threshold
  
  // INT1_DURATION (33h)
  uint8_t         INT1_DURATION;        //!< Minimum duration of the INT1 event to be recognized
  
  // INT2_CFG (34h)
  IIS2DH_InterruptMode_et AOI_6D_INT2;  //!< INT2 And/Or combination plus 6-direction detection
  IIS2DH_State_et ZHIE_INT2;            //!< INT2 Enable interrupt generation on Z high event
  IIS2DH_State_et ZLIE_INT2;            //!< INT2 Enable interrupt generation on Z low event
  IIS2DH_State_et YHIE_INT2;            //!< INT2 Enable interrupt generation on Y high event
  IIS2DH_State_et YLIE_INT2;            //!< INT2 Enable interrupt generation on Y low event
  IIS2DH_State_et XHIE_INT2;            //!< INT2 Enable interrupt generation on X high event
  IIS2DH_State_et XLIE_INT2;            //!< INT2 Enable interrupt generation on X low event
  
  // INT2_THS (36h)
  uint8_t         INT2_THS;             //!< INT2 threshold
  
  // INT2_DURATION (37h)
  uint8_t         INT2_DURATION;        //!< Minimum duration of the INT2 event to be recognized
  
  // CLICK_CFG (38h)
  IIS2DH_State_et Click_ZD;             //!< Enable interrupt double-click on Z-axis
  IIS2DH_State_et Click_ZS;             //!< Enable interrupt single-click on Z-axis
  IIS2DH_State_et Click_YD;             //!< Enable interrupt double-click on Y-axis
  IIS2DH_State_et Click_YS;             //!< Enable interrupt single-click on Y-axis
  IIS2DH_State_et Click_XD;             //!< Enable interrupt double-click on X-axis
  IIS2DH_State_et Click_XS;             //!< Enable interrupt single-click on X-axis
  
} IIS2DH_InterruptTypeDef_st;

/**
  * @brief  IIS2DH Driver Version Info structure definition.
  */
typedef struct
{
  uint8_t   Major;
  uint8_t   Minor;
  uint8_t Point;
} IIS2DH_DriverVersion_st;

/**
  * @}
  */

/**
  * @brief  Bitfield positioning.
  */
#define IIS2DH_BIT(x) ((uint8_t)x)

/**
  * @brief  Set the IIS2DH driver version.
  */
#define IIS2DH_DriverVersion_Major (uint8_t)1
#define IIS2DH_DriverVersion_Minor (uint8_t)2
#define IIS2DH_DriverVersion_Point (uint8_t)5

/* Exported constants --------------------------------------------------------*/

/** @defgroup IIS2DH_Exported_Constants
  * @{
  */

/**
  * @addtogroup IIS2DH_I2C_Address
  * @{
  */

#define IIS2DH_ADDRESS          (uint8_t)0x32

/**
  * @}
  */

/**
  * @brief Device Identification value.
  */
#define IIS2DH_WHO_AM_I         (uint8_t)0x33   //!< Device Identification register

/**
  * @addtogroup IIS2DH_Register
  * @{
  */
#define IIS2DH_STATUS_REG_AUX               (uint8_t)0x07

#define IIS2DH_TOR_BIT                      IIS2DH_BIT(6)
#define IIS2DH_TDA_BIT                      IIS2DH_BIT(2)

#define IIS2DH_TOR_MASK                     (uint8_t)0x40
#define IIS2DH_TDA_MASK                     (uint8_t)0x04

#define IIS2DH_OUT_TEMP_L                   (uint8_t)0x0C
#define IIS2DH_OUT_TEMP_H                   (uint8_t)0x0D
#define IIS2DH_INT_COUNTER_REG              (uint8_t)0x0E

/**
  * @brief Device Identification register.
  */
#define IIS2DH_WHO_AM_I_REG                 (uint8_t)0x0F

#define IIS2DH_TEMP_CFG_REG                 (uint8_t)0x1F
#define IIS2DH_TEMP_ENABLED                 (uint8_t)0xC0
#define IIS2DH_TEMP_DISABLED                (uint8_t)0x00

/**
  * @brief Control Register 1
  */
#define IIS2DH_CTRL_REG1                    (uint8_t)0x20

#define IIS2DH_ODR_BIT                      IIS2DH_BIT(4)
#define IIS2DH_LPEN_BIT                     IIS2DH_BIT(3)
#define IIS2DH_ZEN_BIT                      IIS2DH_BIT(2)
#define IIS2DH_YEN_BIT                      IIS2DH_BIT(1)
#define IIS2DH_XEN_BIT                      IIS2DH_BIT(0)

#define IIS2DH_ODR_MASK                     (uint8_t)0xF0
#define IIS2DH_LPEN_MASK                    (uint8_t)0x08
#define IIS2DH_ZEN_MASK                     (uint8_t)0x04
#define IIS2DH_YEN_MASK                     (uint8_t)0x02
#define IIS2DH_XEN_MASK                     (uint8_t)0x01
#define IIS2DH_XYZEN_MASK                   (IIS2DH_XEN_MASK | IIS2DH_YEN_MASK | IIS2DH_ZEN_MASK)

/**
  * @brief Control Register 2
  */
#define IIS2DH_CTRL_REG2                    (uint8_t)0x21

/**
  * @brief Control Register 3
  */
#define IIS2DH_CTRL_REG3                    (uint8_t)0x22

#define IIS2DH_I1_CLICK_BIT                 IIS2DH_BIT(7)
#define IIS2DH_I1_AOI1_BIT                  IIS2DH_BIT(6)
#define IIS2DH_I1_AOI2_BIT                  IIS2DH_BIT(5)
#define IIS2DH_I1_DRDY1_BIT                 IIS2DH_BIT(4)
#define IIS2DH_I1_DRDY2_BIT                 IIS2DH_BIT(3)
#define IIS2DH_I1_WTM_BIT                   IIS2DH_BIT(2)
#define IIS2DH_I1_OVERRUN_BIT               IIS2DH_BIT(1)

#define IIS2DH_I1_CLICK_MASK                (uint8_t)0x80
#define IIS2DH_I1_AOI1_MASK                 (uint8_t)0x40
#define IIS2DH_I1_AOI2_MASK                 (uint8_t)0x20
#define IIS2DH_I1_DRDY1_MASK                (uint8_t)0x10
#define IIS2DH_I1_DRDY2_MASK                (uint8_t)0x08
#define IIS2DH_I1_WTM_MASK                  (uint8_t)0x04
#define IIS2DH_I1_OVERRUN_MASK              (uint8_t)0x02

/**
  * @brief Control Register 4
  */
#define IIS2DH_CTRL_REG4                    (uint8_t)0x23

#define IIS2DH_BDU_BIT                      IIS2DH_BIT(7)
#define IIS2DH_BLE_BIT                      IIS2DH_BIT(6)
#define IIS2DH_FS_BIT                       IIS2DH_BIT(4)
#define IIS2DH_HR_BIT                       IIS2DH_BIT(3)
#define IIS2DH_ST_BIT                       IIS2DH_BIT(1)
#define IIS2DH_SIM_BIT                      IIS2DH_BIT(0)

#define IIS2DH_BDU_MASK                     (uint8_t)0x80
#define IIS2DH_BLE_MASK                     (uint8_t)0x40
#define IIS2DH_FS_MASK                      (uint8_t)0x30
#define IIS2DH_HR_MASK                      (uint8_t)0x08
#define IIS2DH_ST_MASK                      (uint8_t)0x06
#define IIS2DH_SIM_MASK                     (uint8_t)0x01

/**
  * @brief Control Register 5
  */
#define IIS2DH_CTRL_REG5                    (uint8_t)0x24

#define IIS2DH_BOOT_BIT                     IIS2DH_BIT(7)
#define IIS2DH_FIFO_EN_BIT                  IIS2DH_BIT(6)
#define IIS2DH_LIR_INT1_BIT                 IIS2DH_BIT(3)
#define IIS2DH_D4D_INT1_BIT                 IIS2DH_BIT(2)
#define IIS2DH_LIR_INT2_BIT                 IIS2DH_BIT(1)
#define IIS2DH_D4D_INT2_BIT                 IIS2DH_BIT(0)

#define IIS2DH_BOOT_MASK                    (uint8_t)0x80
#define IIS2DH_FIFO_EN_MASK                 (uint8_t)0x40
#define IIS2DH_LIR_INT1_MASK                (uint8_t)0x08
#define IIS2DH_D4D_INT1_MASK                (uint8_t)0x04
#define IIS2DH_LIR_INT2_MASK                (uint8_t)0x02
#define IIS2DH_D4D_INT2_MASK                (uint8_t)0x01

/**
  * @brief Control Register 6
  */
#define IIS2DH_CTRL_REG6                    (uint8_t)0x25

#define IIS2DH_I2_CLICKen_BIT               IIS2DH_BIT(7)
#define IIS2DH_I2_INT1_BIT                  IIS2DH_BIT(6)
#define IIS2DH_I2_INT2_BIT                  IIS2DH_BIT(5)
#define IIS2DH_BOOT_I2_BIT                  IIS2DH_BIT(4)
#define IIS2DH_P2_ACT_BIT                   IIS2DH_BIT(3)
#define IIS2DH_H_LACTIVE_BIT                IIS2DH_BIT(1)

#define IIS2DH_I2_CLICKen_MASK              (uint8_t)0x80
#define IIS2DH_I2_INT1_MASK                 (uint8_t)0x40
#define IIS2DH_I2_INT2_MASK                 (uint8_t)0x20
#define IIS2DH_BOOT_I2_MASK                 (uint8_t)0x10
#define IIS2DH_P2_ACT_MASK                  (uint8_t)0x08
#define IIS2DH_H_LACTIVE_MASK               (uint8_t)0x02

#define IIS2DH_REFERENCE_DATACAPTURE        (uint8_t)0x26

#define IIS2DH_STATUS_REG                   (uint8_t)0x27

#define IIS2DH_ZYXOR_BIT                    IIS2DH_BIT(7)
#define IIS2DH_ZOR_BIT                      IIS2DH_BIT(6)
#define IIS2DH_YOR_BIT                      IIS2DH_BIT(5)
#define IIS2DH_XOR_BIT                      IIS2DH_BIT(4)
#define IIS2DH_ZYXDA_BIT                    IIS2DH_BIT(3)
#define IIS2DH_ZDA_BIT                      IIS2DH_BIT(2)
#define IIS2DH_YDA_BIT                      IIS2DH_BIT(1)
#define IIS2DH_XDA_BIT                      IIS2DH_BIT(0)

#define IIS2DH_ZYXOR_MASK                   (uint8_t)0x80
#define IIS2DH_ZOR_MASK                     (uint8_t)0x40
#define IIS2DH_YOR_MASK                     (uint8_t)0x20
#define IIS2DH_XOR_MASK                     (uint8_t)0x10
#define IIS2DH_ZYXDA_MASK                   (uint8_t)0x08
#define IIS2DH_ZDA_MASK                     (uint8_t)0x04
#define IIS2DH_YDA_MASK                     (uint8_t)0x02
#define IIS2DH_XDA_MASK                     (uint8_t)0x01

#define IIS2DH_OUT_X_L                      (uint8_t)0x28

#define IIS2DH_OUT_X_H                      (uint8_t)0x29

#define IIS2DH_OUT_Y_L                      (uint8_t)0x2A

#define IIS2DH_OUT_Y_H                      (uint8_t)0x2B

#define IIS2DH_OUT_Z_L                      (uint8_t)0x2C

#define IIS2DH_OUT_Z_H                      (uint8_t)0x2D

#define IIS2DH_FIFO_CTRL_REG                (uint8_t)0x2E

#define IIS2DH_FIFO_SRC_REG                 (uint8_t)0x2F

#define IIS2DH_INT1_CFG                     (uint8_t)0x30

#define IIS2DH_AOI_6D_BIT                   IIS2DH_BIT(6)
#define IIS2DH_ZHIE_ZUPE_BIT                IIS2DH_BIT(5)
#define IIS2DH_ZLIE_ZDOWNE_BIT              IIS2DH_BIT(4)
#define IIS2DH_YHIE_YUPE_BIT                IIS2DH_BIT(3)
#define IIS2DH_YLIE_YDOWNE_BIT              IIS2DH_BIT(2)
#define IIS2DH_XHIE_XUPE_BIT                IIS2DH_BIT(1)
#define IIS2DH_XLIE_XDOWNE_BIT              IIS2DH_BIT(0)

#define IIS2DH_AOI_6D_MASK                  (uint8_t)0xC0
#define IIS2DH_ZHIE_ZUPE_MASK               (uint8_t)0x20
#define IIS2DH_ZLIE_ZDOWNE_MASK             (uint8_t)0x10
#define IIS2DH_YHIE_YUPE_MASK               (uint8_t)0x08
#define IIS2DH_YLIE_YDOWNE_MASK             (uint8_t)0x04
#define IIS2DH_XHIE_XUPE_MASK               (uint8_t)0x02
#define IIS2DH_XLIE_XDOWNE_MASK             (uint8_t)0x01

#define IIS2DH_INT1_SRC                     (uint8_t)0x31

#define IIS2DH_IA_BIT                       IIS2DH_BIT(6)
#define IIS2DH_ZH_BIT                       IIS2DH_BIT(5)
#define IIS2DH_ZL_BIT                       IIS2DH_BIT(4)
#define IIS2DH_YH_BIT                       IIS2DH_BIT(3)
#define IIS2DH_YL_BIT                       IIS2DH_BIT(2)
#define IIS2DH_XH_BIT                       IIS2DH_BIT(1)
#define IIS2DH_XL_BIT                       IIS2DH_BIT(0)

#define IIS2DH_IA_MASK                      (uint8_t)0x40
#define IIS2DH_ZH_MASK                      (uint8_t)0x20
#define IIS2DH_ZL_MASK                      (uint8_t)0x10
#define IIS2DH_YH_MASK                      (uint8_t)0x08
#define IIS2DH_YL_MASK                      (uint8_t)0x04
#define IIS2DH_XH_MASK                      (uint8_t)0x02
#define IIS2DH_XL_MASK                      (uint8_t)0x01

#define IIS2DH_INT1_THS                     (uint8_t)0x32

#define IIS2DH_INT1_DURATION                (uint8_t)0x33

#define IIS2DH_INT2_CFG                     (uint8_t)0x34

#define IIS2DH_AOI_6D_BIT                   IIS2DH_BIT(6)
#define IIS2DH_ZHIE_BIT                     IIS2DH_BIT(5)
#define IIS2DH_ZLIE_BIT                     IIS2DH_BIT(4)
#define IIS2DH_YHIE_BIT                     IIS2DH_BIT(3)
#define IIS2DH_YLIE_BIT                     IIS2DH_BIT(2)
#define IIS2DH_XHIE_BIT                     IIS2DH_BIT(1)
#define IIS2DH_XLIE_BIT                     IIS2DH_BIT(0)

#define IIS2DH_AOI_6D_MASK                  (uint8_t)0xC0
#define IIS2DH_ZHIE_MASK                    (uint8_t)0x20
#define IIS2DH_ZLIE_MASK                    (uint8_t)0x10
#define IIS2DH_YHIE_MASK                    (uint8_t)0x08
#define IIS2DH_YLIE_MASK                    (uint8_t)0x04
#define IIS2DH_XHIE_MASK                    (uint8_t)0x02
#define IIS2DH_XLIE_MASK                    (uint8_t)0x01

#define IIS2DH_INT2_SRC                     (uint8_t)0x35

#define IIS2DH_IA_BIT                       IIS2DH_BIT(6)
#define IIS2DH_ZH_BIT                       IIS2DH_BIT(5)
#define IIS2DH_ZL_BIT                       IIS2DH_BIT(4)
#define IIS2DH_YH_BIT                       IIS2DH_BIT(3)
#define IIS2DH_YL_BIT                       IIS2DH_BIT(2)
#define IIS2DH_XH_BIT                       IIS2DH_BIT(1)
#define IIS2DH_XL_BIT                       IIS2DH_BIT(0)

#define IIS2DH_IA_MASK                      (uint8_t)0x40
#define IIS2DH_ZH_MASK                      (uint8_t)0x20
#define IIS2DH_ZL_MASK                      (uint8_t)0x10
#define IIS2DH_YH_MASK                      (uint8_t)0x08
#define IIS2DH_YL_MASK                      (uint8_t)0x04
#define IIS2DH_XH_MASK                      (uint8_t)0x02
#define IIS2DH_XL_MASK                      (uint8_t)0x01

#define IIS2DH_INT2_THS                     (uint8_t)0x36

#define IIS2DH_INT2_DURATION                (uint8_t)0x37

#define IIS2DH_CLICK_CFG                    (uint8_t)0x38

#define IIS2DH_ZD_BIT                       IIS2DH_BIT(5)
#define IIS2DH_ZS_BIT                       IIS2DH_BIT(4)
#define IIS2DH_YD_BIT                       IIS2DH_BIT(3)
#define IIS2DH_YS_BIT                       IIS2DH_BIT(2)
#define IIS2DH_XD_BIT                       IIS2DH_BIT(1)
#define IIS2DH_XS_BIT                       IIS2DH_BIT(0)

#define IIS2DH_ZD_MASK                      (uint8_t)0x20
#define IIS2DH_ZS_MASK                      (uint8_t)0x10
#define IIS2DH_YD_MASK                      (uint8_t)0x08
#define IIS2DH_YS_MASK                      (uint8_t)0x04
#define IIS2DH_XD_MASK                      (uint8_t)0x02
#define IIS2DH_XS_MASK                      (uint8_t)0x01

#define IIS2DH_CLICK_SRC                    (uint8_t)0x39

#define IIS2DH_IA_BIT                       IIS2DH_BIT(6)
#define IIS2DH_DClick_BIT                   IIS2DH_BIT(5)
#define IIS2DH_SClick_BIT                   IIS2DH_BIT(4)
#define IIS2DH_Sign_BIT                     IIS2DH_BIT(3)
#define IIS2DH_Z_BIT                        IIS2DH_BIT(2)
#define IIS2DH_Y_BIT                        IIS2DH_BIT(1)
#define IIS2DH_X_BIT                        IIS2DH_BIT(0)

#define IIS2DH_IA_MASK                      (uint8_t)0x40
#define IIS2DH_DClick_MASK                  (uint8_t)0x20
#define IIS2DH_SClick_MASK                  (uint8_t)0x10
#define IIS2DH_Sign_MASK                    (uint8_t)0x08
#define IIS2DH_Z_MASK                       (uint8_t)0x04
#define IIS2DH_Y_MASK                       (uint8_t)0x02
#define IIS2DH_X_MASK                       (uint8_t)0x01

#define IIS2DH_CLICK_THS                    (uint8_t)0x3A

#define IIS2DH_TIME_LIMIT                   (uint8_t)0x3B

#define IIS2DH_TIME_LATENCY                 (uint8_t)0x3C

#define IIS2DH_TIME_WINDOW                  (uint8_t)0x3D

#define IIS2DH_ACT_THS                      (uint8_t)0x3E

#define IIS2DH_ACT_DUR                      (uint8_t)0x3F

/**
  * @}
  */

/**
  * @}
  */

/* Exported Functions -------------------------------------------------------------*/

/** @defgroup IIS2DH_Exported_Functions
  * @{
  */

IIS2DH_Error_et IIS2DH_ReadReg( void *handle, uint8_t RegAddr, uint16_t NumByteToRead, uint8_t *Data );
IIS2DH_Error_et IIS2DH_WriteReg( void *handle, uint8_t RegAddr, uint16_t NumByteToWrite, uint8_t *Data );

IIS2DH_Error_et IIS2DH_Get_DriverVersion(IIS2DH_DriverVersion_st *Version);
IIS2DH_Error_et IIS2DH_DeInit(void *handle);

IIS2DH_Error_et IIS2DH_Get_Temperature(void *handle, int16_t* value);

IIS2DH_Error_et IIS2DH_X_Activate(void *handle);
IIS2DH_Error_et IIS2DH_X_DeActivate(void *handle);
IIS2DH_Error_et IIS2DH_T_Activate(void *handle);
IIS2DH_Error_et IIS2DH_T_DeActivate(void *handle);
IIS2DH_Error_et IIS2DH_MemoryBoot(void *handle);
IIS2DH_Error_et IIS2DH_Set_PowerDownMode(void *handle);
IIS2DH_Error_et IIS2DH_Set_Hpf(void *handle, uint8_t hpf);
IIS2DH_Error_et IIS2DH_Get_Hpf(void *handle, uint8_t* hpf);
IIS2DH_Error_et IIS2DH_Set_Odr(void *handle, IIS2DH_Odr_et odr);
IIS2DH_Error_et IIS2DH_Get_Odr(void *handle, IIS2DH_Odr_et* odr);
IIS2DH_Error_et IIS2DH_Set_Fs(void *handle, IIS2DH_Fs_et fs);
IIS2DH_Error_et IIS2DH_Get_Fs(void *handle, IIS2DH_Fs_et* fs);
IIS2DH_Error_et IIS2DH_Set_SpiInterface(void *handle, IIS2DH_SPIMode_et spimode);
IIS2DH_Error_et IIS2DH_Get_SpiInterface(void *handle, IIS2DH_SPIMode_et* spimode);
IIS2DH_Error_et IIS2DH_Set_Om(void *handle, IIS2DH_Om_et om);
IIS2DH_Error_et IIS2DH_Get_Om(void *handle, IIS2DH_Om_et* om);
IIS2DH_Error_et IIS2DH_Set_Bdu(void *handle, IIS2DH_Bdu_et bdu);
IIS2DH_Error_et IIS2DH_Get_Bdu(void *handle, IIS2DH_Bdu_et* bdu);
IIS2DH_Error_et IIS2DH_Set_Ble(void *handle, IIS2DH_Ble_et ble);
IIS2DH_Error_et IIS2DH_Get_Ble(void *handle, IIS2DH_Ble_et* ble);
IIS2DH_Error_et IIS2DH_Set_AxisX(void *handle, IIS2DH_BitStatus_et newValue);
IIS2DH_Error_et IIS2DH_Get_AxisX(void *handle, IIS2DH_BitStatus_et* value);
IIS2DH_Error_et IIS2DH_Set_AxisY(void *handle, IIS2DH_BitStatus_et newValue);
IIS2DH_Error_et IIS2DH_Get_AxisY(void *handle, IIS2DH_BitStatus_et* value);
IIS2DH_Error_et IIS2DH_Set_AxisZ(void *handle, IIS2DH_BitStatus_et newValue);
IIS2DH_Error_et IIS2DH_Get_AxisZ(void *handle, IIS2DH_BitStatus_et* value);
IIS2DH_Error_et IIS2DH_Get_Acceleration(void *handle, uint8_t *buff);
IIS2DH_Error_et IIS2DH_Get_DeviceID(void *handle, uint8_t* deviceid);
IIS2DH_Error_et IIS2DH_Get_Int1Source(void *handle, uint8_t* Source);
IIS2DH_Error_et IIS2DH_Get_Int2Source(void *handle, uint8_t* Source);
IIS2DH_Error_et IIS2DH_Set_InterruptConfig(void *handle, IIS2DH_InterruptTypeDef_st* pIIS2DHInt);
IIS2DH_Error_et IIS2DH_Get_InterruptConfig(void *handle, IIS2DH_InterruptTypeDef_st* pIIS2DHInt);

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

#endif /* __IIS2DH_DRIVER__H */

/******************* (C) COPYRIGHT 2016 STMicroelectronics *****END OF FILE****/
