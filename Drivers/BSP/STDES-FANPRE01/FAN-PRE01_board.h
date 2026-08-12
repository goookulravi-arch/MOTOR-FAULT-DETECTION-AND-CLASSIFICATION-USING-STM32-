/**
  ******************************************************************************
  * @file    POC_board.h
  * @author  System LAB
  * @version V0.0.1
  * @date    08-August-2017
  * @brief   This file contains definitions for the mounted device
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


#ifdef __cplusplus
 extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"
#include "FAN-PRE01_accelero.h"
#include "FAN-PRE01_temperature.h"
#include "arm_math.h"
#include "MotionSP.h"
   
/** @addtogroup BSP
  * @{
  */

/** @addtogroup FAN-PRE_BOARD
  * @{
  */

/** @addtogroup FAN-PRE_BOARD_LOW_LEVEL
  * @{
  */ 

/** @defgroup FAN-PRE_BOARD_LOW_LEVEL_Exported_Types FAN-PRE BOARD LOW LEVEL Exported Types
  * @{
  */
typedef enum {

  USER_LED = 0
} AdpLed_TypeDef;

typedef enum {
  
  USER_BUTTON = 0,
} AdpButton_TypeDef;

typedef enum {
  
  BUTTON_MODE_GPIO = 0,
  BUTTON_MODE_EXTI = 1
} AdpButtonMode_TypeDef;


/**
  * @}
  */ 

/** @defgroup FAN-PRE_BOARD_LOW_LEVEL_Exported_Constants FAN-PRE BOARD LOW LEVEL Exported Constants
  * @{
  */ 

/** @defgroup FAN-PRE_BOARD_LOW_LEVEL_LED FAN-PRE BOARD LOW LEVEL LED
  * @{
  */
#define LEDn                                    1

#define USER_LED_PIN                            GPIO_PIN_8
#define USER_LED_GPIO_PORT                      GPIOA
#define USER_LED_GPIO_CLK_ENABLE()              __HAL_RCC_GPIOA_CLK_ENABLE()
#define USER_LED_GPIO_CLK_DISABLE()             __HAL_RCC_GPIOA_CLK_DISABLE()  

#define LEDx_GPIO_CLK_ENABLE(__INDEX__)         USER_LED_GPIO_CLK_ENABLE()
#define LEDx_GPIO_CLK_DISABLE(__INDEX__)        USER_LED_GPIO_CLK_DISABLE()

/**
  * @}
  */

/** @defgroup FAN-PRE_BOARD_LOW_LEVEL_BUS   FAN-PRE BOARD LOW LEVEL BUS
  * @{
  */

/** @addtogroup FAN-PRE_BOARD_SYSTICK   FAN-PRE BOARD SYSTICK 
  * @{
  */

#define SYSTICK_SW_PIN                           GPIO_PIN_1
#define SYSTICK_SW_IRQn                          EXTI1_IRQn
#define SYSTICK_SW_IRQ_PP                        3
#define SYSTICK_SW_IRQ_SP                        0
#define SYSTICK_SW_IRQHandler                    EXTI1_IRQHandler

/**
  * @}
  */

/** @addtogroup FAN-PRE_BOARD_SPI_BUS  FAN-PRE BOARD SPI BUS 
  * @{
  */

#define IIS2DH_SPI_MAX_CLOCK                    6000000 /* in MHz */
#define IIS2DH_SPI_BUS_CLOCK                    HAL_RCC_GetPCLK1Freq()
#define IIS2DH_SPI                              SPI2
#define IIS2DH_SPI_CLK_ENABLE()                 __HAL_RCC_SPI2_CLK_ENABLE()
#define IIS2DH_SPI_CLK_DISABLE()                __HAL_RCC_SPI2_CLK_DISABLE()
#define IIS2DH_SPI_MISO_GPIO_CLK_ENABLE()       __HAL_RCC_GPIOB_CLK_ENABLE()
#define IIS2DH_SPI_MOSI_GPIO_CLK_ENABLE()       __HAL_RCC_GPIOB_CLK_ENABLE()
#define IIS2DH_SPI_SCK_GPIO_CLK_ENABLE()        __HAL_RCC_GPIOB_CLK_ENABLE()
#define IIS2DH_SPI_MISO_GPIO_PORT               GPIOB
#define IIS2DH_SPI_MOSI_GPIO_PORT               GPIOB
#define IIS2DH_SPI_SCK_GPIO_PORT                GPIOB
#define IIS2DH_SPI_MISO_PIN                     GPIO_PIN_14
#define IIS2DH_SPI_MOSI_PIN                     GPIO_PIN_15
#define IIS2DH_SPI_SCK_PIN                      GPIO_PIN_13
#define IIS2DH_SPI_MISO_AF                      GPIO_AF5_SPI2
#define IIS2DH_SPI_MOSI_AF                      GPIO_AF5_SPI2
#define IIS2DH_SPI_SCK_AF                       GPIO_AF5_SPI2
#define IIS2DH_SPI_FORCE_RESET()                __HAL_RCC_SPI2_FORCE_RESET()
#define IIS2DH_SPI_RELEASE_RESET()              __HAL_RCC_SPI2_RELEASE_RESET()
#define IIS2DH_SPI_IRQn                         SPI2_IRQn
#define IIS2DH_SPI_IRQ_PP                       4
#define IIS2DH_SPI_IRQ_SP                       1
#define IIS2DH_SPI_IRQHandler                   SPI2_IRQHandler

#define IIS2DH_SPI_RX_DMA                       DMA1_Stream3
#define IIS2DH_SPI_RX_DMA_CH                    DMA_CHANNEL_3
#define IIS2DH_SPI_DMA_CLK_ENABLE()             __HAL_RCC_DMA1_CLK_ENABLE();
#define IIS2DH_SPI_RX_DMA_Stream_IRQn           DMA1_Stream1_IRQn
#define IIS2DH_SPI_RX_DMA_Stream_IRQ_PP         4
#define IIS2DH_SPI_RX_DMA_Stream_IRQ_SP         1
#define IIS2DH_SPI_RX_DMA_Stream_IRQHandler     DMA1_Stream1_IRQHandler
#define IIS2DH_SPI_TX_DMA                       DMA1_Stream4
#define IIS2DH_SPI_TX_DMA_CH                    DMA_CHANNEL_3
#define IIS2DH_SPI_TX_DMA_Stream_IRQn           DMA1_Stream4_IRQn
#define IIS2DH_SPI_TX_DMA_Stream_IRQ_PP         4
#define IIS2DH_SPI_TX_DMA_Stream_IRQ_SP         1
#define IIS2DH_SPI_TX_DMA_Stream_IRQHandler     DMA1_Stream4_IRQHandler

#define IIS2DH_CS_GPIO_PORT                     GPIOB
#define IIS2DH_CS_GPIO_CLK_ENABLE()             __HAL_RCC_GPIOB_CLK_ENABLE()
#define IIS2DH_CS_GPIO_CLK_DISABLE()            __GPIOB_CLK_DISABLE()
#define IIS2DH_CS_PIN                           GPIO_PIN_12

#define FAN_SPIx_TIMEOUT_MAX                   1000 /*<! Maximum timeout value for BUS waiting loops */
#define FAN_SPIx_BUFFERSIZE                    264

/**
  * @}
  */

/** @addtogroup FAN-PRE_BOARD_I2C_BUS FAN-PRE BOARD I2C BUS
  * @{
  */


#define STTS751_I2C                             I2C1
#define STTS751_I2C_CLK_ENABLE()                __HAL_RCC_I2C1_CLK_ENABLE()
#define STTS751_I2C_CLK_DISABLE()               __HAL_RCC_I2C1_CLK_DISABLE()
#define STTS751_I2C_SDA_GPIO_CLK_ENABLE()       __HAL_RCC_GPIOB_CLK_ENABLE()
#define STTS751_I2C_SCL_GPIO_CLK_ENABLE()       __HAL_RCC_GPIOB_CLK_ENABLE()
#define STTS751_I2C_SDA_GPIO_PORT               GPIOB
#define STTS751_I2C_SCL_GPIO_PORT               GPIOB
#define STTS751_I2C_SDA_PIN                     GPIO_PIN_9
#define STTS751_I2C_SCL_PIN                     GPIO_PIN_8
#define STTS751_I2C_SDA_AF                      GPIO_AF4_I2C1
#define STTS751_I2C_SCL_AF                      GPIO_AF4_I2C1
#define STTS751_I2C_FORCE_RESET()               __HAL_RCC_I2C1_FORCE_RESET()
#define STTS751_I2C_RELEASE_RESET()             __HAL_RCC_I2C1_RELEASE_RESET()
//#define STTS751_I2C_IRQn                        I2C2_IRQn
//#define STTS751_I2C_IRQ_PP                      4
//#define STTS751_I2C_IRQ_SP                      0
//#define STTS751_I2C_IRQHandler                  I2C2_IRQHandler

#define FAN_I2Cx_TIMEOUT_MAX                   1000 /*<! Maximum timeout value for BUS waiting loops */

/**
  * @}
  */

/** @addtogroup FAN-PRE_BOARD_SRV_UART FAN-PRE BOARD SRV UART
  * @{
  */    
    
    

#define SRV_UART                                USART2
#define SRV_UART_CLK_ENABLE()                   __HAL_RCC_USART2_CLK_ENABLE()
#define SRV_UART_CLK_DISABLE()                  __HAL_RCC_USART2_CLK_DISABLE()
#define SRV_UART_RX_Pin                         GPIO_PIN_3
#define SRV_UART_RX_GPIO_Port                   GPIOA
#define SRV_UART_RX_GPIO_CLK_ENABLE()           __HAL_RCC_GPIOA_CLK_ENABLE()
#define SRV_UART_RX_GPIO_AF                     GPIO_AF7_USART2
#define SRV_UART_TX_Pin                         GPIO_PIN_2
#define SRV_UART_TX_GPIO_Port                   GPIOA
#define SRV_UART_TX_GPIO_CLK_ENABLE()           __HAL_RCC_GPIOA_CLK_ENABLE()
#define SRV_UART_TX_GPIO_AF                     GPIO_AF7_USART2
#define SRV_UART_IRQn                           USART2_IRQn
#define SRV_UART_IRQ_PP                         2
#define SRV_UART_IRQ_SP                         0
#define SRV_UART_IRQHandler                     USART2_IRQHandler

#define SRV_UART_RX_DMA                         DMA1_Stream0
#define SRV_UART_RX_DMA_CH                      DMA_CHANNEL_4
#define SRV_UART_DMA_CLK_ENABLE()               __HAL_RCC_DMA1_CLK_ENABLE();
#define SRV_UART_RX_DMA_Stream_IRQn             DMA1_Stream0_IRQn
#define SRV_UART_RX_DMA_Stream_IRQ_PP           2
#define SRV_UART_RX_DMA_Stream_IRQ_SP           0
#define SRV_UART_RX_DMA_Stream_IRQHandler       DMA1_Stream0_IRQHandler
#define SRV_UART_TX_DMA                         DMA1_Stream7
#define SRV_UART_TX_DMA_CH                      DMA_CHANNEL_4
#define SRV_UART_TX_DMA_Stream_IRQn             DMA1_Stream7_IRQn
#define SRV_UART_TX_DMA_Stream_IRQ_PP           2
#define SRV_UART_TX_DMA_Stream_IRQ_SP           0
#define SRV_UART_TX_DMA_Stream_IRQHandler       DMA1_Stream7_IRQHandler
    
#define SRV_UART_TIMEOUT_MAX                    1000 /*<! Maximum timeout value for BUS waiting loops */
#define SRV_UART_BUFFER_SIZE                    200
    
/**
  * @}
  */



/** @addtogroup FAN-PRE_BOARD_GPIOs FAN-PRE BOARD GPIOs
  * @{
  */

    
#define USER_LED_Pin GPIO_PIN_8
#define USER_LED_GPIO_Port GPIOA


#define TACHO_FAN_MCU_Pin GPIO_PIN_3
#define TACHO_FAN_MCU_GPIO_Port GPIOB

#define VDD_EN_SENSOR_Pin GPIO_PIN_2
#define VDD_EN_SENSOR_GPIO_Port GPIOB

#define TACHO_MCU_FPGA_Pin GPIO_PIN_4
#define TACHO_MCU_FPGA_GPIO_Port GPIOB

#define PWM_FROM_FPGA_Pin GPIO_PIN_9
#define PWM_FROM_FPGA_GPIO_Port GPIOA

#define PWM_TO_FAN_Pin GPIO_PIN_7
#define PWM_TO_FAN_GPIO_Port GPIOA

  /**
* @}
*/
    
    
/** @addtogroup FAN-PRE_BOARD_Interrupts FAN-PRE BOARD Interrupts
  * @{
  */    
    
#define TACHO_FAN_MCU_IRQHandler            EXTI3_IRQHandler 
    
/**
  * @}
  */    
    
    
    
    
    
    
    
/**
  * @}
  */

/** @defgroup FAN-PRE_BOARD_LOW_LEVEL_IO FAN-PRE BOARD LOW LEVEL IO
  * @{
  */

/** @defgroup Accelero_Exported_Defines Accelero Exported Defines
  * @{
  */

#define IIS2DH_INT1_GPIO_PORT                   GPIOA
#define IIS2DH_INT1_GPIO_CLK_ENABLE()           __HAL_RCC_GPIOA_CLK_ENABLE()
#define IIS2DH_INT1_GPIO_CLK_DISABLE()          __HAL_RCC_GPIOA_CLK_DISABLE()
#define IIS2DH_INT1_PIN                         GPIO_PIN_4
#define IIS2DH_INT1_EXTI_IRQn                   EXTI4_IRQn
#define IIS2DH_INT1_EXTI_IRQ_PP                 1
#define IIS2DH_INT1_EXTI_IRQ_SP                 0
#define IIS2DH_INT1_EXTI_IRQHandler             EXTI4_IRQHandler

#define IIS2DH_SW_PIN                           GPIO_PIN_6
#define IIS2DH_SW_IRQn                          EXTI9_5_IRQn
#define IIS2DH_SW_IRQ_PP                        1
#define IIS2DH_SW_IRQ_SP                        1
#define IIS2DH_SW_IRQHandler                    EXTI9_5_IRQHandler

/**
  * @}
  */


/** @defgroup Temperature_Exported_Defines Temperature Exported Defines
  * @{
  */

#define STTS751_EVENT_GPIO_PORT                 GPIOB
#define STTS751_EVENT_GPIO_CLK_ENABLE()         __HAL_RCC_GPIOB_CLK_ENABLE()
#define STTS751_EVENT_GPIO_CLK_DISABLE()        __HAL_RCC_GPIOB_CLK_DISABLE()
#define STTS751_EVENT_PIN                       GPIO_PIN_10
#define STTS751_EVENT_EXTI_IRQn                 EXTI15_10_IRQn
#define STTS751_EVENT_EXTI_IRQ_PP               5
#define STTS751_EVENT_EXTI_IRQ_SP               0
#define STTS751_EVENT_EXTI_IRQHandler           EXTI15_10_IRQHandler

/**
  * @}
  */

/**
  * @}
  */

#define UTC_TXT_SIZE                            25
    
/**
  * @}
  */

/** @defgroup FAN-PRE_BOARD_LOW_LEVEL_Exported_Variables FAN-PRE BOARD LOW LEVEL Exported Variables
  * @{
  */



extern SPI_HandleTypeDef hIIS2DH_Spi;
extern I2C_HandleTypeDef hSTTS751_I2c;
extern UART_HandleTypeDef hSrvUart;
extern UART_HandleTypeDef hIoLinkUart;
extern uint8_t SrvUartTxBuffer[];
extern uint8_t SrvUartRxBuffer[];
extern uint8_t SrvUartRxFilled;
extern sAcceleroODR_t AcceleroODR;
extern SensorVal_f_t AcceleroAxes;
extern float Temperature[TEMPERATURE_SENSORS_MAX_NUM];

/**
  * @}
  */

/** @defgroup FAN-PRE_BOARD_LOW_LEVEL_Exported_Functions FAN-PRE BOARD LOW LEVEL Exported Functions
  * @{
  */

uint32_t BSP_GetVersion(void);

uint32_t BSP_GetTick(void);

void BSP_LED_Init(AdpLed_TypeDef Led);
void BSP_LED_DeInit(AdpLed_TypeDef Led);
void BSP_LED_On(AdpLed_TypeDef Led);
void BSP_LED_Off(AdpLed_TypeDef Led);
void BSP_LED_Toggle(AdpLed_TypeDef Led);
void GPIO_Init(void);
uint8_t IIS2DH_SPI_Init(void);
uint8_t STTS751_I2C_Init(void);
uint8_t BSP_ACCELERO_Start(ACCELERO_ID_t Accelero_Id);
uint8_t BSP_TEMPERATURE_Start(TEMPERATURE_ID_t Temperature_Id);


void SRV_UART_Init(void);
void UartFloatTransmit(UART_HandleTypeDef *huart, float *pFloat2Send, uint16_t Size, uint32_t Timeout);
void Accelero_UartDataSend(void);
void SPIx_MspInit(SPI_HandleTypeDef* spiHandle);
void SPIx_MspDeInit(SPI_HandleTypeDef* spiHandle);
void SPIx_Error(SPI_HandleTypeDef* spiHandle);
uint8_t SPIx_ReadData( SPI_HandleTypeDef* spiHandle, uint8_t Reg, uint8_t* pBuffer, uint16_t Size );
uint8_t SPIx_WriteData( SPI_HandleTypeDef* spiHandle, uint8_t Reg, uint8_t* pBuffer, uint16_t Size );
uint8_t SPIx_GetBaudRatePrescaler(uint32_t APB_Clock, uint32_t SPI_maxClock, uint32_t *pBaudRatePrescaler);
void I2Cx_MspInit(I2C_HandleTypeDef* i2cHandle);
void I2Cx_MspDeInit(I2C_HandleTypeDef* i2cHandle);
void I2Cx_Error(I2C_HandleTypeDef* i2cHandle);
uint8_t I2Cx_ReadData( I2C_HandleTypeDef* i2cHandle, uint8_t Addr, uint8_t Reg, uint8_t* pBuffer, uint16_t Size );
uint8_t I2Cx_WriteData( I2C_HandleTypeDef* i2cHandle, uint8_t Addr, uint8_t Reg, uint8_t* pBuffer, uint16_t Size );
void SRV_UART_MspInit(UART_HandleTypeDef* uartHandle);
void SRV_UART_MspDeInit(UART_HandleTypeDef* uartHandle);
uint8_t MotionSP_Acc_ODR_Measuring(sAcceleroODR_t *pAcceleroODR);
DrvStatusTypeDef IIS2DH_IO_Init( void );
DrvStatusTypeDef STTS751_IO_Init( void );
uint8_t Sensor_IO_Write( void *handle, uint8_t WriteAddr, uint8_t *pBuffer, uint16_t nBytesToWrite );
uint8_t Sensor_IO_Read( void *handle, uint8_t ReadAddr, uint8_t *pBuffer, uint16_t nBytesToRead );
void Sensor_Supply_On (void);
void Sensor_Supply_Off (void);

uint16_t Get_FanSpeed(uint16_t Frequency);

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



/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
