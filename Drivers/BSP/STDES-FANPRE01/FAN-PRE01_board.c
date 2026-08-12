/**
  ******************************************************************************
  * @file    FAN-PRE_board.c
  * @author  System LAB
  * @version V1.0.0
  * @date    04-July-2019
  * @brief   This file provides set of firmware functions to manage the
  *          mounted device 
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

#include "FAN-PRE01_board.h"
#include "MotionSP.h"
#include "MotionSP_Config.h"
#include "MotionSP_Manager.h"

/** @defgroup BSP BSP
  * @{
  */ 

/** @defgroup FAN_BOARD FAN-PRE BOARD
  * @{
  */   
    
/** @defgroup FAN_BOARD_LOW_LEVEL FAN-PRE BOARD LOW LEVEL
  * @{
  */ 

/** @defgroup FAN_BOARD_LOW_LEVEL_Private_TypesDefinitions FAN-PRE BOARD LOW LEVEL Private TypesDefinitions
  * @{
  */ 
SPI_HandleTypeDef hIIS2DH_Spi;
I2C_HandleTypeDef hSTTS751_I2c;
UART_HandleTypeDef hSrvUart;
DMA_HandleTypeDef hdma_SrvUart_tx;
DMA_HandleTypeDef hdma_SrvUart_rx;
GPIO_TypeDef* GPIO_PORT[LEDn] = {USER_LED_GPIO_PORT};
const uint16_t GPIO_PIN[LEDn] = {USER_LED_PIN};
extern DMA_HandleTypeDef hdma_SrvUart_rx;
extern DMA_HandleTypeDef hdma_SrvUart_tx;
extern __IO uint16_t Speed_RPM;
/**
  * @}
  */ 

/** @defgroup FAN_BOARD_LOW_LEVEL_Private_Defines FAN-PRE BOARD LOW LEVEL Private Defines
  * @{
  */ 


/**
  * @}
  */ 

/** @defgroup FAN_BOARD_LOW_LEVEL_Private_Macros FAN-PRE BOARD LOW LEVEL Private Macros
  * @{
  */ 


/**
  * @}
  */ 

/** @defgroup FAN_BOARD_LOW_LEVEL_Private_Variables FAN-PRE BOARD LOW LEVEL Private Variables
  * @{
  */

uint16_t startS;
SensorVal_f_t AcceleroAxes;
extern sAcceleroODR_t AcceleroODR;
float Temperature[TEMPERATURE_SENSORS_MAX_NUM];
static uint32_t SPI_Timeout = FAN_SPIx_TIMEOUT_MAX;    //!< Value of Timeout when SPI communication fails
static uint8_t SPI_TxBuffer[FAN_SPIx_BUFFERSIZE];
static uint8_t SPI_RxBuffer[FAN_SPIx_BUFFERSIZE];
static uint32_t I2C_Timeout = FAN_I2Cx_TIMEOUT_MAX;    //!< Value of Timeout when I2C communication fails

void *ACCELERO_handle[ACCELERO_SENSORS_MAX_NUM] = NULL;       //!< Pointer to handle the accelerometer
void *TEMPERATURE_handle[TEMPERATURE_SENSORS_MAX_NUM] = NULL; //!< Pointer to handle the temperature sensor



/**
  * @}
  */
    
/** @defgroup FAN_BOARD_LOW_LEVEL_Private_FunctionPrototypes FAN-PRE BOARD LOW LEVEL Private FunctionPrototypes
  * @{
  */


/**
  * @}
  */

/** @defgroup FAN_BOARD_LOW_LEVEL_Imported_Function FAN-PRE BOARD LOW LEVEL Imported Function
  * @{
  */

extern void __Error_Handler(char *, int);

/**
  * @}
  */

/** @defgroup FAN_BOARD_LOW_LEVEL_Private_Functions FAN-PRE BOARD LOW LEVEL Private Functions
  * @{
  */ 


/**
  * @brief Provides a tick value in millisecond.
  * @retval tick value
  */
uint32_t BSP_GetTick(void)
{
  return HAL_GetTick();
}

/** Configure pins as 
        * Analog 
        * Input 
        * Output
        * EVENT_OUT
        * EXTI
        * Free pins are configured automatically as Analog (this feature is enabled through 
        * the Code Generation settings)
*/
void GPIO_Init(void)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  
  HAL_GPIO_WritePin(TACHO_MCU_FPGA_GPIO_Port, TACHO_MCU_FPGA_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(USER_LED_GPIO_Port, USER_LED_Pin, GPIO_PIN_RESET);  
  HAL_GPIO_WritePin(VDD_EN_SENSOR_GPIO_Port,VDD_EN_SENSOR_Pin,GPIO_PIN_RESET); 
  
  /*Configure GPIO pins : Output Pin for Tacho transmission*/
  
  GPIO_InitStruct.Pin = TACHO_MCU_FPGA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(TACHO_MCU_FPGA_GPIO_Port, &GPIO_InitStruct); 
  
  /*Configure GPIO pins : Output Pin for Sensors supply voltage enable*/
  
  GPIO_InitStruct.Pin = VDD_EN_SENSOR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(VDD_EN_SENSOR_GPIO_Port, &GPIO_InitStruct); 
     
  /*Configure GPIO pin : Debug Pin */
  
  GPIO_InitStruct.Pin = USER_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USER_LED_GPIO_Port, &GPIO_InitStruct);
  
    
  HAL_NVIC_SetPriority(EXTI2_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI2_IRQn);

  HAL_NVIC_SetPriority(EXTI3_IRQn, 1,0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);

}

/******************************************************************************
                            SENSORS SUPPLY VOLTAGE 
*******************************************************************************/

void Sensor_Supply_On (void)
{
 HAL_GPIO_WritePin(VDD_EN_SENSOR_GPIO_Port,VDD_EN_SENSOR_Pin,GPIO_PIN_SET); 
}


void Sensor_Supply_Off (void)
{
 HAL_GPIO_WritePin(VDD_EN_SENSOR_GPIO_Port,VDD_EN_SENSOR_Pin,GPIO_PIN_RESET); 
}




/******************************************************************************
                            BUS OPERATIONS
*******************************************************************************/

/******************************* SPI ********************************/

/**
  * @brief  Configures SPI interface for Accelerometer.
  * @param  None
  * @retval 0 in case of success
  * @retval 1 in case of failure
  */
uint8_t IIS2DH_SPI_Init(void) {
  
  uint32_t spiBaudRatePrescaler = 0;
  
  if (SPIx_GetBaudRatePrescaler(IIS2DH_SPI_BUS_CLOCK, IIS2DH_SPI_MAX_CLOCK, &spiBaudRatePrescaler))
    return 1;
  
  
  hIIS2DH_Spi.Instance = IIS2DH_SPI;
  hIIS2DH_Spi.Init.Mode = SPI_MODE_MASTER;
  hIIS2DH_Spi.Init.Direction = SPI_DIRECTION_2LINES;
  hIIS2DH_Spi.Init.DataSize = SPI_DATASIZE_8BIT;
  hIIS2DH_Spi.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hIIS2DH_Spi.Init.CLKPhase = SPI_PHASE_2EDGE;
  hIIS2DH_Spi.Init.NSS = SPI_NSS_SOFT;
  hIIS2DH_Spi.Init.BaudRatePrescaler = spiBaudRatePrescaler;
  hIIS2DH_Spi.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hIIS2DH_Spi.Init.TIMode = SPI_TIMODE_DISABLE;
  hIIS2DH_Spi.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hIIS2DH_Spi.Init.CRCPolynomial = 10;
  
  SPIx_MspInit(&hIIS2DH_Spi);
  
  if (HAL_SPI_Init(&hIIS2DH_Spi) != HAL_OK) {
    
    __Error_Handler(__FILE__, __LINE__);
  }
  
  if( HAL_SPI_GetState( &hIIS2DH_Spi) == HAL_SPI_STATE_READY ) {
    
    return 0;
  }
  else {
    
    return 1;
  }
}


/**
  * @brief  SPI MSP Init .
  * @param  [in] peripheral handler structure
  * @retval None
  */
static void SPIx_MspInit(SPI_HandleTypeDef* spiHandle) {
  
  GPIO_InitTypeDef GPIO_InitStruct;

  if(spiHandle->Instance==IIS2DH_SPI) {
    
    /* Peripheral GPIO clock enable */
    IIS2DH_SPI_MISO_GPIO_CLK_ENABLE();
    IIS2DH_SPI_MOSI_GPIO_CLK_ENABLE();
    IIS2DH_SPI_SCK_GPIO_CLK_ENABLE();
    
    /* Accelerometer SPI GPIO Configuration */
    
    /* Accelerometer SPI MISO Init */  
    GPIO_InitStruct.Pin = IIS2DH_SPI_MISO_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = IIS2DH_SPI_MISO_AF;
    HAL_GPIO_Init(IIS2DH_SPI_MISO_GPIO_PORT, &GPIO_InitStruct);
    
    /* Accelerometer SPI MOSI Init */ 
    GPIO_InitStruct.Pin = IIS2DH_SPI_MOSI_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = IIS2DH_SPI_MOSI_AF;
    HAL_GPIO_Init(IIS2DH_SPI_MOSI_GPIO_PORT, &GPIO_InitStruct);
    
    /* Accelerometer SPI SCK Init */ 
    GPIO_InitStruct.Pin = IIS2DH_SPI_SCK_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = IIS2DH_SPI_SCK_AF;
    HAL_GPIO_Init(IIS2DH_SPI_SCK_GPIO_PORT, &GPIO_InitStruct);
    
  /* SPI Peripheral clock enable */
  IIS2DH_SPI_CLK_ENABLE();
  }
}



/**
  * @brief  SPI MSP DeInit
  * @param  [in] peripheral handler structure
  * @retval None
***/

static void SPIx_MspDeInit(SPI_HandleTypeDef* spiHandle) {
  
  if(spiHandle->Instance==IIS2DH_SPI) {
    
    /* Peripheral clock disable */
    IIS2DH_SPI_CLK_DISABLE();
    
    /* Accelerometer SPI MISO De-Init */
    HAL_GPIO_DeInit(IIS2DH_SPI_MISO_GPIO_PORT, IIS2DH_SPI_MISO_PIN);
    /* Accelerometer SPI MOSI De-Init */
    HAL_GPIO_DeInit(IIS2DH_SPI_MOSI_GPIO_PORT, IIS2DH_SPI_MOSI_PIN);
    /* Accelerometer SPI SCK De-Init */
    HAL_GPIO_DeInit(IIS2DH_SPI_SCK_GPIO_PORT, IIS2DH_SPI_SCK_PIN);

  }
} 

/**
  * @brief  Manages error callback by re-initializing SPI
  * @retval None
  */
void SPIx_Error(SPI_HandleTypeDef* spiHandle) {
  
  /* De-initialize the SPI MSP */
  SPIx_MspDeInit(spiHandle);
  /* De-initialize the SPI comunication bus */
  HAL_SPI_DeInit(spiHandle);
  
  /*FIXME: We need to wait a while in order to have SPI that works fine after deinit */
  HAL_Delay(1);
  
  if ( (spiHandle->Instance)==IIS2DH_SPI ) {
    
    /* Re-Initiaize the SPI comunication bus */
    IIS2DH_SPI_Init();
  }
}

/**
  * @brief  Read a register of the device through BUS
  * @param  Addr Device address on BUS
  * @param  Reg The target register address to read
  * @param  pBuffer The data to be read
  * @param  Size Number of bytes to be read
  * @retval 0 in case of success
  * @retval 1 in case of failure
  */
static uint8_t SPIx_ReadData( SPI_HandleTypeDef* spiHandle, uint8_t Reg, uint8_t* pBuffer, uint16_t Size ) {
  
  HAL_StatusTypeDef status = HAL_ERROR;
  
  GPIO_TypeDef* GPIOx;
  uint16_t GPIO_Pin_x;
  uint8_t i;
  
  if ( (spiHandle->Instance)==IIS2DH_SPI ) {
    
    GPIOx       = IIS2DH_CS_GPIO_PORT;
    GPIO_Pin_x  = IIS2DH_CS_PIN;
  }
  else
    return status;
  
  Reg &= 0x3F;    // Reset bit [7-6]
  Reg |= 0x80;    // Enable reading from the device
  
  if (Size > 1)
    Reg |= 0x40;  // Enable multiple reading
  
  SPI_TxBuffer[0] = Reg;
  SPI_RxBuffer[0] = 0x00;
  
  for (i=0; i<Size; i++) {
    
    SPI_TxBuffer[i+1] = 0x00;
    SPI_RxBuffer[i+1] = 0x00;
  }
  
  HAL_GPIO_WritePin(GPIOx, GPIO_Pin_x, GPIO_PIN_RESET);
  status = HAL_SPI_TransmitReceive( spiHandle, SPI_TxBuffer, SPI_RxBuffer, Size + 1, SPI_Timeout );
  HAL_GPIO_WritePin(GPIOx, GPIO_Pin_x, GPIO_PIN_SET);
  
  /* Check the communication status */
  if( status != HAL_OK ) {
    
    /* Execute user timeout callback */
    SPIx_Error( spiHandle );
    return 1;
  }
  else {
    
    for (i=0; i<Size; i++)
      pBuffer[i] = SPI_RxBuffer[i+1];
    return 0;
  }
}

/**
  * @brief  Write data to the register of the device through BUS
  * @param  Addr Device address on BUS
  * @param  Reg The target register address to be written
  * @param  pBuffer The data to be written
  * @param  Size Number of bytes to be written
  * @retval 0 in case of success
  * @retval 1 in case of failure
*/
static uint8_t SPIx_WriteData( SPI_HandleTypeDef* spiHandle, uint8_t Reg, uint8_t* pBuffer, uint16_t Size ) {
  
  HAL_StatusTypeDef status = HAL_OK;
  
  GPIO_TypeDef* GPIOx;
  uint16_t GPIO_Pin_x;
  uint8_t i;
  
  if ( (spiHandle->Instance)==IIS2DH_SPI ) {
    
    GPIOx       = IIS2DH_CS_GPIO_PORT;
    GPIO_Pin_x  = IIS2DH_CS_PIN;
  }
  else
    return status;
  
  Reg &= 0x3F;    // Reset bit [7-6]
  Reg &= 0x7F;    // Enable writing to the device
  
  if (Size > 1)
    Reg |= 0x40;  // Enable multiple writing
  
  SPI_TxBuffer[0] = Reg;
  
  for (i=0; i<Size; i++) {
    
    SPI_TxBuffer[i+1] = pBuffer[i];
  }
  
  HAL_GPIO_WritePin(GPIOx, GPIO_Pin_x, GPIO_PIN_RESET);
  status = HAL_SPI_TransmitReceive( spiHandle, SPI_TxBuffer, SPI_RxBuffer, Size + 1, SPI_Timeout );
  HAL_GPIO_WritePin(GPIOx, GPIO_Pin_x, GPIO_PIN_SET);
  
  /* Check the communication status */
  if( status != HAL_OK ) {
    
    /* Execute user timeout callback */
    SPIx_Error( spiHandle );
    return 1;
  }
  else {
    
    return 0;
  }
}

static uint8_t SPIx_GetBaudRatePrescaler(uint32_t APB_Clock, uint32_t SPI_maxClock, uint32_t *pBaudRatePrescaler) {
  
  uint32_t clockDivider = 0;
  
  clockDivider = APB_Clock / SPI_maxClock;
  
  if (clockDivider <= 2)
    *pBaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  else
    if (clockDivider <= 4)
      *pBaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
    else
      if (clockDivider <= 8)
        *pBaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
      else
        if (clockDivider <= 16)
          *pBaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
        else
          if (clockDivider <= 32)
            *pBaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
          else
            if (clockDivider <= 64)
              *pBaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
            else
              if (clockDivider <= 128)
                *pBaudRatePrescaler = SPI_BAUDRATEPRESCALER_128;
              else
                if (clockDivider <= 256)
                  *pBaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
                else
                  return 1;
                
  return 0;
                
}


/**
  * @brief  Configures I2C interface for Temperature Sensor.
  * @param  None
  * @retval 0 in case of success
  * @retval 1 in case of failure
  */
uint8_t STTS751_I2C_Init(void) {
  
  if( HAL_I2C_GetState( &hSTTS751_I2c) == HAL_I2C_STATE_RESET )
  {
    hSTTS751_I2c.Instance = STTS751_I2C;
    hSTTS751_I2c.Init.ClockSpeed = 400000;
    hSTTS751_I2c.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hSTTS751_I2c.Init.OwnAddress1 = 0;
    hSTTS751_I2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hSTTS751_I2c.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hSTTS751_I2c.Init.OwnAddress2 = 0;
    hSTTS751_I2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hSTTS751_I2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    
    I2Cx_MspInit(&hSTTS751_I2c);
    
    if (HAL_I2C_Init(&hSTTS751_I2c) != HAL_OK) {
      
      __Error_Handler(__FILE__, __LINE__);
    }
    
    if( HAL_I2C_GetState( &hSTTS751_I2c) == HAL_I2C_STATE_READY ) {
      
      return 0;
    }
    else {
      
      return 1;
    }
  }
  
  return 0;
}



/**
  * @brief  I2C MSP Init
  * @param  [in] peripheral handler structure
  * @retval None
***/

static void I2Cx_MspInit(I2C_HandleTypeDef* i2cHandle) {

  GPIO_InitTypeDef GPIO_InitStruct;

  if(i2cHandle->Instance==STTS751_I2C) {
    
    /* Peripheral GPIO clock enable */
    STTS751_I2C_SCL_GPIO_CLK_ENABLE();
    STTS751_I2C_SDA_GPIO_CLK_ENABLE();
    
    /* I2C patch for SDA not high *********************************************/
    
    /* Put I2C SDA pin in input */
    STTS751_I2C_SDA_GPIO_PORT->MODER &= ~0x00000003;//~STTS751_I2C_SDA_GPIO_MODE_MASK;
    /* Put I2C SCL pin in input */
    STTS751_I2C_SCL_GPIO_PORT->MODER &= ~0x0000000C;//~STTS751_I2C_SCL_GPIO_MODE_MASK;
    
    /* Check for I2C SDA pin is not high */
    if ((STTS751_I2C_SDA_GPIO_PORT->IDR & STTS751_I2C_SDA_PIN) == 0x00) {
      
      /* Put I2C SCL pin in output */
      STTS751_I2C_SCL_GPIO_PORT->MODER |= 0x00000004;//(0x01 << STTS751_I2C_SCL_GPIO_MODE_BIT);
      do {
        
        HAL_GPIO_WritePin(STTS751_I2C_SCL_GPIO_PORT, STTS751_I2C_SCL_PIN, GPIO_PIN_RESET);
        HAL_Delay(2);
        HAL_GPIO_WritePin(STTS751_I2C_SCL_GPIO_PORT, STTS751_I2C_SCL_PIN, GPIO_PIN_SET);
        HAL_Delay(2);        
      } while ((STTS751_I2C_SDA_GPIO_PORT->IDR & STTS751_I2C_SDA_PIN) == 0x00);
    }
    /***************************************************************************/

    /* Temperature Sensor I2C GPIO Configuration */
    
    /* Temperature Sensor I2C SDA Init */
    GPIO_InitStruct.Pin = STTS751_I2C_SDA_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = STTS751_I2C_SDA_AF;
    HAL_GPIO_Init(STTS751_I2C_SDA_GPIO_PORT, &GPIO_InitStruct);

    /* Temperature Sensor I2C SCL Init */
    GPIO_InitStruct.Pin = STTS751_I2C_SCL_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = STTS751_I2C_SCL_AF;
    HAL_GPIO_Init(STTS751_I2C_SCL_GPIO_PORT, &GPIO_InitStruct);
    
    /* I2C Peripheral clock enable */
    STTS751_I2C_CLK_ENABLE();
    
    STTS751_I2C_FORCE_RESET();
    HAL_Delay(125);
    STTS751_I2C_RELEASE_RESET();

  }
}



/**
  * @brief  I2C MSP DeInit
  * @param  [in] peripheral handler structure
  * @retval None
***/

static void I2Cx_MspDeInit(I2C_HandleTypeDef* i2cHandle) {
  
  if(i2cHandle->Instance==STTS751_I2C) {
    
    /* Peripheral clock disable */
    STTS751_I2C_CLK_DISABLE();
    
    /* Temperature Sensor I2C GPIO Configuration */
    
    /* Temperature Sensor I2C SDA De-Init */
    HAL_GPIO_DeInit(STTS751_I2C_SDA_GPIO_PORT, STTS751_I2C_SDA_PIN);
    /* Temperature Sensor I2C SCL De-Init */
    HAL_GPIO_DeInit(STTS751_I2C_SCL_GPIO_PORT, STTS751_I2C_SCL_PIN);
  }
} 

/**
  * @brief  Read a register of the device through BUS
  * @param  Addr Device address on BUS
  * @param  Reg The target register address to read
  * @param  pBuffer The data to be read
  * @param  Size Number of bytes to be read
  * @retval 0 in case of success
  * @retval 1 in case of failure
*/
static uint8_t I2Cx_ReadData( I2C_HandleTypeDef* i2cHandle, uint8_t Addr, uint8_t Reg, uint8_t* pBuffer, uint16_t Size ) {
  
  HAL_StatusTypeDef status = HAL_OK;
  
  status = HAL_I2C_Mem_Read( i2cHandle, Addr, ( uint16_t )Reg, I2C_MEMADD_SIZE_8BIT, pBuffer, Size, I2C_Timeout );
  
  /* Check the communication status */
  if( status != HAL_OK ) {
    
    /* Execute user timeout callback */
    I2Cx_Error( i2cHandle );
    return 1;
  }
  else {
    
    return 0;
  }
}

/**
  * @brief  Write data to the register of the device through BUS
  * @param  Addr Device address on BUS
  * @param  Reg The target register address to be written
  * @param  pBuffer The data to be written
  * @param  Size Number of bytes to be written
  * @retval 0 in case of success
  * @retval 1 in case of failure
*/
static uint8_t I2Cx_WriteData( I2C_HandleTypeDef* i2cHandle, uint8_t Addr, uint8_t Reg, uint8_t* pBuffer, uint16_t Size ) {
  
  HAL_StatusTypeDef status = HAL_OK;
  
  status = HAL_I2C_Mem_Write( i2cHandle, Addr, ( uint16_t )Reg, I2C_MEMADD_SIZE_8BIT, pBuffer, Size, I2C_Timeout );
  
  /* Check the communication status */
  if( status != HAL_OK ) {
    
    /* Execute user timeout callback */
    I2Cx_Error( i2cHandle );
    return 1;
  }
  else {
    
    return 0;
  }
}

/**
  * @brief  Manages error callback by re-initializing I2C
  * @retval None
  */
void I2Cx_Error( I2C_HandleTypeDef* i2cHandle ) {
  
  /* De-initialize the I2C MSP */
  I2Cx_MspDeInit(i2cHandle);
  /* De-initialize the I2C comunication bus */
  HAL_I2C_DeInit(i2cHandle);
  
  /*FIXME: We need to wait a while in order to have SPI that works fine after deinit */
  HAL_Delay(1);

  if ( (i2cHandle->Instance)==STTS751_I2C ) {
    
    /* Re-Initiaize the I2C comunication bus */
    STTS751_I2C_Init();
  }
}

/****************************** USART *******************************/
/**
  * @brief Service UART initialization
  * @return None
  */
void SRV_UART_Init(void) {
  
  /* DMA controller clock enable */
  SRV_UART_DMA_CLK_ENABLE();
  
  /* Service UART DMA Stream IRQ interrupt configuration for RX */
  HAL_NVIC_SetPriority(SRV_UART_RX_DMA_Stream_IRQn, SRV_UART_RX_DMA_Stream_IRQ_PP, SRV_UART_RX_DMA_Stream_IRQ_SP);
  HAL_NVIC_EnableIRQ(SRV_UART_RX_DMA_Stream_IRQn);

  /* Service UART DMA Stream IRQ interrupt configuration for TX */
  HAL_NVIC_SetPriority(SRV_UART_TX_DMA_Stream_IRQn, SRV_UART_TX_DMA_Stream_IRQ_PP, SRV_UART_TX_DMA_Stream_IRQ_SP);
  HAL_NVIC_EnableIRQ(SRV_UART_TX_DMA_Stream_IRQn);
  
  hSrvUart.Instance = SRV_UART;
  hSrvUart.Init.BaudRate = SRV_UART_BAUDRATE;
  hSrvUart.Init.WordLength = UART_WORDLENGTH_8B;
  hSrvUart.Init.StopBits = UART_STOPBITS_1;
  hSrvUart.Init.Parity = UART_PARITY_NONE;
  hSrvUart.Init.Mode = UART_MODE_TX_RX;
  hSrvUart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hSrvUart.Init.OverSampling = UART_OVERSAMPLING_16;
  
  SRV_UART_MspInit(&hSrvUart);
  
  if (HAL_UART_Init(&hSrvUart) != HAL_OK) {
    
    __Error_Handler(__FILE__, __LINE__);
  }
}

/**
  * @brief Service UART MSP initialization
  * @param [in] uartHandle UART handle Structure
  * @return None
  */
static void SRV_UART_MspInit(UART_HandleTypeDef* uartHandle) {
  
  GPIO_InitTypeDef GPIO_InitStruct;
  
  if(uartHandle->Instance==SRV_UART) {
    
    /* Peripheral clock enable */
    SRV_UART_CLK_ENABLE();
    SRV_UART_RX_GPIO_CLK_ENABLE();
    SRV_UART_TX_GPIO_CLK_ENABLE();
  
    /* Service UART GPIO Configuration */
    /* Service UART_RX Init */
    GPIO_InitStruct.Pin = SRV_UART_RX_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = SRV_UART_RX_GPIO_AF;
    HAL_GPIO_Init(SRV_UART_RX_GPIO_Port, &GPIO_InitStruct);
    /* Service UART_TX Init */
    GPIO_InitStruct.Pin = SRV_UART_TX_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = SRV_UART_TX_GPIO_AF;
    HAL_GPIO_Init(SRV_UART_TX_GPIO_Port, &GPIO_InitStruct);
    
    
/* Service UART_RX Init */
  hdma_SrvUart_rx.Instance = SRV_UART_RX_DMA;
  hdma_SrvUart_rx.Init.Channel = SRV_UART_RX_DMA_CH;
  hdma_SrvUart_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_SrvUart_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_SrvUart_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_SrvUart_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_SrvUart_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_SrvUart_rx.Init.Mode = DMA_CIRCULAR;
  hdma_SrvUart_rx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_SrvUart_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;


    /* Service UART interrupt Init */
    HAL_NVIC_SetPriority(SRV_UART_IRQn, SRV_UART_IRQ_PP, SRV_UART_IRQ_SP);
    HAL_NVIC_EnableIRQ(SRV_UART_IRQn);
  }
}

/**
  * @brief Service UART MSP de-initialization
  * @param [in] uartHandle UART handle Structure
  * @return None
  */
static void SRV_UART_MspDeInit(UART_HandleTypeDef* uartHandle) {
  
  if(uartHandle->Instance==SRV_UART) {
    
    /* Peripheral clock disable */
    SRV_UART_CLK_DISABLE();
  
    /* Service UART GPIO Configuration */
    /* Service UART_RX Init */
    HAL_GPIO_DeInit(SRV_UART_RX_GPIO_Port, SRV_UART_RX_Pin);
    /* Service UART_TX Init */
    HAL_GPIO_DeInit(SRV_UART_TX_GPIO_Port, SRV_UART_TX_Pin);
    
    /* Service UART_RX Deinit */  
    HAL_DMA_DeInit(uartHandle->hdmarx);
    /* Service UART_TX Deinit */
    HAL_DMA_DeInit(uartHandle->hdmatx);

    /* Service UART interrupt Deinit */
    HAL_NVIC_DisableIRQ(SRV_UART_IRQn);
  }
}

/**
 * @brief Transmit numbers as float via UART
 * @param [in] huart Pointer to a UART_HandleTypeDef structure
 * @param [in] pFloat2Send Pointer to the float to be sent
 * @param [in] Size Number of float to be sent
 * @param [in] Timeout Timeout duration 
 * @return None
 */
void UartFloatTransmit(UART_HandleTypeDef *huart, float *pFloat2Send, uint16_t Size, uint32_t Timeout) {
  
  while((HAL_UART_GetState(huart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
  if (Timeout == 0)
    HAL_UART_Transmit_DMA(huart, (uint8_t *)pFloat2Send, (Size * sizeof(float)));
  else
    HAL_UART_Transmit(huart, (uint8_t *)pFloat2Send, (Size * sizeof(float)), Timeout);
}


/**************************** ACCELEROMETER SENSOR ****************************/

/**
  * @brief Starts the accelerometer
  * @param None
  * @return 0 in case of success
  * @return 1 in case of failure
  */
uint8_t BSP_ACCELERO_Start(ACCELERO_ID_t Accelero_Id) {
  
  uint8_t retValue = 1;
  uint8_t status;
  uint32_t tkStart;
  SensorAxesRaw_t AcceleroAxesRaw;
  

  while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
  
  switch (Accelero_Id) {
    
  case IIS2DH_X_0:
    strcpy((char *)SrvUartTxBuffer, "IIS2DH (Accelerometer): ");
    break;
  }
  HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
  
  if ( BSP_ACCELERO_Init( Accelero_Id, &ACCELERO_handle[Accelero_Id] ) == COMPONENT_OK ) {
    

    strcpy((char *)SrvUartTxBuffer, "Initialized ");
    HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);

    if ( BSP_ACCELERO_Sensor_Enable( ACCELERO_handle[Accelero_Id] ) == COMPONENT_OK ) {
      

      strcpy((char *)SrvUartTxBuffer, "Enabled ");
      HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
      
      // Read the accelerometer data to clear the data ready flag
      BSP_ACCELERO_Get_AxesRaw( ACCELERO_handle[Accelero_Id], &AcceleroAxesRaw );

      // Wait for accelerometer data available within 1s
      status = 0;
      tkStart = BSP_GetTick();
      do {
        if ( BSP_ACCELERO_Get_DRDY_Status( ACCELERO_handle[Accelero_Id], &status ) != COMPONENT_OK ){
          break;
        }
      } while ( (status != 1) &&  ((BSP_GetTick() - tkStart) < 1000) );
      
      if (status == 1) {
        BSP_ACCELERO_Get_AxesRaw( ACCELERO_handle[Accelero_Id], &AcceleroAxesRaw );
      }
      else {


        strcpy((char *)SrvUartTxBuffer, "Error ");
        HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
        retValue = 1;
      }

      retValue = 0;
    }
    else {
      
      // Accelerometer is not enabled

      strcpy((char *)SrvUartTxBuffer, "Not Enabled ");
      HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
    }
  }
  else {

    // Accelerometer is not initialized

    strcpy((char *)SrvUartTxBuffer, "Not Initialized ");
    HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
  }
    

  strcpy((char *)SrvUartTxBuffer, "\r\n");
  HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
  
  if (MotionSP_Accelero_MeasurementInit() != 0) { /* ODR range outside */
    
    retValue = 1;
  }
  
  return retValue;
}

/**************************** TEMPERATURE SENSOR ******************************/

/**
  * @brief Starts the temperature sensor
  * @param Temperature_ID Temperature Sensor ID on board
  * @return 0 in case of success
  * @return 1 in case of failure
  */
uint8_t BSP_TEMPERATURE_Start(TEMPERATURE_ID_t Temperature_Id) {
  
  uint8_t retValue = 1;
  uint8_t status;
  uint32_t tkStart;
  

  while((HAL_UART_GetState(&hSrvUart) & HAL_UART_STATE_BUSY_TX ) == HAL_UART_STATE_BUSY_TX);
  
  switch (Temperature_Id) {
  case STTS751_T_0:
    strcpy((char *)SrvUartTxBuffer, "STTS751 (Temperature): ");
    break;
  }
  HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
  
  if ( BSP_TEMPERATURE_Init( Temperature_Id, &TEMPERATURE_handle[Temperature_Id] ) == COMPONENT_OK ) {


    strcpy((char *)SrvUartTxBuffer, "Initialized ");
    HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);

    if ( BSP_TEMPERATURE_Sensor_Enable( TEMPERATURE_handle[Temperature_Id] ) == COMPONENT_OK ) {
      

      strcpy((char *)SrvUartTxBuffer, "Enabled ");
      HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
      
      // Read the temperature data to clear the data ready flag
      BSP_TEMPERATURE_Get_Temp(TEMPERATURE_handle[Temperature_Id], &Temperature[Temperature_Id]);

      // Wait for temperature data available within 1s
      status = 0;
      tkStart = BSP_GetTick();
      do {
        if ( BSP_TEMPERATURE_Get_DRDY_Status( TEMPERATURE_handle[Temperature_Id], &status ) != COMPONENT_OK ){
          break;
        }
      } while ( (status != 1) &&  ((BSP_GetTick() - tkStart) < 1000) );
      
      if (status == 1) {
        BSP_TEMPERATURE_Get_Temp(TEMPERATURE_handle[Temperature_Id], &Temperature[Temperature_Id]);
      }
      else {
        

        strcpy((char *)SrvUartTxBuffer, "Error ");
        HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);

        retValue = 1;
      }
      
      retValue = 0;
    }
    else {
      
      // Temperature sensor is not enabled

      strcpy((char *)SrvUartTxBuffer, "Not Enabled ");
      HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
    }
  }
  else {
    
    // Temperature sensor is not initialized

    strcpy((char *)SrvUartTxBuffer, "Not Initialized ");
    HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
  }
  
  strcpy((char *)SrvUartTxBuffer, "\r\n");
  HAL_UART_Transmit(&hSrvUart, SrvUartTxBuffer, strlen((char *)SrvUartTxBuffer), SRV_UART_TIMEOUT_MAX);
  
  return retValue;
}
/**
  * @brief  Configures the I/Os for the IIS2DH 3-axis accelerometer sensor.
  * @param  None
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
*/
DrvStatusTypeDef IIS2DH_IO_Init( void ) {
  
  GPIO_InitTypeDef GPIO_InitStruct;
  uint8_t status;
  
  status = IIS2DH_SPI_Init();
  
  if (status == COMPONENT_OK) {
    /* Configure IIS2DH CS GPIO pin ****************************** */
    
    IIS2DH_CS_GPIO_CLK_ENABLE();
    GPIO_InitStruct.Pin = IIS2DH_CS_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_HIGH;
    HAL_GPIO_Init(IIS2DH_CS_GPIO_PORT, &GPIO_InitStruct);
    HAL_GPIO_WritePin(IIS2DH_CS_GPIO_PORT, IIS2DH_CS_PIN, GPIO_PIN_SET);
    
    /* Configure IIS2DH INT1 pin ************************************* */
    
    IIS2DH_INT1_GPIO_CLK_ENABLE();
    
    GPIO_InitStruct.Pin = IIS2DH_INT1_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(IIS2DH_INT1_GPIO_PORT, &GPIO_InitStruct);
    
    /* IIS2DH INT1 pin interrupt init */
    HAL_NVIC_SetPriority(IIS2DH_INT1_EXTI_IRQn, IIS2DH_INT1_EXTI_IRQ_PP, IIS2DH_INT1_EXTI_IRQ_SP);


  }
  
  return (DrvStatusTypeDef)status;
}


/**
  * @brief  Configures the I/Os for the STTS751 Temperature Sensor.
  * @param  None
  * @retval COMPONENT_OK in case of success
  * @retval COMPONENT_ERROR in case of failure
*/
DrvStatusTypeDef STTS751_IO_Init( void ) {
  
  GPIO_InitTypeDef GPIO_InitStruct;
  uint8_t status;
  
  status = STTS751_I2C_Init();  
  if (status == COMPONENT_OK) {
    /* Configure STTS751 EVENT pin ************************************* */
    STTS751_EVENT_GPIO_CLK_ENABLE();
    GPIO_InitStruct.Pin = STTS751_EVENT_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(STTS751_EVENT_GPIO_PORT, &GPIO_InitStruct);
    
  }
  
  return (DrvStatusTypeDef)status;
}

/**
* @brief  Writes a buffer to the sensor
* @param  handle instance handle
* @param  WriteAddr specifies the internal sensor address register to be written to
* @param  pBuffer pointer to data buffer
* @param  nBytesToWrite number of bytes to be written
* @retval 0 in case of success
* @retval 1 in case of failure
*/
uint8_t Sensor_IO_Write( void *handle, uint8_t WriteAddr, uint8_t *pBuffer, uint16_t nBytesToWrite ) {
  
	uint8_t retval = 1;
  DrvContextTypeDef *ctx = (DrvContextTypeDef *)handle;
  
  switch (ctx->who_am_i) {
    
  case IIS2DH_WHO_AM_I:
    
    /* call SPI Write data bus function */
    if ( SPIx_WriteData( &hIIS2DH_Spi, WriteAddr, pBuffer, nBytesToWrite ) ) {
      
      retval = 1;
    }
    else {
      
      retval = 0;
    }
    
    break;
    
  case STTS751_MANUFACTURER_ID_VALUE:
    
    /* call I2C Read data bus function */
    if ( I2Cx_WriteData( &hSTTS751_I2c, ctx->address, WriteAddr, pBuffer, nBytesToWrite ) ) {
      
      retval = 1;
    }
    else {
      
      retval = 0;
    }
    
    break;

  default:
    retval = 1;
  }
	
	return retval;
}

/**
* @brief  Reads a from the sensor to buffer
* @param  handle instance handle
* @param  ReadAddr specifies the internal sensor address register to be read from
* @param  pBuffer pointer to data buffer
* @param  nBytesToRead number of bytes to be read
* @retval 0 in case of success
* @retval 1 in case of failure
*/
uint8_t Sensor_IO_Read( void *handle, uint8_t ReadAddr, uint8_t *pBuffer, uint16_t nBytesToRead ) {
  
	uint8_t retval = 1;
  DrvContextTypeDef *ctx = (DrvContextTypeDef *)handle;
  
  switch (ctx->who_am_i) {
    
  case IIS2DH_WHO_AM_I:
    
    /* call SPI Read data bus function */
    if ( SPIx_ReadData( &hIIS2DH_Spi, ReadAddr, pBuffer, nBytesToRead ) ) {
      
      retval = 1;
    }
    else {
      
      retval = 0;
    }
    
    break;
    
  case STTS751_MANUFACTURER_ID_VALUE:
    
    /* call I2C Read data bus function */
    if ( I2Cx_ReadData( &hSTTS751_I2c, ctx->address, ReadAddr, pBuffer, nBytesToRead ) ) {
      
      retval = 1;
    }
    else {
      
      retval = 0;
    }
    
    break;
    
  default:
    retval = 1;
  }
	
	return retval;
}



uint16_t Get_FanSpeed(uint16_t Frequency)
{  
  return ((Frequency/2)*60);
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
