/**
  ******************************************************************************
  * @file           : mx_spi3.c
  * @brief          : SPI3 Peripheral initialization
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the mx_stm32c5xx_hal_drivers_license.md file
  * in the same directory as the generated code.
  * If no mx_stm32c5xx_hal_drivers_license.md file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "mx_spi3.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* Private functions prototype------------------------------------------------*/
/* Exported variables by reference--------------------------------------------*/
static hal_spi_handle_t hSPI3;

/******************************************************************************/
/* Exported functions for SPI in HAL layer */
/******************************************************************************/
hal_spi_handle_t *mx_spi3_init(void)
{
  hal_spi_config_t spi_config;

  if (HAL_SPI_Init(&hSPI3, HAL_SPI3) != HAL_OK)
  {
    return NULL;
  }

  HAL_RCC_SPI3_EnableClock();

  if (HAL_RCC_SPI3_SetKernelClkSource(HAL_RCC_SPI3_CLK_SRC_PCLK1) != HAL_OK)
  {
    return NULL;
  }

  spi_config.mode = HAL_SPI_MODE_MASTER;
  spi_config.direction = HAL_SPI_DIRECTION_FULL_DUPLEX;
  spi_config.data_width = HAL_SPI_DATA_WIDTH_16_BIT;
  spi_config.clock_polarity = HAL_SPI_CLOCK_POLARITY_LOW;
  spi_config.clock_phase = HAL_SPI_CLOCK_PHASE_2_EDGE;
  spi_config.baud_rate_prescaler = HAL_SPI_BAUD_RATE_PRESCALER_32;
  spi_config.first_bit = HAL_SPI_MSB_FIRST;
  spi_config.nss_pin_management = HAL_SPI_NSS_PIN_MGMT_INTERNAL;

  if (HAL_SPI_SetConfig(&hSPI3, &spi_config) != HAL_OK)
  {
    return NULL;
  }

  /* AS5047P 使用 SPI 模式 1、软件片选。首测只配置总线。 */
  HAL_RCC_GPIOB_EnableClock();
  hal_gpio_config_t gpio = {
    .mode = HAL_GPIO_MODE_ALTERNATE,
    .output_type = HAL_GPIO_OUTPUT_PUSHPULL,
    .pull = HAL_GPIO_PULL_NO,
    .speed = HAL_GPIO_SPEED_FREQ_HIGH,
  };
  gpio.alternate = ENC_A_SCK_AF;
  if (HAL_GPIO_Init(ENC_A_SCK_PORT, ENC_A_SCK_PIN, &gpio) != HAL_OK)
  {
    return NULL;
  }
  gpio.alternate = ENC_A_MISO_AF;
  if (HAL_GPIO_Init(ENC_A_MISO_PORT, ENC_A_MISO_PIN, &gpio) != HAL_OK)
  {
    return NULL;
  }
  gpio.alternate = ENC_A_MOSI_AF;
  if (HAL_GPIO_Init(ENC_A_MOSI_PORT, ENC_A_MOSI_PIN, &gpio) != HAL_OK)
  {
    return NULL;
  }

  return &hSPI3;
}

void mx_spi3_deinit(void)
{
  /* Disable the interrupt for SPI */
  HAL_CORTEX_NVIC_DisableIRQ(SPI3_IRQn);

  (void)HAL_SPI_DeInit(&hSPI3);

  HAL_RCC_SPI3_Reset();

  HAL_RCC_SPI3_DisableClock();

  HAL_GPIO_DeInit(ENC_A_SCK_PORT, ENC_A_SCK_PIN | ENC_A_MISO_PIN | ENC_A_MOSI_PIN);
}

hal_spi_handle_t *mx_spi3_gethandle(void)
{
  return &hSPI3;
}

/******************************************************************************/
/*                           SPI3 global interrupt                            */
/******************************************************************************/
void SPI3_IRQHandler(void)
{
  HAL_SPI_IRQHandler(&hSPI3);
}
