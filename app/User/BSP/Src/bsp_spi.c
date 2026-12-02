#include "bsp_spi.h"
#include "main.h"
#include "spi.h"

#define BSP_SPI_TIMEOUT_MS 100U

void bsp_spi_init(void)
{
  /* 确保共线器件 NRF24L01 与 SPI Flash 片选均处于高电平失能态，防总线串扰 */
  HAL_GPIO_WritePin(NRF_CS_GPIO_Port, NRF_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_SET);
}

void bsp_spi_flash_cs(bool active)
{
  HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, active ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

bool bsp_spi_tx(const uint8_t *tx, uint16_t len)
{
  if (tx == NULL || len == 0U)
  {
    return false;
  }
  return (HAL_SPI_Transmit(&hspi1, (uint8_t *)tx, len, BSP_SPI_TIMEOUT_MS) == HAL_OK);
}

bool bsp_spi_rx(uint8_t *rx, uint16_t len)
{
  if (rx == NULL || len == 0U)
  {
    return false;
  }
  return (HAL_SPI_Receive(&hspi1, rx, len, BSP_SPI_TIMEOUT_MS) == HAL_OK);
}

uint32_t bsp_spi_get_tick_ms(void)
{
  return HAL_GetTick();
}
