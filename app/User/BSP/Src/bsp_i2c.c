#include "bsp_i2c.h"
#include "i2c.h"

#define BSP_I2C_TIMEOUT_MS 50U

/* 约 5 us 粗略延时（168 MHz 主频下给 100 kHz I2C 软件恢复脉冲使用） */
static void bsp_i2c_delay_5us(void)
{
  for (volatile uint32_t i = 0U; i < 220U; i++)
  {
    __NOP();
  }
}

static uint16_t bsp_i2c_to_hal_memadd_size(bsp_i2c_memadd_size_t size)
{
  return (size == BSP_I2C_MEMADD_16BIT) ? I2C_MEMADD_SIZE_16BIT : I2C_MEMADD_SIZE_8BIT;
}

void bsp_i2c_bus_recover(void)
{
  /* 1. 临时释放硬件 I2C1 控制权 */
  (void)HAL_I2C_DeInit(&hi2c1);

  /* 2. 将 PB8 (SCL) / PB9 (SDA) 切为开漏输出，利用板载 4.7k 上拉电阻 */
  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  gpio.Mode = GPIO_MODE_OUTPUT_OD;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &gpio);

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
  bsp_i2c_delay_5us();

  /* 3. 发送 9 个 SCL 时钟脉冲，迫使卡死在输出低电平的从机吐完剩余位并释放 SDA */
  for (uint8_t i = 0U; i < 9U; i++)
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
    bsp_i2c_delay_5us();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    bsp_i2c_delay_5us();
  }

  /* 4. 手动产生一个标准 STOP 条件：SCL 高电平时，SDA 由低变高 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
  bsp_i2c_delay_5us();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
  bsp_i2c_delay_5us();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
  bsp_i2c_delay_5us();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
  bsp_i2c_delay_5us();

  /* 5. 重新初始化硬件 I2C1 外设（交回 PB8/PB9 给 AF4_I2C1） */
  MX_I2C1_Init();
}

bool bsp_i2c_is_ready(uint8_t dev_addr_7bit, uint32_t trials)
{
  /* STM32 HAL 要求将 7 位从机地址左移 1 位 */
  uint16_t addr_8bit = (uint16_t)((uint16_t)dev_addr_7bit << 1U);
  return (HAL_I2C_IsDeviceReady(&hi2c1, addr_8bit, trials, BSP_I2C_TIMEOUT_MS) == HAL_OK);
}

bool bsp_i2c_wait_ready(uint8_t dev_addr_7bit, uint32_t timeout_ms)
{
  uint32_t start = HAL_GetTick();
  while ((HAL_GetTick() - start) <= timeout_ms)
  {
    if (bsp_i2c_is_ready(dev_addr_7bit, 1U))
    {
      return true;
    }
  }
  return false;
}

bool bsp_i2c_mem_write(uint8_t dev_addr_7bit,
                       uint16_t mem_addr,
                       bsp_i2c_memadd_size_t mem_addr_size,
                       const uint8_t *data,
                       uint16_t len)
{
  if (data == NULL || len == 0U)
  {
    return false;
  }

  uint16_t addr_8bit = (uint16_t)((uint16_t)dev_addr_7bit << 1U);
  uint16_t hal_size = bsp_i2c_to_hal_memadd_size(mem_addr_size);

  HAL_StatusTypeDef ret = HAL_I2C_Mem_Write(
      &hi2c1, addr_8bit, mem_addr, hal_size, (uint8_t *)data, len, BSP_I2C_TIMEOUT_MS);
  if (ret == HAL_OK)
  {
    return true;
  }

  /* 通信异常或总线忙时尝试 9-SCL 解锁并重试一次 */
  if (ret == HAL_BUSY || (HAL_I2C_GetError(&hi2c1) & (HAL_I2C_ERROR_BERR | HAL_I2C_ERROR_ARLO)) != 0U)
  {
    bsp_i2c_bus_recover();
    ret = HAL_I2C_Mem_Write(
        &hi2c1, addr_8bit, mem_addr, hal_size, (uint8_t *)data, len, BSP_I2C_TIMEOUT_MS);
    return (ret == HAL_OK);
  }

  return false;
}

bool bsp_i2c_mem_read(uint8_t dev_addr_7bit,
                      uint16_t mem_addr,
                      bsp_i2c_memadd_size_t mem_addr_size,
                      uint8_t *data,
                      uint16_t len)
{
  if (data == NULL || len == 0U)
  {
    return false;
  }

  uint16_t addr_8bit = (uint16_t)((uint16_t)dev_addr_7bit << 1U);
  uint16_t hal_size = bsp_i2c_to_hal_memadd_size(mem_addr_size);

  HAL_StatusTypeDef ret =
      HAL_I2C_Mem_Read(&hi2c1, addr_8bit, mem_addr, hal_size, data, len, BSP_I2C_TIMEOUT_MS);
  if (ret == HAL_OK)
  {
    return true;
  }

  if (ret == HAL_BUSY || (HAL_I2C_GetError(&hi2c1) & (HAL_I2C_ERROR_BERR | HAL_I2C_ERROR_ARLO)) != 0U)
  {
    bsp_i2c_bus_recover();
    ret = HAL_I2C_Mem_Read(&hi2c1, addr_8bit, mem_addr, hal_size, data, len, BSP_I2C_TIMEOUT_MS);
    return (ret == HAL_OK);
  }

  return false;
}
