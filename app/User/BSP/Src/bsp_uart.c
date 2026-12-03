#include "bsp_uart.h"
#include "lwrb.h"
#include "usart.h"
#include <stdarg.h>
#include <stdio.h>

#define BSP_UART_DMA_RX_SIZE 128U
#define BSP_UART_RX_RB_SIZE 256U
#define BSP_UART_TX_RB_SIZE 1024U
#define BSP_UART_PRINTF_BUF_SIZE 256U

static uint8_t s_dma_rx_buf[BSP_UART_DMA_RX_SIZE];
static uint8_t s_rx_rb_mem[BSP_UART_RX_RB_SIZE];
static uint8_t s_tx_rb_mem[BSP_UART_TX_RB_SIZE];

static lwrb_t s_rx_rb;
static lwrb_t s_tx_rb;

static volatile uint16_t s_rx_old_pos = 0U;
static volatile size_t s_dma_tx_len = 0U; /* > 0 同时表示 DMA TX 正在发送中 */
static volatile uint32_t s_rx_drop_cnt = 0U;
static volatile uint32_t s_tx_drop_cnt = 0U;
static bsp_uart_hook_fn_t s_tx_lock_fn = NULL;
static bsp_uart_hook_fn_t s_tx_unlock_fn = NULL;
static bsp_uart_hook_fn_t s_rx_notify_cb = NULL;

static void uart_rx_push(const uint8_t *data, size_t len)
{
  size_t written = lwrb_write(&s_rx_rb, data, len);
  if (written < len)
  {
    s_rx_drop_cnt += (uint32_t)(len - written);
  }
}

static void uart_tx_kick(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  if (s_dma_tx_len != 0U)
  {
    __set_PRIMASK(primask);
    return;
  }

  size_t len = lwrb_get_linear_block_read_length(&s_tx_rb);
  if (len == 0U)
  {
    __set_PRIMASK(primask);
    return;
  }

  const void *ptr = lwrb_get_linear_block_read_address(&s_tx_rb);
  s_dma_tx_len = len;
  __set_PRIMASK(primask);

  /* DMA 直接指向 lwrb 内部连续可读内存，实现零拷贝发送 */
  if (HAL_UART_Transmit_DMA(&huart1, (uint8_t *)ptr, (uint16_t)len) != HAL_OK)
  {
    primask = __get_PRIMASK();
    __disable_irq();
    s_dma_tx_len = 0U;
    __set_PRIMASK(primask);
  }
}

void bsp_uart_init(void)
{
  lwrb_init(&s_rx_rb, s_rx_rb_mem, sizeof(s_rx_rb_mem));
  lwrb_init(&s_tx_rb, s_tx_rb_mem, sizeof(s_tx_rb_mem));
  s_rx_old_pos = 0U;
  s_dma_tx_len = 0U;

  (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_dma_rx_buf, sizeof(s_dma_rx_buf));
}

void bsp_uart_set_tx_lock_hooks(bsp_uart_hook_fn_t lock_fn, bsp_uart_hook_fn_t unlock_fn)
{
  s_tx_lock_fn = lock_fn;
  s_tx_unlock_fn = unlock_fn;
}

void bsp_uart_set_rx_notify_cb(bsp_uart_hook_fn_t cb)
{
  s_rx_notify_cb = cb;
}

uint32_t bsp_uart_write(const uint8_t *data, uint32_t len)
{
  if (data == NULL || len == 0U)
  {
    return 0U;
  }

  if (s_tx_lock_fn != NULL)
  {
    s_tx_lock_fn();
  }

  size_t written = lwrb_write(&s_tx_rb, data, len);
  if (written < len)
  {
    s_tx_drop_cnt += (uint32_t)(len - written);
  }
  if (written > 0U)
  {
    uart_tx_kick();
  }

  if (s_tx_unlock_fn != NULL)
  {
    s_tx_unlock_fn();
  }

  return (uint32_t)written;
}

uint32_t bsp_uart_read(uint8_t *out, uint32_t len)
{
  if (out == NULL || len == 0U)
  {
    return 0U;
  }
  return (uint32_t)lwrb_read(&s_rx_rb, out, len);
}

uint32_t bsp_uart_rx_available(void)
{
  return (uint32_t)lwrb_get_full(&s_rx_rb);
}

int bsp_uart_printf(const char *fmt, ...)
{
  if (fmt == NULL)
  {
    return 0;
  }

  char tmp[BSP_UART_PRINTF_BUF_SIZE];
  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(tmp, sizeof(tmp), fmt, args);
  va_end(args);

  if (n <= 0)
  {
    return n;
  }

  /* 防止截断时 vsnprintf 返回超长值导致越界读取栈内存 */
  uint32_t send_len = (n >= (int)sizeof(tmp)) ? (uint32_t)(sizeof(tmp) - 1U) : (uint32_t)n;
  return (int)bsp_uart_write((const uint8_t *)tmp, send_len);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart != &huart1)
  {
    return;
  }

  if (Size == s_rx_old_pos)
  {
    return;
  }

  if (Size > s_rx_old_pos)
  {
    uart_rx_push(&s_dma_rx_buf[s_rx_old_pos], (size_t)(Size - s_rx_old_pos));
  }
  else
  {
    /* DMA 循环模式绕回数组开头，分两段拷贝进接收环形缓冲区 */
    uart_rx_push(&s_dma_rx_buf[s_rx_old_pos], (size_t)(sizeof(s_dma_rx_buf) - s_rx_old_pos));
    if (Size > 0U)
    {
      uart_rx_push(&s_dma_rx_buf[0], (size_t)Size);
    }
  }

  s_rx_old_pos = (Size == sizeof(s_dma_rx_buf)) ? 0U : Size;

  if (s_rx_notify_cb != NULL)
  {
    s_rx_notify_cb();
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart != &huart1)
  {
    return;
  }

  size_t sent = s_dma_tx_len;
  if (sent > 0U)
  {
    lwrb_skip(&s_tx_rb, sent);
    s_dma_tx_len = 0U;
  }

  uart_tx_kick();
}

uint32_t bsp_uart_get_rx_drop_count(void)
{
  return s_rx_drop_cnt;
}

uint32_t bsp_uart_get_tx_drop_count(void)
{
  return s_tx_drop_cnt;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart != &huart1)
  {
    return;
  }

  __HAL_UART_CLEAR_OREFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  s_rx_old_pos = 0U;
  (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_dma_rx_buf, sizeof(s_dma_rx_buf));
}
