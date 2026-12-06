#include "bsp_rs485.h"
#include "bsp_timer.h"
#include "main.h"
#include "tim.h"
#include "usart.h"
#include <string.h>

static uint8_t s_rx_isr_buf[BSP_RS485_MAX_FRAME_LEN];
static volatile uint16_t s_rx_isr_len = 0U;
static volatile bool s_rx_isr_ovf = false;

static uint8_t s_rx_ready_buf[BSP_RS485_MAX_FRAME_LEN];
static volatile uint16_t s_rx_ready_len = 0U;
static volatile bool s_rx_frame_ready = false;

static uint8_t s_tx_buf[BSP_RS485_MAX_FRAME_LEN];
static volatile uint16_t s_tx_len = 0U;
static volatile uint16_t s_tx_pos = 0U;
static volatile bool s_tx_busy = false;

static bool s_initialized = false;
static bsp_rs485_rx_cb_t s_rx_notify_cb = NULL;

static volatile uint32_t s_rx_frames = 0U;
static volatile uint32_t s_tx_frames = 0U;
static volatile uint32_t s_rx_bytes = 0U;
static volatile uint32_t s_tx_bytes = 0U;
static volatile uint32_t s_rx_ovf_err = 0U;
static volatile uint32_t s_rx_hw_err = 0U;
static volatile uint32_t s_rx_busy_drop = 0U;

static inline void rs485_set_de_tx(void)
{
  HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_SET);
}

static inline void rs485_set_de_rx(void)
{
  HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_RESET);
}

static inline void rs485_t35_restart(void)
{
  TIM4->CR1 &= ~TIM_CR1_CEN;
  TIM4->CNT = 0U;
  TIM4->SR = (uint32_t)(~TIM_SR_UIF);
  TIM4->DIER |= TIM_DIER_UIE;
  TIM4->CR1 |= TIM_CR1_CEN;
}

static inline void rs485_t35_stop(void)
{
  TIM4->CR1 &= ~TIM_CR1_CEN;
  TIM4->DIER &= ~TIM_DIER_UIE;
  TIM4->SR = (uint32_t)(~TIM_SR_UIF);
}

void bsp_rs485_init(void)
{
  rs485_t35_stop();
  rs485_set_de_rx();

  s_rx_isr_len = 0U;
  s_rx_isr_ovf = false;
  s_rx_ready_len = 0U;
  s_rx_frame_ready = false;
  s_tx_len = 0U;
  s_tx_pos = 0U;
  s_tx_busy = false;

  /* 清除残留状态标志并仅使能 RXNE 接收中断 */
  USART3->CR1 &= ~(USART_CR1_TXEIE | USART_CR1_TCIE | USART_CR1_RXNEIE);
  (void)USART3->SR;
  (void)USART3->DR;
  USART3->SR = (uint32_t)(~USART_SR_TC);
  USART3->CR1 |= USART_CR1_RXNEIE;

  s_initialized = true;
}

void bsp_rs485_set_rx_notify_cb(bsp_rs485_rx_cb_t cb)
{
  s_rx_notify_cb = cb;
}

bool bsp_rs485_send(const uint8_t *data, size_t len)
{
  if (!s_initialized || data == NULL || len == 0U || len > BSP_RS485_MAX_FRAME_LEN)
  {
    return false;
  }

  /* 等待前一次发送完成（极短，最长 256B @ 115200 ≈ 22ms） */
  uint32_t t0 = HAL_GetTick();
  while (s_tx_busy)
  {
    if ((HAL_GetTick() - t0) > 50U)
    {
      return false;
    }
  }

  memcpy(s_tx_buf, data, len);
  s_tx_len = (uint16_t)len;
  s_tx_pos = 0U;
  s_tx_busy = true;

  /* 半双工发送前关闭 RXNE 防止收到自身回波/切换毛刺，同时停止 3.5T 定时 */
  USART3->CR1 &= ~USART_CR1_RXNEIE;
  rs485_t35_stop();
  s_rx_isr_len = 0U;
  s_rx_isr_ovf = false;

  /* 1. 拉高 PG8(DE) 切至发送态，留足 2 us 给 SP3485 驱动级建立 */
  rs485_set_de_tx();
  uint32_t us0 = bsp_timer_get_us();
  while ((bsp_timer_get_us() - us0) < 2U)
  {
    /* SP3485 tZH/tZL 典型 <= 120 ns，2 us 留 16x 裕量 */
  }

  /* 2. 清 TC 并开启 TXE 中断，由 ISR 逐字节喂入 DR，末字节转 TC 中断降 DE */
  USART3->SR = (uint32_t)(~USART_SR_TC);
  USART3->CR1 |= USART_CR1_TXEIE;
  return true;
}

bool bsp_rs485_take_frame(uint8_t *out, size_t max_len, size_t *out_len)
{
  if (out == NULL || out_len == NULL || !s_rx_frame_ready)
  {
    return false;
  }

  size_t len = (size_t)s_rx_ready_len;
  if (len > max_len)
  {
    s_rx_frame_ready = false;
    return false;
  }

  memcpy(out, s_rx_ready_buf, len);
  __DMB();
  s_rx_frame_ready = false;
  *out_len = len;
  return true;
}

void bsp_rs485_get_stats(bsp_rs485_stats_t *out)
{
  if (out == NULL)
  {
    return;
  }
  out->initialized = s_initialized;
  out->tx_busy = s_tx_busy;
  out->rx_frames = s_rx_frames;
  out->tx_frames = s_tx_frames;
  out->rx_bytes = s_rx_bytes;
  out->tx_bytes = s_tx_bytes;
  out->rx_ovf_err = s_rx_ovf_err;
  out->rx_hw_err = s_rx_hw_err;
  out->rx_busy_drop = s_rx_busy_drop;
}

/* ==================== USART3 & TIM4 中断处理 ==================== */

void bsp_rs485_uart_irq_handler(void)
{
  uint32_t sr = USART3->SR;
  uint32_t cr1 = USART3->CR1;

  /* 1. 硬件线路错误（ORE/NE/FE/PE）：STM32F4 读 SR 再读 DR 清除标志 */
  if ((sr & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) != 0UL)
  {
    s_rx_hw_err++;
    volatile uint32_t dummy = USART3->DR;
    (void)dummy;
    if ((sr & USART_SR_RXNE) == 0UL)
    {
      return;
    }
  }

  /* 2. 接收字节（RXNE）：收 1 字节并立刻重置 TIM4 的 1.75 ms (3.5T) 倒计时 */
  if (((sr & USART_SR_RXNE) != 0UL) && ((cr1 & USART_CR1_RXNEIE) != 0UL))
  {
    uint8_t byte = (uint8_t)(USART3->DR & 0xFFUL);
    s_rx_bytes++;

    if (!s_tx_busy)
    {
      if (s_rx_isr_len < BSP_RS485_MAX_FRAME_LEN)
      {
        s_rx_isr_buf[s_rx_isr_len++] = byte;
      }
      else
      {
        s_rx_isr_ovf = true;
      }
      rs485_t35_restart();
    }
  }

  /* 3. 发送数据寄存器空（TXE）：装填下一字节，末字节装填后切至 TC 中断 */
  if (((sr & USART_SR_TXE) != 0UL) && ((cr1 & USART_CR1_TXEIE) != 0UL))
  {
    if (s_tx_pos < s_tx_len)
    {
      USART3->DR = s_tx_buf[s_tx_pos++];
      s_tx_bytes++;
    }
    if (s_tx_pos >= s_tx_len)
    {
      /*
       * 关键工业细节：此时最后一字节刚进入 TDR，尚未从移位寄存器发完！
       * 绝不能在此拉低 DE，必须关 TXEIE、开 TCIE 等待停止位彻底离口！
       */
      USART3->CR1 &= ~USART_CR1_TXEIE;
      USART3->CR1 |= USART_CR1_TCIE;
    }
  }

  /* 4. 发送彻底完成（TC）：末字节停止位已物理发完，立刻拉低 PG8(DE) 切回接收 */
  if (((sr & USART_SR_TC) != 0UL) && ((cr1 & USART_CR1_TCIE) != 0UL))
  {
    USART3->CR1 &= ~USART_CR1_TCIE;
    USART3->SR = (uint32_t)(~USART_SR_TC);

    rs485_set_de_rx();

    /* 清掉发送期间可能锁存的 RXNE/ORE，无缝恢复接收监听 */
    (void)USART3->SR;
    (void)USART3->DR;
    USART3->CR1 |= USART_CR1_RXNEIE;

    s_tx_busy = false;
    s_tx_frames++;
  }
}

void bsp_rs485_tim_irq_handler(void)
{
  /* TIM4 溢出：已连续静默 1750 us (3.5T)，判定一整帧 Modbus RTU 收齐！ */
  rs485_t35_stop();

  uint16_t len = s_rx_isr_len;
  bool ovf = s_rx_isr_ovf;
  s_rx_isr_len = 0U;
  s_rx_isr_ovf = false;

  if (ovf)
  {
    s_rx_ovf_err++;
    return;
  }
  if (len == 0U)
  {
    return;
  }

  if (s_rx_frame_ready)
  {
    /* 上一帧尚未被任务取走，避免覆盖造成数据撕裂 */
    s_rx_busy_drop++;
    return;
  }

  memcpy(s_rx_ready_buf, s_rx_isr_buf, len);
  s_rx_ready_len = len;
  __DMB();
  s_rx_frame_ready = true;
  s_rx_frames++;

  if (s_rx_notify_cb != NULL)
  {
    s_rx_notify_cb();
  }
}
