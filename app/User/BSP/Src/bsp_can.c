#include "bsp_can.h"
#include "bsp_timer.h"
#include "can.h"
#include <string.h>

#define CAN_RX_RING_SIZE 16U /* 必须为 2 的幂 */
#define CAN_RX_RING_MASK (CAN_RX_RING_SIZE - 1U)

#define CAN_REC_BACKOFF_MS 150U /* Bus-Off 后退避重试间隔 */
#define CAN_REC_VERIFY_MS  500U /* 等待硬件 128x11 隐性位恢复的超时上限 */

#define CAN_ERR_IT_MASK                                                        \
  (CAN_IT_ERROR_WARNING | CAN_IT_ERROR_PASSIVE | CAN_IT_BUSOFF | CAN_IT_ERROR)

static bsp_can_frame_t s_rx_ring[CAN_RX_RING_SIZE];
static volatile uint32_t s_rx_head = 0U;
static volatile uint32_t s_rx_tail = 0U;

static bool s_initialized = false;
static bool s_filter_strict = true;
static bsp_can_rec_state_t s_rec_state = BSP_CAN_REC_NORMAL;

static volatile bool s_isr_bus_off_flag = false;
static volatile uint32_t s_bus_off_start_us = 0U;
static uint32_t s_state_enter_ms = 0U;
static uint32_t s_reinit_start_us = 0U;

static volatile uint32_t s_tx_ok_cnt = 0U;
static volatile uint32_t s_tx_fail_cnt = 0U;
static volatile uint32_t s_tx_mb_full_cnt = 0U;
static volatile uint32_t s_rx_ok_cnt = 0U;
static volatile uint32_t s_rx_drop_cnt = 0U;
static volatile uint32_t s_err_irq_cnt = 0U;
static volatile uint32_t s_bus_off_cnt = 0U;
static volatile uint32_t s_rec_ok_cnt = 0U;
static volatile uint32_t s_rec_retry_cnt = 0U;
static volatile uint32_t s_last_down_ms = 0U;
static volatile uint32_t s_last_clear_us = 0U;

static bool apply_rx_filter(bool strict)
{
  CAN_FilterTypeDef flt;
  memset(&flt, 0, sizeof(flt));

  flt.FilterBank = 0U;
  flt.FilterMode = CAN_FILTERMODE_IDMASK;
  flt.FilterScale = CAN_FILTERSCALE_32BIT;
  flt.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  flt.FilterActivation = ENABLE;
  flt.SlaveStartFilterBank = 14U;

  if (strict)
  {
    /*
     * 32 位掩码模式位映射（RM0090 32.7.4）：
     *   FilterIdHigh = STID[10:0] << 5
     *   FilterIdLow  = EXID[12:0] << 3 | IDE(bit2) | RTR(bit1) | 0
     * 仅放行标准数据帧（IDE=0, RTR=0）且 ID 落在 0x200~0x20F（mask=0x7F0）。
     */
    flt.FilterIdHigh = (uint32_t)(BSP_CAN_RX_FILTER_ID << 5U);
    flt.FilterIdLow = 0x0000U;
    flt.FilterMaskIdHigh = (uint32_t)(BSP_CAN_RX_FILTER_MASK << 5U);
    flt.FilterMaskIdLow = 0x0006U; /* 强制匹配 IDE=0(标准帧) 与 RTR=0(数据帧) */
  }
  else
  {
    /* 调试用通配模式：放行所有标准/扩展帧 */
    flt.FilterIdHigh = 0x0000U;
    flt.FilterIdLow = 0x0000U;
    flt.FilterMaskIdHigh = 0x0000U;
    flt.FilterMaskIdLow = 0x0000U;
  }

  if (HAL_CAN_ConfigFilter(&hcan1, &flt) != HAL_OK)
  {
    return false;
  }
  s_filter_strict = strict;
  return true;
}

bool bsp_can_init(void)
{
  s_rx_head = 0U;
  s_rx_tail = 0U;
  s_rec_state = BSP_CAN_REC_NORMAL;
  s_isr_bus_off_flag = false;

  if (!apply_rx_filter(true))
  {
    return false;
  }
  if (HAL_CAN_Start(&hcan1) != HAL_OK)
  {
    return false;
  }
  if (HAL_CAN_ActivateNotification(
          &hcan1, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_ERR_IT_MASK) != HAL_OK)
  {
    return false;
  }

  s_initialized = true;
  return true;
}

bool bsp_can_set_filter_strict(bool strict)
{
  if (!s_initialized)
  {
    return false;
  }
  return apply_rx_filter(strict);
}

bool bsp_can_send_std(uint32_t std_id, const uint8_t *data, uint8_t dlc)
{
  if (!s_initialized || dlc > 8U || (dlc > 0U && data == NULL))
  {
    s_tx_fail_cnt++;
    return false;
  }

  if (bsp_can_is_bus_off())
  {
    s_tx_fail_cnt++;
    return false;
  }

  if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U)
  {
    s_tx_mb_full_cnt++;
    s_tx_fail_cnt++;
    return false;
  }

  CAN_TxHeaderTypeDef hdr;
  memset(&hdr, 0, sizeof(hdr));
  hdr.StdId = std_id & 0x7FFUL;
  hdr.ExtId = 0U;
  hdr.IDE = CAN_ID_STD;
  hdr.RTR = CAN_RTR_DATA;
  hdr.DLC = dlc;
  hdr.TransmitGlobalTime = DISABLE;

  uint8_t buf[8] = {0};
  if (dlc > 0U)
  {
    memcpy(buf, data, dlc);
  }

  uint32_t mailbox = 0U;
  if (HAL_CAN_AddTxMessage(&hcan1, &hdr, buf, &mailbox) != HAL_OK)
  {
    s_tx_fail_cnt++;
    return false;
  }

  s_tx_ok_cnt++;
  return true;
}

bool bsp_can_pop_rx(bsp_can_frame_t *out)
{
  if (out == NULL)
  {
    return false;
  }

  uint32_t tail = s_rx_tail;
  uint32_t head = s_rx_head;
  if (tail == head)
  {
    return false;
  }

  *out = s_rx_ring[tail & CAN_RX_RING_MASK];
  __DMB();
  s_rx_tail = tail + 1U;
  return true;
}

bool bsp_can_is_bus_off(void)
{
  if (!s_initialized)
  {
    return true;
  }
  if (s_rec_state != BSP_CAN_REC_NORMAL || s_isr_bus_off_flag)
  {
    return true;
  }
  return ((CAN1->ESR & CAN_ESR_BOFF) != 0UL);
}

bsp_can_event_t bsp_can_poll_recovery(void)
{
  if (!s_initialized)
  {
    return BSP_CAN_EVT_NONE;
  }

  uint32_t esr = CAN1->ESR;
  uint32_t now_ms = HAL_GetTick();

  switch (s_rec_state)
  {
    case BSP_CAN_REC_NORMAL:
      if (s_isr_bus_off_flag || ((esr & CAN_ESR_BOFF) != 0UL))
      {
        if (!s_isr_bus_off_flag)
        {
          s_bus_off_start_us = bsp_timer_get_us();
          s_bus_off_cnt++;
          (void)HAL_CAN_DeactivateNotification(&hcan1, CAN_ERR_IT_MASK);
        }
        s_isr_bus_off_flag = false;
        s_rec_state = BSP_CAN_REC_WAIT_BACKOFF;
        s_state_enter_ms = now_ms;
        return BSP_CAN_EVT_BUS_OFF;
      }
      break;

    case BSP_CAN_REC_WAIT_BACKOFF:
      if ((now_ms - s_state_enter_ms) >= CAN_REC_BACKOFF_MS)
      {
        /*
         * 显式软件 Bus-Off 恢复（ABOM=DISABLE）：
         *   Stop(进入 Init 模式清空挂起邮箱) -> Init -> 恢复过滤器 -> Start(退出 Init 模式)
         * 退出 Init 模式后，bxCAN 硬件开始监听 128 x 11 个连续隐性位（500 kbps 下约 2.82 ms）
         */
        (void)HAL_CAN_Stop(&hcan1);
        (void)HAL_CAN_Init(&hcan1);
        (void)apply_rx_filter(s_filter_strict);
        s_reinit_start_us = bsp_timer_get_us();
        (void)HAL_CAN_Start(&hcan1);
        (void)HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

        s_rec_state = BSP_CAN_REC_VERIFYING;
        s_state_enter_ms = now_ms;
      }
      break;

    case BSP_CAN_REC_VERIFYING:
      if ((esr & CAN_ESR_BOFF) == 0UL)
      {
        uint32_t now_us = bsp_timer_get_us();
        s_last_clear_us = now_us - s_reinit_start_us;
        s_last_down_ms = (now_us - s_bus_off_start_us) / 1000UL;
        s_rec_ok_cnt++;
        s_rec_state = BSP_CAN_REC_NORMAL;
        s_isr_bus_off_flag = false;
        (void)HAL_CAN_ActivateNotification(&hcan1, CAN_ERR_IT_MASK);
        return BSP_CAN_EVT_RECOVERED;
      }
      if ((now_ms - s_state_enter_ms) >= CAN_REC_VERIFY_MS)
      {
        /* 物理短路尚未解除，继续非阻塞退避重试，绝不卡死任务 */
        s_rec_retry_cnt++;
        s_rec_state = BSP_CAN_REC_WAIT_BACKOFF;
        s_state_enter_ms = now_ms;
      }
      break;

    default:
      s_rec_state = BSP_CAN_REC_NORMAL;
      break;
  }

  return BSP_CAN_EVT_NONE;
}

void bsp_can_get_stats(bsp_can_stats_t *out)
{
  if (out == NULL)
  {
    return;
  }
  memset(out, 0, sizeof(*out));

  uint32_t esr = CAN1->ESR;
  out->initialized = s_initialized;
  out->filter_strict = s_filter_strict;
  out->rec_state = s_rec_state;
  out->esr_raw = esr;
  out->tec = (uint8_t)((esr & CAN_ESR_TEC_Msk) >> CAN_ESR_TEC_Pos);
  out->rec = (uint8_t)((esr & CAN_ESR_REC_Msk) >> CAN_ESR_REC_Pos);
  out->lec = (uint8_t)((esr & CAN_ESR_LEC_Msk) >> CAN_ESR_LEC_Pos);
  out->ewgf = ((esr & CAN_ESR_EWGF) != 0UL);
  out->epvf = ((esr & CAN_ESR_EPVF) != 0UL);
  out->boff = ((esr & CAN_ESR_BOFF) != 0UL);

  out->tx_ok_cnt = s_tx_ok_cnt;
  out->tx_fail_cnt = s_tx_fail_cnt;
  out->tx_mb_full_cnt = s_tx_mb_full_cnt;
  out->rx_ok_cnt = s_rx_ok_cnt;
  out->rx_drop_cnt = s_rx_drop_cnt;
  out->err_irq_cnt = s_err_irq_cnt;
  out->bus_off_cnt = s_bus_off_cnt;
  out->rec_ok_cnt = s_rec_ok_cnt;
  out->rec_retry_cnt = s_rec_retry_cnt;
  out->last_down_ms = s_last_down_ms;
  out->last_clear_us = s_last_clear_us;
}

const char *bsp_can_lec_str(uint8_t lec)
{
  switch (lec & 0x07U)
  {
    case 0U: return "NONE";
    case 1U: return "STUFF";
    case 2U: return "FORM";
    case 3U: return "ACK";
    case 4U: return "BIT_REC";
    case 5U: return "BIT_DOM";
    case 6U: return "CRC";
    default: return "SW";
  }
}

const char *bsp_can_rec_state_str(bsp_can_rec_state_t state)
{
  switch (state)
  {
    case BSP_CAN_REC_NORMAL:       return "NORMAL";
    case BSP_CAN_REC_WAIT_BACKOFF: return "BACKOFF";
    case BSP_CAN_REC_VERIFYING:    return "VERIFY";
    default:                       return "UNKNOWN";
  }
}

/* ==================== HAL CAN 中断回调 ==================== */

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  if (hcan->Instance != CAN1)
  {
    return;
  }

  CAN_RxHeaderTypeDef hdr;
  uint8_t data[8];

  while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U)
  {
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &hdr, data) != HAL_OK)
    {
      break;
    }

    uint32_t head = s_rx_head;
    if ((head - s_rx_tail) >= CAN_RX_RING_SIZE)
    {
      s_rx_drop_cnt++;
      continue;
    }

    bsp_can_frame_t *slot = &s_rx_ring[head & CAN_RX_RING_MASK];
    slot->std_id = (hdr.IDE == CAN_ID_STD) ? hdr.StdId : hdr.ExtId;
    slot->dlc = (hdr.DLC <= 8U) ? (uint8_t)hdr.DLC : 8U;
    memcpy(slot->data, data, slot->dlc);
    slot->rx_tick_ms = HAL_GetTick();
    __DMB();
    s_rx_head = head + 1U;
    s_rx_ok_cnt++;
  }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
  if (hcan->Instance != CAN1)
  {
    return;
  }

  s_err_irq_cnt++;

  if ((CAN1->ESR & CAN_ESR_BOFF) != 0UL)
  {
    if (!s_isr_bus_off_flag && s_rec_state == BSP_CAN_REC_NORMAL)
    {
      s_isr_bus_off_flag = true;
      s_bus_off_start_us = bsp_timer_get_us();
      s_bus_off_cnt++;
    }
    /*
     * 关键防风暴处理：Bus-Off 期间 BOFF 位持续为 1，若不关闭错误中断，
     * CAN1_SCE_IRQHandler 会高频重入饿死低优任务。待软件恢复后再重新使能。
     */
    (void)HAL_CAN_DeactivateNotification(hcan, CAN_ERR_IT_MASK);
  }
}
