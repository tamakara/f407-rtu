#include "app_modbus_rtu.h"
#include "bsp_rs485.h"
#include "modbus_core.h"
#include "modbus_rtu_crc.h"
#include <string.h>

static TaskHandle_t s_task_rtu = NULL;
static volatile uint32_t s_rx_valid_frames = 0U;
static volatile uint32_t s_tx_rsp_frames = 0U;
static volatile uint32_t s_ex_frames = 0U;
static volatile uint32_t s_err_crc = 0U;
static volatile uint32_t s_err_short = 0U;
static volatile uint32_t s_other_addr = 0U;

/* TIM4 3.5T 溢出 ISR 回调：瞬间唤醒 task_rtu（绝不误用 RUNNING 判断防丢通知） */
static void rtu_rx_isr_notify(void)
{
  if (s_task_rtu == NULL ||
      xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED)
  {
    return;
  }

  BaseType_t higher_prio_woken = pdFALSE;
  vTaskNotifyGiveFromISR(s_task_rtu, &higher_prio_woken);
  portYIELD_FROM_ISR(higher_prio_woken);
}

static void task_rtu_entry(void *arg)
{
  (void)arg;
  static uint8_t rx_buf[BSP_RS485_MAX_FRAME_LEN];
  static uint8_t tx_buf[BSP_RS485_MAX_FRAME_LEN];

  for (;;)
  {
    /* 阻塞等待 TIM4 3.5T 切帧完成唤醒 */
    (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100U));

    size_t rx_len = 0U;
    if (!bsp_rs485_take_frame(rx_buf, sizeof(rx_buf), &rx_len))
    {
      continue;
    }

    /* 1. 最小帧长检查：[Addr(1)] + [FC(1)] + [CRC(2)] = 4 B */
    if (rx_len < 4U)
    {
      s_err_short++;
      continue;
    }

    /* 2. 查表法 CRC-16 校验（Modbus RTU 线上低字节在前） */
    uint16_t rx_crc = (uint16_t)rx_buf[rx_len - 2U] |
                      ((uint16_t)rx_buf[rx_len - 1U] << 8U);
    uint16_t calc_crc = modbus_rtu_crc16(rx_buf, rx_len - 2U);
    if (rx_crc != calc_crc)
    {
      s_err_crc++;
      continue; /* 协议规定：CRC 错直接静默丢弃，不回异常帧 */
    }

    /* 3. 从站地址过滤（仅响应本机地址 0x01 或广播 0x00） */
    uint8_t addr = rx_buf[0];
    if (addr != APP_MODBUS_RTU_SLAVE_ADDR && addr != 0U)
    {
      s_other_addr++;
      continue;
    }

    s_rx_valid_frames++;

    /* 4. 零修改复用纯 C modbus_core（与 Modbus TCP 共享 s_mb_mutex 寄存器表） */
    size_t pdu_req_len = rx_len - 3U; /* 去掉 1B Addr 和 2B CRC */
    size_t pdu_rsp_len = modbus_core_handle_pdu(
        &rx_buf[1], pdu_req_len, &tx_buf[1], MB_MAX_PDU_LEN);

    /* 广播帧（addr == 0）只执行不回包 */
    if (addr == 0U || pdu_rsp_len == 0U || (pdu_rsp_len + 3U) > sizeof(tx_buf))
    {
      continue;
    }

    /* 5. 封装 RTU 帧：[Addr] + [PDU] + [CRC_Lo, CRC_Hi] 并通过 RS485 发送 */
    tx_buf[0] = APP_MODBUS_RTU_SLAVE_ADDR;
    uint16_t tx_crc = modbus_rtu_crc16(tx_buf, 1U + pdu_rsp_len);
    tx_buf[1U + pdu_rsp_len] = (uint8_t)(tx_crc & 0xFFU);
    tx_buf[2U + pdu_rsp_len] = (uint8_t)((tx_crc >> 8U) & 0xFFU);

    if ((tx_buf[1] & 0x80U) != 0U)
    {
      s_ex_frames++;
    }

    if (bsp_rs485_send(tx_buf, 3U + pdu_rsp_len))
    {
      s_tx_rsp_frames++;
    }
  }
}

TaskHandle_t app_modbus_rtu_start(void)
{
  bsp_rs485_init();
  bsp_rs485_set_rx_notify_cb(rtu_rx_isr_notify);

  (void)xTaskCreate(
      task_rtu_entry,
      "task_rtu",
      APP_MODBUS_RTU_STACK_W,
      NULL,
      APP_MODBUS_RTU_PRIO,
      &s_task_rtu);
  return s_task_rtu;
}

void app_modbus_rtu_get_stats(app_modbus_rtu_stats_t *out)
{
  if (out == NULL)
  {
    return;
  }
  out->slave_addr = APP_MODBUS_RTU_SLAVE_ADDR;
  out->rx_valid_frames = s_rx_valid_frames;
  out->tx_rsp_frames = s_tx_rsp_frames;
  out->ex_frames = s_ex_frames;
  out->err_crc = s_err_crc;
  out->err_short = s_err_short;
  out->other_addr = s_other_addr;
}
