#include "app_rtos.h"
#include "FreeRTOS.h"
#include "app_cli.h"
#include "app_modbus_rtu.h"
#include "app_modbus_tcp.h"
#include "boot_meta.h"
#include "boot_meta_store.h"
#include "bsp_adc.h"
#include "bsp_can.h"
#include "modbus_reg.h"
#include "bsp_crash.h"
#include "bsp_io.h"
#include "bsp_timer.h"
#include "bsp_uart.h"
#include "bsp_wdg.h"
#include "drv_spi_flash.h"
#include "event_groups.h"
#include "fault_fsm.h"
#include "main.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include <stddef.h>
#include <string.h>

/* 五任务优先级（满分 56）：硬实时采集(32) > 安全监控/喂狗(28) > EthIf(26) > 通信/LwIP(24) > TCP/CLI同级防饿死(16) */
#define TASK_PRIO_ACQ 32U
#define TASK_PRIO_COMM 24U
#define TASK_PRIO_FSM 28U
#define TASK_PRIO_CLI 16U

/* 四任务栈深度（单位：StackType_t = 4 字节） */
#define TASK_STACK_ACQ 384U  /* 1536 B */
#define TASK_STACK_COMM 384U /* 1536 B */
#define TASK_STACK_FSM 384U  /* 1536 B */
#define TASK_STACK_CLI                                                         \
  640U /* 2560 B（CLI + vsnprintf + Flash 缓冲需要更大栈） */

#define ACQ_QUEUE_DEPTH 8U
#define ACQ_TARGET_PERIOD_US 20000U

/* 多任务健康签到事件标志（全员到齐 0x7 才喂硬件 IWDG） */
#define EVT_BIT_ACQ (1UL << 0U)
#define EVT_BIT_COMM (1UL << 1U)
#define EVT_BIT_CLI (1UL << 2U)
#define EVT_BIT_ALL (EVT_BIT_ACQ | EVT_BIT_COMM | EVT_BIT_CLI)

/* 死锁注入靶向位图 */
#define DEADLOCK_BIT_ACQ (1U << 0U)
#define DEADLOCK_BIT_COMM (1U << 1U)
#define DEADLOCK_BIT_FSM (1U << 2U)
#define DEADLOCK_BIT_CLI (1U << 3U)

/* SPI Flash 独立崩溃黑匣子扇区（4 KB，避开 0x00FF0000 的 flash test 测试扇区）
 */
#define CRASH_FLASH_ADDR 0x00FE0000UL

typedef struct
{
  uint32_t count;
  uint32_t last_dt_us;
  uint32_t min_dt_us;
  uint32_t max_dt_us;
  uint32_t max_jitter_us;
} jitter_stats_t;

typedef struct
{
  const char *name;
  TaskHandle_t *handle_ptr;
  uint32_t stack_words;
  UBaseType_t prio;
} task_meta_t;

static TaskHandle_t s_task_acq = NULL;
static TaskHandle_t s_task_comm = NULL;
static TaskHandle_t s_task_rtu = NULL;
static TaskHandle_t s_task_tcp = NULL;
static TaskHandle_t s_task_fsm = NULL;
static TaskHandle_t s_task_cli = NULL;

static QueueHandle_t s_acq_queue = NULL;
static SemaphoreHandle_t s_uart_mutex = NULL;
static SemaphoreHandle_t s_data_mutex = NULL;
static SemaphoreHandle_t s_fsm_mutex = NULL;
static SemaphoreHandle_t s_mb_mutex = NULL;
static EventGroupHandle_t s_health_eg = NULL;

static app_rtos_snapshot_t s_shared_snap;
static volatile bool s_shared_valid = false;
static volatile uint32_t s_queue_rx_cnt = 0U;
static volatile uint32_t s_queue_drop_cnt = 0U;
static volatile uint32_t s_fsm_alive_cnt = 0U;
static volatile uint32_t s_fsm_miss_cnt = 0U;
static volatile uint32_t s_wdg_feed_cnt = 0U;
static volatile EventBits_t s_fsm_last_bits = 0U;
static volatile uint32_t s_stack_ovr_cnt = 0U;
static volatile uint32_t s_malloc_fail_cnt = 0U;
static volatile uint8_t s_deadlock_mask = 0U;
static jitter_stats_t s_acq_jitter = {0U, 0U, 0xFFFFFFFFUL, 0U, 0U};

#ifndef APP_SLOT_ID
#define APP_SLOT_ID BOOT_SLOT_A
#endif
#ifndef APP_FW_VER_STR
#define APP_FW_VER_STR "v1.0-SlotA"
#endif

static fault_fsm_t s_fsm;
static bool s_fresh_crash_boot = false;
static uint32_t s_fresh_crash_pc = 0U;
static bool s_ota_confirm_done = false;
static volatile bool s_can_stream_en = true;

#define CAN_ID_TELEMETRY_ADC   0x181U /* 20 ms 周期帧：4 路采样电压 mV (4 x uint16 LE) */
#define CAN_ID_STATUS_EVENT    0x182U /* 200 ms 心跳 / 状态变化事件帧 */
#define CAN_ID_CMD_RX          0x201U /* 上位机下行控制帧 (01=瞬态 02=清除 03=持久 AA=回环) */
#define CAN_ID_CMD_ECHO        0x202U /* 下行 AA 回环应答帧 */

static const task_meta_t s_task_list[] = {
    {"task_acq", &s_task_acq, TASK_STACK_ACQ, TASK_PRIO_ACQ},
    {"task_comm", &s_task_comm, TASK_STACK_COMM, TASK_PRIO_COMM},
    {"task_rtu", &s_task_rtu, APP_MODBUS_RTU_STACK_W, APP_MODBUS_RTU_PRIO},
    {"task_tcp", &s_task_tcp, APP_MODBUS_TCP_STACK_W, APP_MODBUS_TCP_PRIO},
    {"task_fsm", &s_task_fsm, TASK_STACK_FSM, TASK_PRIO_FSM},
    {"task_cli", &s_task_cli, TASK_STACK_CLI, TASK_PRIO_CLI},
};

/* ---------- BSP 回调钩子：Mutex 串口互斥 + ISR 零拷贝任务通知 ---------- */

static void rtos_uart_tx_lock(void)
{
  if (s_uart_mutex != NULL &&
      xTaskGetSchedulerState() == taskSCHEDULER_RUNNING && __get_IPSR() == 0U)
  {
    (void)xSemaphoreTake(s_uart_mutex, pdMS_TO_TICKS(50U));
  }
}

static void rtos_uart_tx_unlock(void)
{
  if (s_uart_mutex != NULL &&
      xTaskGetSchedulerState() == taskSCHEDULER_RUNNING && __get_IPSR() == 0U)
  {
    (void)xSemaphoreGive(s_uart_mutex);
  }
}

static void rtos_adc_isr_notify(void)
{
  /* 注意: 必须判 != taskSCHEDULER_NOT_STARTED, 绝不能判 == taskSCHEDULER_RUNNING!
   * 当 LwIP/EventGroup/heap_4 短暂调用 vTaskSuspendAll() 时, 返回值为 taskSCHEDULER_SUSPENDED;
   * FreeRTOS FromISR 原生支持挂起态投递(入 xPendingReadyList, ResumeAll 瞬间唤醒),
   * 若误判 == RUNNING 会直接丢掉该次 20ms DMA 通知导致 OVR+1 和 40ms 周期毛刺! */
  if (s_task_acq != NULL &&
      xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
  {
    BaseType_t higher_woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_task_acq, &higher_woken);
    portYIELD_FROM_ISR(higher_woken);
  }
}

static void rtos_uart_rx_isr_notify(void)
{
  if (s_task_cli != NULL &&
      xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
  {
    BaseType_t higher_woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_task_cli, &higher_woken);
    portYIELD_FROM_ISR(higher_woken);
  }
}

/* ---------- 状态机线程安全加锁辅助 ---------- */

static bool fsm_lock(void)
{
  if (s_fsm_mutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
  {
    return (xSemaphoreTake(s_fsm_mutex, pdMS_TO_TICKS(50U)) == pdPASS);
  }
  return true;
}

static void fsm_unlock(void)
{
  if (s_fsm_mutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
  {
    (void)xSemaphoreGive(s_fsm_mutex);
  }
}

/* ---------- 共享 Modbus 寄存器表 Mutex 锁与保持寄存器写回调 ---------- */

static void rtos_mb_reg_lock(void)
{
  if (s_mb_mutex != NULL &&
      xTaskGetSchedulerState() == taskSCHEDULER_RUNNING && __get_IPSR() == 0U)
  {
    (void)xSemaphoreTake(s_mb_mutex, pdMS_TO_TICKS(50U));
  }
}

static void rtos_mb_reg_unlock(void)
{
  if (s_mb_mutex != NULL &&
      xTaskGetSchedulerState() == taskSCHEDULER_RUNNING && __get_IPSR() == 0U)
  {
    (void)xSemaphoreGive(s_mb_mutex);
  }
}

static bool rtos_mb_holding_write_cb(uint16_t addr, uint16_t *io_val)
{
  uint16_t val = *io_val;

  switch (addr)
  {
  case MB_HR_IIR_ALPHA_X1000:
    if ((val < 1U) || (val > 1000U))
    {
      return false;
    }
    return app_adc_set_alpha((float)val / 1000.0f);

  case MB_HR_CTRL_CMD:
    if (val == MB_CTRL_CMD_NONE)
    {
      return true;
    }
    if (val == MB_CTRL_CMD_INJECT_TRANSIENT)
    {
      app_rtos_fault_inject_transient();
      *io_val = 0U; /* 命令执行后自动清零 */
      return true;
    }
    if (val == MB_CTRL_CMD_INJECT_PERMANENT)
    {
      app_rtos_fault_inject_permanent();
      *io_val = 0U;
      return true;
    }
    if (val == MB_CTRL_CMD_CLEAR_FAULT)
    {
      app_rtos_fault_clear();
      *io_val = 0U;
      return true;
    }
    return false;

  case MB_HR_ALARM_THRESH_MV:
    return (val <= 3300U);

  default:
    /* MB_HR_SCRATCH_0..4 通用可读写测试寄存器 */
    return (addr < MB_HOLDING_REG_COUNT);
  }
}

/* ---------- 四个核心业务任务 ---------- */

static void task_acq_entry(void *arg)
{
  (void)arg;
  uint32_t prev_us = 0U;
  bool has_prev = false;
  uint32_t seq = 0U;

  for (;;)
  {
    if ((s_deadlock_mask & DEADLOCK_BIT_ACQ) != 0U)
    {
      for (;;)
      {
        /* 故意制造死循环，验证 IWDG 2 秒内强制复位 */
      }
    }

    /* 阻塞等待 ADC1 DMA 每 20 ms 的 HT/TC 中断通知 */
    (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100U));

    if (!app_adc_poll())
    {
      continue;
    }

    /* 使用 TIM2 (1 us 硬件秒表) 精准量化 20 ms 周期抖动 */
    uint32_t now_us = bsp_timer_get_us();
    if (has_prev)
    {
      uint32_t dt_us = now_us - prev_us;
      int32_t diff = (int32_t)dt_us - (int32_t)ACQ_TARGET_PERIOD_US;
      uint32_t abs_err = (diff < 0) ? (uint32_t)(-diff) : (uint32_t)diff;

      s_acq_jitter.count++;
      s_acq_jitter.last_dt_us = dt_us;
      if (dt_us < s_acq_jitter.min_dt_us)
      {
        s_acq_jitter.min_dt_us = dt_us;
      }
      if (dt_us > s_acq_jitter.max_dt_us)
      {
        s_acq_jitter.max_dt_us = dt_us;
      }
      if (abs_err > s_acq_jitter.max_jitter_us)
      {
        s_acq_jitter.max_jitter_us = abs_err;
      }
    }
    prev_us = now_us;
    has_prev = true;

    /* 打包 4 通道滤波标定快照推入通信队列（不阻塞采集任务） */
    app_rtos_snapshot_t snap;
    snap.seq = ++seq;
    snap.timestamp_ms = HAL_GetTick();
    app_adc_get_all(snap.ch);

    if (xQueueSend(s_acq_queue, &snap, 0U) != pdPASS)
    {
      s_queue_drop_cnt++;
    }

    (void)xEventGroupSetBits(s_health_eg, EVT_BIT_ACQ);
  }
}

static void task_comm_entry(void *arg)
{
  (void)arg;
  app_rtos_snapshot_t snap;
  uint8_t can_status_div = 0U;
  uint16_t prev_can_fsm = 0xFFFFU;
  uint16_t prev_can_mask = 0xFFFFU;

  for (;;)
  {
    if ((s_deadlock_mask & DEADLOCK_BIT_COMM) != 0U)
    {
      for (;;)
      {
        /* 故意制造死循环，验证多任务联合喂狗拦截 */
      }
    }

    /* 阻塞等待采集队列推送快照（同步刷新共享快照 + Modbus 共享输入寄存器表 + CAN 20ms 遥测） */
    if (xQueueReceive(s_acq_queue, &snap, pdMS_TO_TICKS(100U)) == pdPASS)
    {
      if (xSemaphoreTake(s_data_mutex, pdMS_TO_TICKS(20U)) == pdPASS)
      {
        s_shared_snap = snap;
        s_shared_valid = true;
        (void)xSemaphoreGive(s_data_mutex);
      }

      /* 单独取一次 FSM 快照后即解锁, 再写入 Modbus 表(绝不嵌套两把 Mutex 杜绝死锁) */
      uint16_t fsm_state_u16 = 0U;
      uint16_t fault_mask_u16 = 0U;
      uint16_t sys_flags_u16 = (APP_SLOT_ID == BOOT_SLOT_B) ? (1U << 8U) : 0U;
      bool fsm_latched = false;
      bool fsm_safe_out = false;
      if (fsm_lock())
      {
        fsm_state_u16 = (uint16_t)s_fsm.state;
        fault_mask_u16 = (uint16_t)(s_fsm.active_mask & 0xFFFFUL);
        fsm_latched = s_fsm.latched;
        fsm_safe_out = s_fsm.safe_output;
        if (fsm_latched)
        {
          sys_flags_u16 |= (1U << 0U);
        }
        if (fsm_safe_out)
        {
          sys_flags_u16 |= (1U << 1U);
        }
        fsm_unlock();
      }

      uint16_t in_regs[MB_INPUT_REG_COUNT];
      for (uint8_t ch = 0U; ch < BSP_ADC_CH_COUNT; ch++)
      {
        int32_t mv = snap.ch[ch].voltage_mv;
        if (mv < -32768) { mv = -32768; }
        if (mv > 32767)  { mv = 32767; }
        in_regs[MB_IR_CH0_MV + ch]  = (uint16_t)(int16_t)mv;
        in_regs[MB_IR_CH0_RAW + ch] = snap.ch[ch].raw_avg;
        in_regs[MB_IR_CH0_FLT + ch] = snap.ch[ch].flt_latest;
      }
      in_regs[MB_IR_FSM_STATE]     = fsm_state_u16;
      in_regs[MB_IR_FAULT_MASK]    = fault_mask_u16;
      in_regs[MB_IR_SYS_FLAGS]     = sys_flags_u16;
      in_regs[MB_IR_UPTIME_SEC]    = (uint16_t)((snap.timestamp_ms / 1000UL) & 0xFFFFUL);
      in_regs[MB_IR_ACQ_SEQ]       = (uint16_t)(snap.seq & 0xFFFFUL);
      in_regs[MB_IR_MAX_JITTER_US] = (uint16_t)((s_acq_jitter.max_jitter_us > 65535UL)
                                                    ? 65535UL
                                                    : s_acq_jitter.max_jitter_us);
      modbus_reg_update_inputs(in_regs);

      /* Step 5: CAN 20 ms 周期遥测帧 (0x181) + 200 ms / 状态变化事件帧 (0x182) */
      if (s_can_stream_en && !bsp_can_is_bus_off())
      {
        uint8_t adc_pdu[8];
        for (uint8_t ch = 0U; ch < BSP_ADC_CH_COUNT; ch++)
        {
          uint16_t v = in_regs[MB_IR_CH0_MV + ch];
          adc_pdu[ch * 2U]      = (uint8_t)(v & 0xFFU);
          adc_pdu[ch * 2U + 1U] = (uint8_t)((v >> 8U) & 0xFFU);
        }
        (void)bsp_can_send_std(CAN_ID_TELEMETRY_ADC, adc_pdu, 8U);

        can_status_div++;
        bool state_changed =
            (fsm_state_u16 != prev_can_fsm) || (fault_mask_u16 != prev_can_mask);
        if (can_status_div >= 10U || state_changed)
        {
          can_status_div = 0U;
          prev_can_fsm = fsm_state_u16;
          prev_can_mask = fault_mask_u16;

          bsp_can_stats_t cs;
          bsp_can_get_stats(&cs);

          uint8_t st_pdu[8];
          st_pdu[0] = (uint8_t)(fsm_state_u16 & 0xFFU);
          st_pdu[1] = (uint8_t)(fault_mask_u16 & 0xFFU);
          st_pdu[2] = (uint8_t)((APP_SLOT_ID == BOOT_SLOT_B ? 1U : 0U) |
                                (fsm_latched ? (1U << 4U) : 0U) |
                                (fsm_safe_out ? (1U << 5U) : 0U));
          st_pdu[3] = cs.tec;
          st_pdu[4] = cs.rec;
          st_pdu[5] = (uint8_t)((cs.ewgf ? 1U : 0U) |
                                (cs.epvf ? 2U : 0U) |
                                (cs.boff ? 4U : 0U));
          st_pdu[6] = (uint8_t)(snap.seq & 0xFFUL);
          st_pdu[7] = (uint8_t)((snap.seq >> 8U) & 0xFFUL);
          (void)bsp_can_send_std(CAN_ID_STATUS_EVENT, st_pdu, 8U);
        }
      }

      s_queue_rx_cnt++;
    }

    /* Step 5: 非阻塞 CAN Bus-Off 监测与自恢复状态机 */
    bsp_can_event_t can_evt = bsp_can_poll_recovery();
    if (can_evt == BSP_CAN_EVT_BUS_OFF)
    {
      if (fsm_lock())
      {
        fault_fsm_report(&s_fsm, FAULT_BIT_CAN_BUSOFF, false);
        fsm_unlock();
      }
      bsp_can_stats_t cs;
      bsp_can_get_stats(&cs);
      bsp_uart_printf(
          "\r\n[CAN] BUS-OFF detected! (TEC=%u, REC=%u, LEC=%s) -> software recovery armed\r\nrtu> ",
          (unsigned)cs.tec,
          (unsigned)cs.rec,
          bsp_can_lec_str(cs.lec));
    }
    else if (can_evt == BSP_CAN_EVT_RECOVERED)
    {
      if (fsm_lock())
      {
        fault_fsm_clear_source(&s_fsm, FAULT_BIT_CAN_BUSOFF);
        fsm_unlock();
      }
      bsp_can_stats_t cs;
      bsp_can_get_stats(&cs);
      bsp_uart_printf(
          "\r\n[CAN] Bus-Off RECOVERED! (down=%lu ms, clear=%lu us, retries=%lu)\r\nrtu> ",
          (unsigned long)cs.last_down_ms,
          (unsigned long)cs.last_clear_us,
          (unsigned long)cs.rec_retry_cnt);
    }

    /* Step 5: 处理经硬件掩码过滤器放行的下行 CAN 帧 (0x200 ~ 0x20F) */
    bsp_can_frame_t rx_frame;
    while (bsp_can_pop_rx(&rx_frame))
    {
      bsp_uart_printf("\r\n[CAN-RX] ID=0x%03lX DLC=%u DATA=",
                      (unsigned long)rx_frame.std_id,
                      (unsigned)rx_frame.dlc);
      for (uint8_t i = 0U; i < rx_frame.dlc; i++)
      {
        bsp_uart_printf("%02X%s",
                        (unsigned)rx_frame.data[i],
                        (i + 1U < rx_frame.dlc) ? " " : "");
      }
      bsp_uart_printf("\r\nrtu> ");

      if (rx_frame.std_id == CAN_ID_CMD_RX && rx_frame.dlc >= 1U)
      {
        switch (rx_frame.data[0])
        {
          case 0x01U:
            app_rtos_fault_inject_transient();
            break;
          case 0x02U:
            app_rtos_fault_clear();
            break;
          case 0x03U:
            app_rtos_fault_inject_permanent();
            break;
          case 0xAAU:
            (void)bsp_can_send_std(CAN_ID_CMD_ECHO, rx_frame.data, rx_frame.dlc);
            break;
          default:
            break;
        }
      }
    }

    (void)xEventGroupSetBits(s_health_eg, EVT_BIT_COMM);
  }
}

static void task_fsm_entry(void *arg)
{
  (void)arg;
  TickType_t last_wake = xTaskGetTickCount();
  uint8_t sub_tick_100ms = 0U;
  uint8_t beep_ticks = 0U;
  fault_fsm_state_t prev_state = FAULT_FSM_RUN;
  bool prev_latched = false;

  for (;;)
  {
    if ((s_deadlock_mask & DEADLOCK_BIT_FSM) != 0U)
    {
      for (;;)
      {
        /* 状态机任务自身卡死：无人喂狗，2 秒后 IWDG 强制复位 */
      }
    }

    /* 精准 100 ms 节拍：按键消抖 + 四态状态机推进 + LED/蜂鸣器指示 */
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(100U));
    sub_tick_100ms++;

    /* 1. 板载按键事件处理（KEY0 清故障，KEY1 瞬态故障，KEY2 持久故障，WK_UP 进救援壳） */
    uint8_t keys = bsp_key_poll_pressed_mask();
    if ((keys & BSP_KEY_MASK_1) != 0U)
    {
      app_rtos_fault_inject_transient();
      bsp_uart_printf("\r\n[KEY1] Transient fault injected!\r\nrtu> ");
    }
    if ((keys & BSP_KEY_MASK_2) != 0U)
    {
      app_rtos_fault_inject_permanent();
      bsp_uart_printf("\r\n[KEY2] Permanent fault injected! (press KEY0 to clear)\r\nrtu> ");
    }
    if ((keys & BSP_KEY_MASK_0) != 0U)
    {
      app_rtos_fault_clear();
      bsp_uart_printf("\r\n[KEY0] Fault manually cleared -> RUN\r\nrtu> ");
    }
    if ((keys & BSP_KEY_MASK_WKUP) != 0U)
    {
      bsp_uart_printf("\r\n[WK_UP] Entering Bootloader Rescue Shell...\r\n");
      app_rtos_ota_enter_rescue();
    }

    /* 2. 推进四态故障状态机并读取当前快照 */
    fault_fsm_state_t cur_state = FAULT_FSM_RUN;
    bool cur_latched = false;
    uint8_t retry_cnt = 0U;
    uint32_t fault_mask = 0U;

    if (fsm_lock())
    {
      (void)fault_fsm_tick(&s_fsm, 100U);
      cur_state = s_fsm.state;
      cur_latched = s_fsm.latched;
      retry_cnt = s_fsm.retry_count;
      fault_mask = s_fsm.active_mask;
      fsm_unlock();
    }

    /* 直接与上一拍的 prev_state
     * 比较，确保按键/CLI/定时器任意途径触发的状态切换都不漏检 */
    if (cur_state != prev_state || (cur_latched && !prev_latched))
    {
      bsp_uart_printf(
          "\r\n[FSM] %s -> %s (mask=0x%02lX, retry=%u, latched=%u)\r\nrtu> ",
          fault_fsm_state_str(prev_state),
          fault_fsm_state_str(cur_state),
          (unsigned long)fault_mask,
          (unsigned)retry_cnt,
          (unsigned)(cur_latched ? 1U : 0U));

      if (cur_latched && !prev_latched)
      {
        beep_ticks = 6U; /* 重试耗尽锁死：长鸣 600 ms 强烈警示 */
      }
      else if (cur_state == FAULT_FSM_FAULT && prev_state != FAULT_FSM_FAULT)
      {
        beep_ticks = 1U; /* 普通进入 FAULT：短滴 100 ms 提示 */
      }
    }
    prev_state = cur_state;
    prev_latched = cur_latched;

    /* 3. 按当前状态驱动 LED0(红)/LED1(绿) 与蜂鸣器 */
    if (beep_ticks > 0U)
    {
      bsp_beep_on();
      beep_ticks--;
    }
    else
    {
      bsp_beep_off();
    }

    if (cur_state == FAULT_FSM_RUN)
    {
      bsp_led_off(BSP_LED_0); /* 红灯灭 */
      if ((sub_tick_100ms % 5U) == 0U)
      {
        bsp_led_toggle(BSP_LED_1); /* RUN: LED1 绿灯 1 Hz 慢闪心跳 */
      }
    }
    else if (cur_state == FAULT_FSM_FAULT)
    {
      bsp_led_off(BSP_LED_1); /* 绿灯灭 */
      if (cur_latched)
      {
        bsp_led_on(BSP_LED_0); /* FAULT 锁死: LED0 红灯常亮告警 */
      }
      else if ((sub_tick_100ms % 2U) == 0U)
      {
        bsp_led_toggle(BSP_LED_0); /* FAULT 退避等待中: LED0 红灯快闪 */
      }
    }
    else if (cur_state == FAULT_FSM_RECOVER)
    {
      if ((sub_tick_100ms % 2U) == 0U)
      {
        bsp_led_toggle(BSP_LED_0);
        bsp_led_toggle(BSP_LED_1); /* RECOVER: 红绿双灯快闪自检 */
      }
    }

    /* 4. 每 500 ms 汇总 EventGroup 多任务联合签到：全员到齐 (0x7) 才喂 IWDG！
     */
    if (sub_tick_100ms >= 5U)
    {
      sub_tick_100ms = 0U;
      EventBits_t bits = xEventGroupClearBits(s_health_eg, EVT_BIT_ALL);
      s_fsm_last_bits = bits;

      if ((bits & EVT_BIT_ALL) == EVT_BIT_ALL)
      {
        s_fsm_alive_cnt++;
        bsp_wdg_feed();
        s_wdg_feed_cnt++;

        /* Stage 8A: 连续 4 次 (2.0s) 全任务健康签到通过后, 若当前为 PENDING_VERIFY 则自动盖章 CONFIRMED */
        if (!s_ota_confirm_done && (s_fsm_alive_cnt >= 4U))
        {
          s_ota_confirm_done = true;
          boot_meta_t meta;
          if (boot_meta_load(&meta, NULL) &&
              (meta.state == BOOT_STATE_PENDING_VERIFY) &&
              (meta.active_slot == APP_SLOT_ID))
          {
            meta.state = BOOT_STATE_CONFIRMED;
            meta.trials_left = 0U;
            if (boot_meta_save(&meta))
            {
              /* 擦写 16KB Meta 扇区有 ~250ms 单次总线停顿, 清零一次抖动统计避免污染长期指标 */
              s_acq_jitter.count = 0U;
              s_acq_jitter.min_dt_us = 0xFFFFFFFFUL;
              s_acq_jitter.max_dt_us = 0U;
              s_acq_jitter.max_jitter_us = 0U;
              bsp_uart_printf(
                  "\r\n[OTA] Self-test PASSED (2.0s RTOS healthy) -> Slot %c CONFIRMED (seq=%lu)!\r\nrtu> ",
                  (APP_SLOT_ID == BOOT_SLOT_B) ? 'B' : 'A',
                  (unsigned long)meta.seq);
            }
          }
        }
      }
      else
      {
        s_fsm_miss_cnt++;
        /* 故意不喂狗！若某任务真发生死锁，硬件 IWDG 将在 2.0 s
         * 内拉低复位救活设备 */
      }
    }
  }
}

static void task_cli_entry(void *arg)
{
  (void)arg;

  for (;;)
  {
    if ((s_deadlock_mask & DEADLOCK_BIT_CLI) != 0U)
    {
      for (;;)
      {
        /* 最低优先级 CLI 任务卡死：其他高优任务仍在运行，但因缺 bit2 签到，
         * task_fsm 拒绝喂狗，2 秒后 IWDG 精准捕杀！ */
      }
    }

    /* 有串口输入立刻被 ISR 秒唤醒；无输入时每 100 ms 醒来签到一次证明存活 */
    (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100U));
    app_cli_poll();
    (void)xEventGroupSetBits(s_health_eg, EVT_BIT_CLI);
  }
}

/* ---------- 开机黑匣子归档（将 .noinit 遗言转存至 SPI Flash） ---------- */

static void persist_pending_crash_to_flash(void)
{
  bsp_crash_record_t rec;
  if (!bsp_crash_take_pending(&rec))
  {
    return;
  }

  /* 若 Flash 中已有历史记录，则延续其单调递增序号 seq */
  bsp_crash_record_t old_rec;
  if (drv_spi_flash_read(
          CRASH_FLASH_ADDR,
          (uint8_t *)&old_rec,
          sizeof(old_rec)) &&
      bsp_crash_validate(&old_rec))
  {
    rec.seq = old_rec.seq + 1UL;
    rec.crc32 = bsp_crash_calc_crc32(
        &rec,
        (uint32_t)offsetof(bsp_crash_record_t, crc32));
  }

  (void)drv_spi_flash_erase_sector_4k(CRASH_FLASH_ADDR);
  (void)
      drv_spi_flash_write(CRASH_FLASH_ADDR, (const uint8_t *)&rec, sizeof(rec));
  bsp_wdg_feed();

  s_fresh_crash_boot = true;
  s_fresh_crash_pc = rec.pc;
}

/* ---------- 对外初始化、数据访问、ps 监控与故障钩子 ---------- */

void app_rtos_init(void)
{
  /* 1. 最早初始化看门狗：调试暂停自动冻结 + 读取并清除 RCC->CSR 复位源 */
  bsp_wdg_init();

  /* 2. 板级与外设业务初始化 */
  bsp_timer_us_init();
  bsp_uart_init();
  bsp_led_off(BSP_LED_0);
  bsp_led_off(BSP_LED_1);
  bsp_beep_off();

  bool flash_ok = drv_spi_flash_init();
  bool adc_ok = app_adc_init();
  bool can_ok = bsp_can_init();

  /* 3. 若刚经历 HardFault 重启，将 .noinit 遗言永久归档至 SPI Flash */
  if (flash_ok)
  {
    persist_pending_crash_to_flash();
  }

  /* 4. 初始化四态故障状态机并完成 INIT → RUN 自检迁移 */
  fault_fsm_cfg_t fsm_cfg = {
      .backoff_ms = 1500U,
      .recover_ms = 1000U,
      .max_retries = 3U,
  };
  fault_fsm_init(&s_fsm, &fsm_cfg);
  fault_fsm_finish_init(&s_fsm, flash_ok && adc_ok);

  bsp_uart_printf("\r\n========================================\r\n");
  bsp_uart_printf(
      "[f407-rtu] Boot OK! Slot=%c (%s, VTOR=0x%08lX)\r\n",
      (APP_SLOT_ID == BOOT_SLOT_B) ? 'B' : 'A',
      APP_FW_VER_STR,
      (unsigned long)SCB->VTOR);
  bsp_uart_printf(
      "[BOOT] Reset Cause : %s (CSR=0x%08lX)\r\n",
      bsp_wdg_reset_cause_str(bsp_wdg_get_reset_cause()),
      (unsigned long)bsp_wdg_get_raw_csr());
  bsp_uart_printf(
      "[CAN1] 500kbps Normal (Filter 0x%03X~0x%03X, ABOM=OFF): %s\r\n",
      (unsigned)BSP_CAN_RX_FILTER_ID,
      (unsigned)(BSP_CAN_RX_FILTER_ID | (~BSP_CAN_RX_FILTER_MASK & 0x7FFU)),
      can_ok ? "OK" : "FAIL");
#if defined(APP_SIM_BAD_FW) && (APP_SIM_BAD_FW == 1)
  bsp_led_on(BSP_LED_0);
  bsp_uart_printf(
      "[APP] *** SIMULATED BAD FIRMWARE! Hanging before confirm (expect IWDG rollback) ***\r\n");
  bsp_uart_printf("========================================\r\n");
  HAL_Delay(50U);
  for (;;)
  {
    /* 刻意不启 RTOS、不喂狗、不盖章 CONFIRMED, 验证 Bootloader 3 次试跑耗尽后自动回滚 */
  }
#endif
  bsp_uart_printf(
      "[BOOT] Self-Test   : Flash=%s, ADC=%s -> FSM=%s\r\n",
      flash_ok ? "OK" : "FAIL",
      adc_ok ? "OK" : "FAIL",
      fault_fsm_state_str(s_fsm.state));
  if (s_fresh_crash_boot)
  {
    bsp_uart_printf(
        "[ALERT] Fresh HardFault captured (PC=0x%08lX)! Run 'crash dump'\r\n",
        (unsigned long)s_fresh_crash_pc);
  }
  bsp_uart_printf("========================================\r\n");
  app_cli_init();

  /* 5. 创建 RTOS 同步与通信原语 */
  s_uart_mutex = xSemaphoreCreateMutex();
  s_data_mutex = xSemaphoreCreateMutex();
  s_fsm_mutex = xSemaphoreCreateMutex();
  s_mb_mutex = xSemaphoreCreateMutex();
  s_acq_queue = xQueueCreate(ACQ_QUEUE_DEPTH, sizeof(app_rtos_snapshot_t));
  s_health_eg = xEventGroupCreate();

  /* 初始化共享 Modbus 寄存器表并注入 Mutex 锁与写回调 (TCP & 未来 RTU 共用) */
  modbus_reg_init();
  modbus_reg_set_lock_hooks(rtos_mb_reg_lock, rtos_mb_reg_unlock);
  modbus_reg_set_write_cb(rtos_mb_holding_write_cb);
  modbus_reg_sync_holding(
      MB_HR_IIR_ALPHA_X1000,
      (uint16_t)(app_adc_get_alpha() * 1000.0f + 0.5f));

  bsp_uart_set_tx_lock_hooks(rtos_uart_tx_lock, rtos_uart_tx_unlock);

  /* 6. 创建五个业务任务(含 Modbus TCP 502)并挂接 ISR 唤醒回调 */
  (void)xTaskCreate(
      task_acq_entry,
      "task_acq",
      TASK_STACK_ACQ,
      NULL,
      TASK_PRIO_ACQ,
      &s_task_acq);
  (void)xTaskCreate(
      task_comm_entry,
      "task_comm",
      TASK_STACK_COMM,
      NULL,
      TASK_PRIO_COMM,
      &s_task_comm);
  s_task_rtu = app_modbus_rtu_start();
  s_task_tcp = app_modbus_tcp_start();
  (void)xTaskCreate(
      task_fsm_entry,
      "task_fsm",
      TASK_STACK_FSM,
      NULL,
      TASK_PRIO_FSM,
      &s_task_fsm);
  (void)xTaskCreate(
      task_cli_entry,
      "task_cli",
      TASK_STACK_CLI,
      NULL,
      TASK_PRIO_CLI,
      &s_task_cli);

  bsp_adc_set_notify_cb(rtos_adc_isr_notify);
  bsp_uart_set_rx_notify_cb(rtos_uart_rx_isr_notify);
  bsp_wdg_feed();
}

bool app_rtos_get_latest_snapshot(app_rtos_snapshot_t *out)
{
  if (out == NULL || !s_shared_valid)
  {
    return false;
  }

  if (s_data_mutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
  {
    if (xSemaphoreTake(s_data_mutex, pdMS_TO_TICKS(20U)) != pdPASS)
    {
      return false;
    }
    *out = s_shared_snap;
    (void)xSemaphoreGive(s_data_mutex);
    return true;
  }

  *out = s_shared_snap;
  return true;
}

static const char *task_state_str(eTaskState st)
{
  switch (st)
  {
  case eRunning:
    return "RUN";
  case eReady:
    return "RDY";
  case eBlocked:
    return "BLK";
  case eSuspended:
    return "SUS";
  case eDeleted:
    return "DEL";
  default:
    return "UNK";
  }
}

void app_rtos_print_ps(void)
{
  bsp_uart_printf(
      "Task        State  Prio  Stack(B)  FreeMin(B)  PeakUse(B)\r\n");
  for (size_t i = 0U; i < sizeof(s_task_list) / sizeof(s_task_list[0]); i++)
  {
    TaskHandle_t h = *(s_task_list[i].handle_ptr);
    if (h == NULL)
    {
      continue;
    }
    uint32_t total_b =
        s_task_list[i].stack_words * (uint32_t)sizeof(StackType_t);
    uint32_t free_b = (uint32_t)uxTaskGetStackHighWaterMark(h) *
                      (uint32_t)sizeof(StackType_t);
    uint32_t peak_b = (total_b >= free_b) ? (total_b - free_b) : 0U;

    bsp_uart_printf(
        "%-11s %-5s  %2lu    %5lu     %5lu       %5lu\r\n",
        s_task_list[i].name,
        task_state_str(eTaskGetState(h)),
        (unsigned long)s_task_list[i].prio,
        (unsigned long)total_b,
        (unsigned long)free_b,
        (unsigned long)peak_b);
  }

  bsp_uart_printf(
      "Heap(heap_4): total=%u B, free=%lu B, min_ever_free=%lu B\r\n",
      (unsigned)configTOTAL_HEAP_SIZE,
      (unsigned long)xPortGetFreeHeapSize(),
      (unsigned long)xPortGetMinimumEverFreeHeapSize());

  if (s_acq_jitter.count > 0U)
  {
    bsp_uart_printf(
        "Acq 20ms(us): n=%lu, last=%lu, min=%lu, max=%lu, max_jitter=%lu "
        "us\r\n",
        (unsigned long)s_acq_jitter.count,
        (unsigned long)s_acq_jitter.last_dt_us,
        (unsigned long)s_acq_jitter.min_dt_us,
        (unsigned long)s_acq_jitter.max_dt_us,
        (unsigned long)s_acq_jitter.max_jitter_us);
  }
  else
  {
    bsp_uart_printf("Acq 20ms(us): waiting for samples...\r\n");
  }

  bsp_uart_printf(
      "IPC & Health: q_rx=%lu q_drop=%lu | fsm_ok=%lu fsm_miss=%lu "
      "(bits=0x%lX)\r\n",
      (unsigned long)s_queue_rx_cnt,
      (unsigned long)s_queue_drop_cnt,
      (unsigned long)s_fsm_alive_cnt,
      (unsigned long)s_fsm_miss_cnt,
      (unsigned long)s_fsm_last_bits);
  bsp_uart_printf(
      "Watchdog/FSM: IWDG_feeds=%lu | FSM=%s | Reset=%s\r\n",
      (unsigned long)s_wdg_feed_cnt,
      app_rtos_get_fsm_state_str(),
      bsp_wdg_reset_cause_str(bsp_wdg_get_reset_cause()));
  bsp_uart_printf(
      "RTOS Hooks  : stack_overflow=%lu, malloc_fail=%lu\r\n",
      (unsigned long)s_stack_ovr_cnt,
      (unsigned long)s_malloc_fail_cnt);
}

const char *app_rtos_get_fsm_state_str(void)
{
  return fault_fsm_state_str(s_fsm.state);
}

void app_rtos_fault_print_status(void)
{
  fault_fsm_t snap;
  if (fsm_lock())
  {
    snap = s_fsm;
    fsm_unlock();
  }
  else
  {
    return;
  }

  bsp_uart_printf(
      "FSM State   : %s (safe_output=%s, latched=%s)\r\n",
      fault_fsm_state_str(snap.state),
      snap.safe_output ? "YES" : "NO",
      snap.latched ? "YES (press KEY0 or 'fault clear')" : "NO");
  bsp_uart_printf(
      "Fault Mask  : 0x%08lX (retry=%u/%u, total_faults=%lu, "
      "auto_recovers=%lu)\r\n",
      (unsigned long)snap.active_mask,
      (unsigned)snap.retry_count,
      (unsigned)snap.cfg.max_retries,
      (unsigned long)snap.total_faults,
      (unsigned long)snap.total_recovers);
  bsp_uart_printf(
      "Watchdog    : IWDG 2.0s active | feeds=%lu | misses=%lu | Reset=%s\r\n",
      (unsigned long)s_wdg_feed_cnt,
      (unsigned long)s_fsm_miss_cnt,
      bsp_wdg_reset_cause_str(bsp_wdg_get_reset_cause()));
}

void app_rtos_fault_inject_transient(void)
{
  if (fsm_lock())
  {
    fault_fsm_report(&s_fsm, FAULT_BIT_TRANSIENT, true);
    fsm_unlock();
  }
}

void app_rtos_fault_inject_permanent(void)
{
  if (fsm_lock())
  {
    fault_fsm_report(&s_fsm, FAULT_BIT_PERMANENT, false);
    fsm_unlock();
  }
}

void app_rtos_fault_clear(void)
{
  if (fsm_lock())
  {
    fault_fsm_manual_clear(&s_fsm);
    fsm_unlock();
  }
}

bool app_rtos_fault_inject_deadlock(const char *target)
{
  if (target == NULL)
  {
    return false;
  }
  if (strcmp(target, "acq") == 0)
  {
    s_deadlock_mask |= DEADLOCK_BIT_ACQ;
    return true;
  }
  if (strcmp(target, "comm") == 0)
  {
    s_deadlock_mask |= DEADLOCK_BIT_COMM;
    return true;
  }
  if (strcmp(target, "fsm") == 0)
  {
    s_deadlock_mask |= DEADLOCK_BIT_FSM;
    return true;
  }
  if (strcmp(target, "cli") == 0)
  {
    s_deadlock_mask |= DEADLOCK_BIT_CLI;
    return true;
  }
  return false;
}

void app_rtos_crash_dump(void)
{
  bsp_crash_record_t rec;
  if (!drv_spi_flash_read(CRASH_FLASH_ADDR, (uint8_t *)&rec, sizeof(rec)) ||
      !bsp_crash_validate(&rec))
  {
    bsp_uart_printf(
        "Crash BlackBox: empty (no HardFault recorded in SPI Flash).\r\n");
    return;
  }

  bool is_psp = ((rec.exc_return & 0x04UL) != 0UL);
  bsp_uart_printf(
      "========== HardFault Crash BlackBox (SPI Flash) ==========\r\n");
  bsp_uart_printf(
      "Seq      : #%lu  | Uptime: %lu ms\r\n",
      (unsigned long)rec.seq,
      (unsigned long)rec.uptime_ms);
  bsp_uart_printf(
      "Context  : %s  (EXC_RETURN=0x%08lX, SP=0x%08lX)\r\n",
      is_psp ? "Thread/Task (PSP)" : "Handler/ISR (MSP)",
      (unsigned long)rec.exc_return,
      (unsigned long)rec.stacked_sp);
  bsp_uart_printf(
      "PC / LR  : PC=0x%08lX  LR=0x%08lX  xPSR=0x%08lX\r\n",
      (unsigned long)rec.pc,
      (unsigned long)rec.lr,
      (unsigned long)rec.xpsr);
  bsp_uart_printf(
      "R0..R3   : R0=0x%08lX R1=0x%08lX R2=0x%08lX R3=0x%08lX R12=0x%08lX\r\n",
      (unsigned long)rec.r0,
      (unsigned long)rec.r1,
      (unsigned long)rec.r2,
      (unsigned long)rec.r3,
      (unsigned long)rec.r12);
  bsp_uart_printf(
      "SCB Fault: CFSR=0x%08lX HFSR=0x%08lX BFAR=0x%08lX MMFAR=0x%08lX\r\n",
      (unsigned long)rec.cfsr,
      (unsigned long)rec.hfsr,
      (unsigned long)rec.bfar,
      (unsigned long)rec.mmfar);

  /* 解码最常见的 CFSR 故障位，一眼看清硬件死因 */
  bsp_uart_printf("CFSR Hint:");
  if ((rec.cfsr & (1UL << 9U)) != 0UL)
  {
    bsp_uart_printf(" [PRECISERR]");
  }
  if ((rec.cfsr & (1UL << 10U)) != 0UL)
  {
    bsp_uart_printf(" [IMPRECISERR]");
  }
  if ((rec.cfsr & (1UL << 15U)) != 0UL)
  {
    bsp_uart_printf(" [BFARVALID]");
  }
  if ((rec.cfsr & (1UL << 16U)) != 0UL)
  {
    bsp_uart_printf(" [UNDEFINSTR]");
  }
  if ((rec.cfsr & (1UL << 17U)) != 0UL)
  {
    bsp_uart_printf(" [INVSTATE]");
  }
  if ((rec.cfsr & (1UL << 25U)) != 0UL)
  {
    bsp_uart_printf(" [DIVBYZERO]");
  }
  bsp_uart_printf("\r\n");

  bsp_uart_printf(
      "Locate   : arm-none-eabi-addr2line -e build/Debug/app.elf -f -C "
      "0x%08lX\r\n",
      (unsigned long)rec.pc);
  bsp_uart_printf(
      "==========================================================\r\n");
}

bool app_rtos_crash_clear(void)
{
  return drv_spi_flash_erase_sector_4k(CRASH_FLASH_ADDR);
}

void app_rtos_on_stack_overflow(const char *task_name)
{
  (void)task_name;
  s_stack_ovr_cnt++;
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
    /* 栈溢出致命错误：锁死现场便于仿真器定位（正常运行时将由 IWDG 复位） */
  }
}

void app_rtos_on_malloc_failed(void)
{
  s_malloc_fail_cnt++;
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
    /* FreeRTOS 堆耗尽致命错误：锁死现场便于仿真器定位 */
  }
}

/* ---------- Stage 8A: A/B 分区状态查询、切槽与进救援壳 ---------- */

void app_rtos_ota_print_info(void)
{
  boot_meta_t meta;
  uint8_t copy_idx = BOOT_META_COPY_NONE;
  bool has_meta = boot_meta_load(&meta, &copy_idx);

  bsp_uart_printf("========== A/B Bootloader & OTA Status ==========\r\n");
  bsp_uart_printf(
      "Running  : Slot %c | Version=%s | VTOR=0x%08lX\r\n",
      (APP_SLOT_ID == BOOT_SLOT_B) ? 'B' : 'A',
      APP_FW_VER_STR,
      (unsigned long)SCB->VTOR);
  bsp_uart_printf(
      "BootMeta : valid=%s | copy=%s | seq=%lu | active=Slot %c\r\n",
      has_meta ? "YES" : "NO(default)",
      (copy_idx == BOOT_META_COPY_A) ? "A"
      : ((copy_idx == BOOT_META_COPY_B) ? "B" : "NONE"),
      (unsigned long)meta.seq,
      (meta.active_slot == BOOT_SLOT_B) ? 'B' : 'A');
  bsp_uart_printf(
      "State    : %s | trials_left=%lu | rollbacks=%lu\r\n",
      (meta.state == BOOT_STATE_PENDING_VERIFY) ? "PENDING_VERIFY" : "CONFIRMED",
      (unsigned long)meta.trials_left,
      (unsigned long)meta.rollback_count);
  for (uint32_t s = 0U; s < BOOT_SLOT_COUNT; s++)
  {
    uint32_t addr = boot_slot_to_addr(s);
    uint32_t msp = *(volatile uint32_t *)addr;
    uint32_t rst = *(volatile uint32_t *)(addr + 4UL);
    bsp_uart_printf(
        "  Slot %c (0x%08lX): size=%lu B, crc=0x%08lX, MSP=0x%08lX, RST=0x%08lX\r\n",
        (s == BOOT_SLOT_B) ? 'B' : 'A',
        (unsigned long)addr,
        (unsigned long)meta.slot_size[s],
        (unsigned long)meta.slot_crc32[s],
        (unsigned long)msp,
        (unsigned long)rst);
  }
  bsp_uart_printf("=================================================\r\n");
}

bool app_rtos_ota_switch_slot(uint32_t target_slot, bool pending_verify)
{
  if (target_slot >= BOOT_SLOT_COUNT)
  {
    return false;
  }

  boot_meta_t meta;
  (void)boot_meta_load(&meta, NULL);
  meta.active_slot = target_slot;
  meta.state = pending_verify ? BOOT_STATE_PENDING_VERIFY : BOOT_STATE_CONFIRMED;
  meta.trials_left = pending_verify ? BOOT_DEFAULT_TRIALS : 0U;

  return boot_meta_save(&meta);
}

bool app_rtos_ota_set_devcrc(uint32_t target_slot)
{
  if (target_slot >= BOOT_SLOT_COUNT)
  {
    return false;
  }

  boot_meta_t meta;
  (void)boot_meta_load(&meta, NULL);
  meta.slot_size[target_slot] = 0U;
  meta.slot_crc32[target_slot] = BOOT_CRC_BYPASS_DEV;
  return boot_meta_save(&meta);
}

void app_rtos_ota_enter_rescue(void)
{
  volatile uint32_t *mailbox = (volatile uint32_t *)BOOT_RESCUE_MAILBOX_ADDR;
  *mailbox = BOOT_RESCUE_MAILBOX_MAGIC;
  __DSB();
  bsp_uart_printf("[OTA] Entering Bootloader Rescue Shell...\r\n");
  HAL_Delay(30U);
  NVIC_SystemReset();
}

void app_rtos_can_set_stream(bool enable)
{
  s_can_stream_en = enable;
}

bool app_rtos_can_get_stream(void)
{
  return s_can_stream_en;
}

void app_rtos_can_print_status(void)
{
  bsp_can_stats_t cs;
  bsp_can_get_stats(&cs);

  bsp_uart_printf("================ CAN1 Status ================\r\n");
  bsp_uart_printf("Init    : %s | 500 kbps (PSC=6, BS1=11, BS2=2, 85.7%%)\r\n",
                  cs.initialized ? "OK" : "FAIL");
  bsp_uart_printf("Filter  : %s | Stream(20ms): %s\r\n",
                  cs.filter_strict ? "STRICT (0x200~0x20F, mask=0x7F0)" : "ACCEPT-ALL",
                  s_can_stream_en ? "ON" : "OFF");
  bsp_uart_printf("Recovery: %s | ABOM=OFF (Software Non-Blocking)\r\n",
                  bsp_can_rec_state_str(cs.rec_state));
  bsp_uart_printf("ESR     : 0x%08lX | TEC=%u REC=%u LEC=%s | EWGF=%u EPVF=%u BOFF=%u\r\n",
                  (unsigned long)cs.esr_raw,
                  (unsigned)cs.tec,
                  (unsigned)cs.rec,
                  bsp_can_lec_str(cs.lec),
                  (unsigned)(cs.ewgf ? 1U : 0U),
                  (unsigned)(cs.epvf ? 1U : 0U),
                  (unsigned)(cs.boff ? 1U : 0U));
  bsp_uart_printf("Traffic : tx_ok=%lu tx_fail=%lu mb_full=%lu | rx_ok=%lu rx_drop=%lu\r\n",
                  (unsigned long)cs.tx_ok_cnt,
                  (unsigned long)cs.tx_fail_cnt,
                  (unsigned long)cs.tx_mb_full_cnt,
                  (unsigned long)cs.rx_ok_cnt,
                  (unsigned long)cs.rx_drop_cnt);
  bsp_uart_printf("Bus-Off : count=%lu | rec_ok=%lu rec_retry=%lu err_irq=%lu\r\n",
                  (unsigned long)cs.bus_off_cnt,
                  (unsigned long)cs.rec_ok_cnt,
                  (unsigned long)cs.rec_retry_cnt,
                  (unsigned long)cs.err_irq_cnt);
  bsp_uart_printf("LastRec : total_down=%lu ms | reinit_to_ok=%lu us\r\n",
                  (unsigned long)cs.last_down_ms,
                  (unsigned long)cs.last_clear_us);
  bsp_uart_printf("=============================================\r\n");
}
