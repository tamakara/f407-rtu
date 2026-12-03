#include "app_rtos.h"
#include "FreeRTOS.h"
#include "app_cli.h"
#include "bsp_adc.h"
#include "bsp_led.h"
#include "bsp_timer.h"
#include "bsp_uart.h"
#include "drv_spi_flash.h"
#include "event_groups.h"
#include "main.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include <string.h>

/* 四任务优先级（满分 56）：采集 > 通信 > 状态机监控 > CLI/存储 */
#define TASK_PRIO_ACQ 32U
#define TASK_PRIO_COMM 24U
#define TASK_PRIO_FSM 20U
#define TASK_PRIO_CLI 16U

/* 四任务栈深度（单位：StackType_t = 4 字节） */
#define TASK_STACK_ACQ 384U  /* 1536 B */
#define TASK_STACK_COMM 384U /* 1536 B */
#define TASK_STACK_FSM 384U  /* 1536 B */
#define TASK_STACK_CLI 640U  /* 2560 B（CLI + vsnprintf + Flash 缓冲需要更大栈） */

#define ACQ_QUEUE_DEPTH 8U
#define ACQ_TARGET_PERIOD_US 20000U

/* 多任务健康签到事件标志（为 Step 7 联合喂 IWDG 预留） */
#define EVT_BIT_ACQ (1UL << 0U)
#define EVT_BIT_COMM (1UL << 1U)
#define EVT_BIT_CLI (1UL << 2U)
#define EVT_BIT_ALL (EVT_BIT_ACQ | EVT_BIT_COMM | EVT_BIT_CLI)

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
static TaskHandle_t s_task_fsm = NULL;
static TaskHandle_t s_task_cli = NULL;

static QueueHandle_t s_acq_queue = NULL;
static SemaphoreHandle_t s_uart_mutex = NULL;
static SemaphoreHandle_t s_data_mutex = NULL;
static EventGroupHandle_t s_health_eg = NULL;

static app_rtos_snapshot_t s_shared_snap;
static volatile bool s_shared_valid = false;
static volatile uint32_t s_queue_rx_cnt = 0U;
static volatile uint32_t s_queue_drop_cnt = 0U;
static volatile uint32_t s_fsm_alive_cnt = 0U;
static volatile uint32_t s_fsm_miss_cnt = 0U;
static volatile EventBits_t s_fsm_last_bits = 0U;
static volatile uint32_t s_stack_ovr_cnt = 0U;
static volatile uint32_t s_malloc_fail_cnt = 0U;
static jitter_stats_t s_acq_jitter = {0U, 0U, 0xFFFFFFFFUL, 0U, 0U};

static const task_meta_t s_task_list[] = {
    {"task_acq", &s_task_acq, TASK_STACK_ACQ, TASK_PRIO_ACQ},
    {"task_comm", &s_task_comm, TASK_STACK_COMM, TASK_PRIO_COMM},
    {"task_fsm", &s_task_fsm, TASK_STACK_FSM, TASK_PRIO_FSM},
    {"task_cli", &s_task_cli, TASK_STACK_CLI, TASK_PRIO_CLI},
};

/* ---------- BSP 回调钩子：Mutex 串口互斥 + ISR 零拷贝任务通知 ---------- */

static void rtos_uart_tx_lock(void)
{
  /* 调度器已启动且不在中断上下文中，才获取 Mutex（防启动前或异常打印死锁） */
  if (s_uart_mutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING &&
      __get_IPSR() == 0U)
  {
    (void)xSemaphoreTake(s_uart_mutex, pdMS_TO_TICKS(50U));
  }
}

static void rtos_uart_tx_unlock(void)
{
  if (s_uart_mutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING &&
      __get_IPSR() == 0U)
  {
    (void)xSemaphoreGive(s_uart_mutex);
  }
}

static void rtos_adc_isr_notify(void)
{
  if (s_task_acq != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
  {
    BaseType_t higher_woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_task_acq, &higher_woken);
    portYIELD_FROM_ISR(higher_woken);
  }
}

static void rtos_uart_rx_isr_notify(void)
{
  if (s_task_cli != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
  {
    BaseType_t higher_woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_task_cli, &higher_woken);
    portYIELD_FROM_ISR(higher_woken);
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

  for (;;)
  {
    /* 阻塞等待采集队列推送快照（预留给 Step 5 CAN 周期帧 & Step 6/8 Modbus 更新） */
    if (xQueueReceive(s_acq_queue, &snap, pdMS_TO_TICKS(100U)) == pdPASS)
    {
      if (xSemaphoreTake(s_data_mutex, pdMS_TO_TICKS(20U)) == pdPASS)
      {
        s_shared_snap = snap;
        s_shared_valid = true;
        (void)xSemaphoreGive(s_data_mutex);
      }
      s_queue_rx_cnt++;
    }

    (void)xEventGroupSetBits(s_health_eg, EVT_BIT_COMM);
  }
}

static void task_fsm_entry(void *arg)
{
  (void)arg;
  TickType_t last_wake = xTaskGetTickCount();

  for (;;)
  {
    /* 精准 500 ms 周期（无累积漂移）：心跳指示 + 汇总多任务签到状态 */
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(500U));
    bsp_led_toggle(BSP_LED_0);

    EventBits_t bits = xEventGroupClearBits(s_health_eg, EVT_BIT_ALL);
    s_fsm_last_bits = bits;
    if ((bits & EVT_BIT_ALL) == EVT_BIT_ALL)
    {
      s_fsm_alive_cnt++;
    }
    else
    {
      s_fsm_miss_cnt++;
    }
  }
}

static void task_cli_entry(void *arg)
{
  (void)arg;

  for (;;)
  {
    /* 有串口输入立刻被 ISR 秒唤醒；无输入时每 100 ms 醒来签到一次证明存活 */
    (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100U));
    app_cli_poll();
    (void)xEventGroupSetBits(s_health_eg, EVT_BIT_CLI);
  }
}

/* ---------- 对外初始化、数据访问、ps 监控与故障钩子 ---------- */

void app_rtos_init(void)
{
  /* 1. 板级与外设业务初始化 */
  bsp_timer_us_init();
  bsp_uart_init();
  (void)drv_spi_flash_init();
  (void)app_adc_init();
  bsp_led_off(BSP_LED_0);
  bsp_led_off(BSP_LED_1);

  bsp_uart_printf("\r\n========================================\r\n");
  bsp_uart_printf("[f407-rtu] Boot OK! FreeRTOS starting...\r\n");
  bsp_uart_printf("========================================\r\n");
  app_cli_init();

  /* 2. 创建 RTOS 同步与通信原语 */
  s_uart_mutex = xSemaphoreCreateMutex();
  s_data_mutex = xSemaphoreCreateMutex();
  s_acq_queue = xQueueCreate(ACQ_QUEUE_DEPTH, sizeof(app_rtos_snapshot_t));
  s_health_eg = xEventGroupCreate();

  bsp_uart_set_tx_lock_hooks(rtos_uart_tx_lock, rtos_uart_tx_unlock);

  /* 3. 创建四个业务任务并挂接 ISR 唤醒回调 */
  (void)xTaskCreate(task_acq_entry, "task_acq", TASK_STACK_ACQ, NULL, TASK_PRIO_ACQ, &s_task_acq);
  (void)xTaskCreate(
      task_comm_entry, "task_comm", TASK_STACK_COMM, NULL, TASK_PRIO_COMM, &s_task_comm);
  (void)xTaskCreate(task_fsm_entry, "task_fsm", TASK_STACK_FSM, NULL, TASK_PRIO_FSM, &s_task_fsm);
  (void)xTaskCreate(task_cli_entry, "task_cli", TASK_STACK_CLI, NULL, TASK_PRIO_CLI, &s_task_cli);

  bsp_adc_set_notify_cb(rtos_adc_isr_notify);
  bsp_uart_set_rx_notify_cb(rtos_uart_rx_isr_notify);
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
  bsp_uart_printf("Task        State  Prio  Stack(B)  FreeMin(B)  PeakUse(B)\r\n");
  for (size_t i = 0U; i < sizeof(s_task_list) / sizeof(s_task_list[0]); i++)
  {
    TaskHandle_t h = *(s_task_list[i].handle_ptr);
    if (h == NULL)
    {
      continue;
    }
    uint32_t total_b = s_task_list[i].stack_words * (uint32_t)sizeof(StackType_t);
    uint32_t free_b =
        (uint32_t)uxTaskGetStackHighWaterMark(h) * (uint32_t)sizeof(StackType_t);
    uint32_t peak_b = (total_b >= free_b) ? (total_b - free_b) : 0U;

    bsp_uart_printf("%-11s %-5s  %2lu    %5lu     %5lu       %5lu\r\n",
                    s_task_list[i].name,
                    task_state_str(eTaskGetState(h)),
                    (unsigned long)s_task_list[i].prio,
                    (unsigned long)total_b,
                    (unsigned long)free_b,
                    (unsigned long)peak_b);
  }

  bsp_uart_printf("Heap(heap_4): total=%u B, free=%lu B, min_ever_free=%lu B\r\n",
                  (unsigned)configTOTAL_HEAP_SIZE,
                  (unsigned long)xPortGetFreeHeapSize(),
                  (unsigned long)xPortGetMinimumEverFreeHeapSize());

  if (s_acq_jitter.count > 0U)
  {
    bsp_uart_printf("Acq 20ms(us): n=%lu, last=%lu, min=%lu, max=%lu, max_jitter=%lu us\r\n",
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

  bsp_uart_printf("IPC & Health: q_rx=%lu q_drop=%lu | fsm_ok=%lu fsm_miss=%lu (bits=0x%lX)\r\n",
                  (unsigned long)s_queue_rx_cnt,
                  (unsigned long)s_queue_drop_cnt,
                  (unsigned long)s_fsm_alive_cnt,
                  (unsigned long)s_fsm_miss_cnt,
                  (unsigned long)s_fsm_last_bits);
  bsp_uart_printf("RTOS Hooks  : stack_overflow=%lu, malloc_fail=%lu\r\n",
                  (unsigned long)s_stack_ovr_cnt,
                  (unsigned long)s_malloc_fail_cnt);
}

void app_rtos_on_stack_overflow(const char *task_name)
{
  (void)task_name;
  s_stack_ovr_cnt++;
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
    /* 栈溢出致命错误：锁死现场便于仿真器定位 */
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
