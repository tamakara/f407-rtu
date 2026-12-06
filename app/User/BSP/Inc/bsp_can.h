#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdbool.h>
#include <stdint.h>

/* Step 5: CAN 2.0B (500 kbps) 硬件掩码过滤 + 非阻塞 Bus-Off 自恢复驱动 */

#define BSP_CAN_RX_FILTER_ID   0x200U /* 仅接收标准帧 0x200 ~ 0x20F */
#define BSP_CAN_RX_FILTER_MASK 0x7F0U /* 高 7 位精确匹配，低 4 位通配 */

typedef struct
{
  uint32_t std_id;
  uint8_t dlc;
  uint8_t data[8];
  uint32_t rx_tick_ms;
} bsp_can_frame_t;

typedef enum
{
  BSP_CAN_REC_NORMAL = 0,
  BSP_CAN_REC_WAIT_BACKOFF,
  BSP_CAN_REC_VERIFYING
} bsp_can_rec_state_t;

typedef enum
{
  BSP_CAN_EVT_NONE = 0,
  BSP_CAN_EVT_BUS_OFF,
  BSP_CAN_EVT_RECOVERED
} bsp_can_event_t;

typedef struct
{
  bool initialized;
  bool filter_strict;
  bsp_can_rec_state_t rec_state;

  /* 实时 CAN1->ESR 错误状态寄存器字段 */
  uint32_t esr_raw;
  uint8_t tec;
  uint8_t rec;
  uint8_t lec;
  bool ewgf;
  bool epvf;
  bool boff;

  /* 收发与恢复统计 */
  uint32_t tx_ok_cnt;
  uint32_t tx_fail_cnt;
  uint32_t tx_mb_full_cnt;
  uint32_t rx_ok_cnt;
  uint32_t rx_drop_cnt;
  uint32_t err_irq_cnt;
  uint32_t bus_off_cnt;
  uint32_t rec_ok_cnt;
  uint32_t rec_retry_cnt;
  uint32_t last_down_ms;  /* 从触发 Bus-Off 到总线恢复的总离线时长 (ms) */
  uint32_t last_clear_us; /* 从成功退出 Init 到硬件 128x11 隐性位恢复的耗时 (us) */
} bsp_can_stats_t;

bool bsp_can_init(void);
bool bsp_can_set_filter_strict(bool strict);
bool bsp_can_send_std(uint32_t std_id, const uint8_t *data, uint8_t dlc);
bool bsp_can_pop_rx(bsp_can_frame_t *out);
bsp_can_event_t bsp_can_poll_recovery(void);
bool bsp_can_is_bus_off(void);
void bsp_can_get_stats(bsp_can_stats_t *out);
const char *bsp_can_lec_str(uint8_t lec);
const char *bsp_can_rec_state_str(bsp_can_rec_state_t state);

#endif /* BSP_CAN_H */
