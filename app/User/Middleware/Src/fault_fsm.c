#include "fault_fsm.h"
#include <stddef.h>
#include <string.h>

static void enter_state(fault_fsm_t *fsm, fault_fsm_state_t next)
{
  fsm->state = next;
  fsm->state_elapsed_ms = 0U;
  fsm->safe_output = (next != FAULT_FSM_RUN);
}

void fault_fsm_init(fault_fsm_t *fsm, const fault_fsm_cfg_t *cfg)
{
  if (fsm == NULL)
  {
    return;
  }
  memset(fsm, 0, sizeof(*fsm));

  if (cfg != NULL)
  {
    fsm->cfg = *cfg;
  }
  else
  {
    fsm->cfg.backoff_ms = 1500U;
    fsm->cfg.recover_ms = 1000U;
    fsm->cfg.max_retries = 3U;
  }

  enter_state(fsm, FAULT_FSM_INIT);
}

void fault_fsm_finish_init(fault_fsm_t *fsm, bool self_test_ok)
{
  if (fsm == NULL || fsm->state != FAULT_FSM_INIT)
  {
    return;
  }

  if (self_test_ok)
  {
    fsm->active_mask = FAULT_BIT_NONE;
    fsm->retry_count = 0U;
    fsm->latched = false;
    enter_state(fsm, FAULT_FSM_RUN);
  }
  else
  {
    fsm->active_mask |= FAULT_BIT_SELF_TEST;
    fsm->latched = true;
    fsm->total_faults++;
    enter_state(fsm, FAULT_FSM_FAULT);
  }
}

void fault_fsm_report(
    fault_fsm_t *fsm,
    uint32_t fault_bits,
    bool auto_recoverable)
{
  if (fsm == NULL || fault_bits == FAULT_BIT_NONE)
  {
    return;
  }

  fsm->active_mask |= fault_bits;
  if (auto_recoverable)
  {
    fsm->auto_clear_mask |= fault_bits;
  }
  else
  {
    fsm->auto_clear_mask &= ~fault_bits;
  }

  if (fsm->state == FAULT_FSM_RUN)
  {
    fsm->retry_count = 0U;
    fsm->latched = false;
    fsm->total_faults++;
    enter_state(fsm, FAULT_FSM_FAULT);
  }
}

void fault_fsm_clear_source(fault_fsm_t *fsm, uint32_t fault_bits)
{
  if (fsm == NULL)
  {
    return;
  }
  fsm->active_mask &= ~fault_bits;
  fsm->auto_clear_mask &= ~fault_bits;
}

void fault_fsm_manual_clear(fault_fsm_t *fsm)
{
  if (fsm == NULL)
  {
    return;
  }
  fsm->active_mask = FAULT_BIT_NONE;
  fsm->auto_clear_mask = FAULT_BIT_NONE;
  fsm->retry_count = 0U;
  fsm->latched = false;
  enter_state(fsm, FAULT_FSM_RUN);
}

bool fault_fsm_tick(fault_fsm_t *fsm, uint32_t elapsed_ms)
{
  if (fsm == NULL)
  {
    return false;
  }

  fault_fsm_state_t prev = fsm->state;
  fsm->state_elapsed_ms += elapsed_ms;

  switch (fsm->state)
  {
  case FAULT_FSM_INIT:
  case FAULT_FSM_RUN:
    break;

  case FAULT_FSM_FAULT:
    /* 已锁死时停留安全态，等待人工确认清除 */
    if (fsm->latched)
    {
      break;
    }

    if (fsm->state_elapsed_ms >= fsm->cfg.backoff_ms)
    {
      if (fsm->retry_count < fsm->cfg.max_retries)
      {
        fsm->retry_count++;
        enter_state(fsm, FAULT_FSM_RECOVER);
      }
      else
      {
        /* 重试次数耗尽，锁死在 FAULT 安全态 */
        fsm->latched = true;
      }
    }
    break;

  case FAULT_FSM_RECOVER:
    if (fsm->state_elapsed_ms >= fsm->cfg.recover_ms)
    {
      /* 模拟瞬态故障源在自愈重初始化后自动消退 */
      uint32_t cleared = fsm->active_mask & fsm->auto_clear_mask;
      fsm->active_mask &= ~cleared;
      fsm->auto_clear_mask &= ~cleared;

      if (fsm->active_mask == FAULT_BIT_NONE)
      {
        fsm->retry_count = 0U;
        fsm->latched = false;
        fsm->total_recovers++;
        enter_state(fsm, FAULT_FSM_RUN);
      }
      else
      {
        /* 持久故障源依然存在：若已用完最大重试次数则直接锁死 */
        if (fsm->retry_count >= fsm->cfg.max_retries)
        {
          fsm->latched = true;
        }
        enter_state(fsm, FAULT_FSM_FAULT);
      }
    }
    break;

  default:
    enter_state(fsm, FAULT_FSM_FAULT);
    fsm->latched = true;
    break;
  }

  return (fsm->state != prev);
}

const char *fault_fsm_state_str(fault_fsm_state_t state)
{
  switch (state)
  {
  case FAULT_FSM_INIT:
    return "INIT";
  case FAULT_FSM_RUN:
    return "RUN";
  case FAULT_FSM_FAULT:
    return "FAULT";
  case FAULT_FSM_RECOVER:
    return "RECOVER";
  default:
    return "UNKNOWN";
  }
}
