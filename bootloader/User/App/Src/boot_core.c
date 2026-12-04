#include "boot_core.h"
#include "boot_flash.h"
#include "boot_meta.h"
#include "boot_meta_store.h"
#include "iwdg.h"
#include "main.h"
#include "usart.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* ==================== 常量定义 ==================== */
#define BL_BOOT_WAIT_MS         300U    /* 开机等待串口按 'b' 进救援壳窗口 */
#define BL_OTA_MAX_CHUNK        256U    /* 单帧 OTA 最大载荷字节数 */
#define BL_OTA_SOF0             0xAAU
#define BL_OTA_SOF1             0x55U
#define BL_OTA_BYTE_TIMEOUT_MS  1500U
#define BL_OTA_MAX_RETRIES      12U

#define BL_SRAM_START           0x20000000UL
#define BL_SRAM_END             0x20020000UL /* 128 KB 主 SRAM 末地址(_estack 允许等于此值) */
#define BL_CCM_START            0x10000000UL
#define BL_CCM_END              0x10010000UL /* 64 KB CCMRAM */

typedef void (*boot_entry_fn)(void);

/* ==================== 极简零堆 UART 输出与喂狗辅助 ==================== */
static void bl_feed_wdg(void)
{
    (void)HAL_IWDG_Refresh(&hiwdg);
}

static void bl_led_set(GPIO_TypeDef *port, uint16_t pin, bool on)
{
    /* LED0(PF9 红) / LED1(PF10 绿) 均为低电平点亮 */
    HAL_GPIO_WritePin(port, pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void bl_putc(char c)
{
    /* 只等发送数据寄存器空(TXE)即写入 DR, 避免 HAL_UART_Transmit 死等移位完成(TC)
     * 阻塞 87us 导致连续接收命令行时错过下一字节产生 ORE 溢出! */
    while ((huart1.Instance->SR & USART_SR_TXE) == 0UL)
    {
    }
    huart1.Instance->DR = (uint8_t)c;
}

static void bl_puts(const char *s)
{
    if (s == NULL)
    {
        return;
    }
    while (*s != '\0')
    {
        bl_putc(*s++);
    }
}

static void bl_put_u32(uint32_t val)
{
    char buf[12];
    int idx = 0;

    if (val == 0U)
    {
        bl_putc('0');
        return;
    }

    while (val > 0U)
    {
        buf[idx++] = (char)('0' + (val % 10U));
        val /= 10U;
    }

    while (idx > 0)
    {
        bl_putc(buf[--idx]);
    }
}

static void bl_put_hex32(uint32_t val)
{
    static const char hex[] = "0123456789ABCDEF";
    int shift;

    bl_puts("0x");
    for (shift = 28; shift >= 0; shift -= 4)
    {
        bl_putc(hex[(val >> (uint32_t)shift) & 0x0FUL]);
    }
}

static char bl_slot_char(uint32_t slot)
{
    return (slot == BOOT_SLOT_B) ? 'B' : 'A';
}

/* 轮询接收 1 字节(优先读 RXNE, 若同时伴随 ORE 则读 SR+DR 一并清错且不丢当前字节) */
static bool bl_getc_timeout(uint8_t *out_ch, uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();

    for (;;)
    {
        uint32_t sr = huart1.Instance->SR;

        if ((sr & USART_SR_RXNE) != 0UL)
        {
            *out_ch = (uint8_t)(huart1.Instance->DR & 0xFFUL);
            return true;
        }

        if ((sr & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) != 0UL)
        {
            volatile uint32_t dummy = huart1.Instance->DR;
            (void)dummy;
        }

        if ((HAL_GetTick() - start) >= timeout_ms)
        {
            return false;
        }

        bl_feed_wdg();
    }
}

static void bl_uart_flush_rx(void)
{
    uint8_t dump;
    while (bl_getc_timeout(&dump, 10U))
    {
    }
}

/* ==================== 复位原因只读解码 (不清除 CSR, 留给 App 再次读取) ==================== */
static void bl_print_reset_cause(void)
{
    uint32_t csr = RCC->CSR;

    bl_puts("[BL] Reset Cause: ");
    if ((csr & RCC_CSR_IWDGRSTF) != 0UL)
    {
        bl_puts("IWDG_WATCHDOG");
    }
    else if ((csr & RCC_CSR_WWDGRSTF) != 0UL)
    {
        bl_puts("WWDG");
    }
    else if ((csr & RCC_CSR_SFTRSTF) != 0UL)
    {
        bl_puts("SOFTWARE");
    }
    else if ((csr & RCC_CSR_PORRSTF) != 0UL)
    {
        bl_puts("POWER_ON");
    }
    else if ((csr & RCC_CSR_PINRSTF) != 0UL)
    {
        bl_puts("NRST_PIN");
    }
    else
    {
        bl_puts("OTHER");
    }
    bl_puts(" (CSR=");
    bl_put_hex32(csr);
    bl_puts(")\r\n");
}

/* ==================== 槽位固件合法性校验 ==================== */
static uint32_t bl_calc_flash_crc32(uint32_t addr, uint32_t size)
{
    uint32_t crc = 0UL;
    uint32_t offset = 0UL;

    while (offset < size)
    {
        uint32_t chunk = size - offset;
        if (chunk > 16384UL)
        {
            chunk = 16384UL;
        }
        crc = boot_crc32_update(crc, (const uint8_t *)(addr + offset), chunk);
        offset += chunk;
        bl_feed_wdg();
    }

    return crc;
}

bool boot_is_app_valid(uint32_t slot, uint32_t expected_size, uint32_t expected_crc)
{
    uint32_t slot_addr;
    uint32_t app_msp;
    uint32_t app_reset;
    bool msp_ok;
    bool reset_ok;

    if (slot >= BOOT_SLOT_COUNT)
    {
        return false;
    }

    slot_addr = boot_slot_to_addr(slot);
    app_msp   = *(volatile uint32_t *)(slot_addr);
    app_reset = *(volatile uint32_t *)(slot_addr + 4UL);

    /* 1) 主栈指针 MSP 必须 4 字节对齐且位于合法 SRAM / CCMRAM 区间 */
    msp_ok = ((app_msp & 0x3UL) == 0UL) &&
             (((app_msp >= BL_SRAM_START) && (app_msp <= BL_SRAM_END)) ||
              ((app_msp >= BL_CCM_START)  && (app_msp <= BL_CCM_END)));

    /* 2) Reset_Handler 最低位必须为 1 (Thumb 指令集) 且地址落在本槽位 Flash 范围内 */
    reset_ok = ((app_reset & 1UL) == 1UL) &&
               (app_reset >= slot_addr) &&
               (app_reset < (slot_addr + BOOT_SLOT_SIZE));

    if (!msp_ok || !reset_ok)
    {
        return false;
    }

    /* 3) 开发调试态(CRC=0xFFFFFFFF)只验向量表; 生产/OTA 写入态做整包 IEEE CRC32 校验 */
    if (expected_crc != BOOT_CRC_BYPASS_DEV)
    {
        uint32_t calc_crc;

        if ((expected_size == 0UL) || (expected_size > BOOT_SLOT_SIZE))
        {
            return false;
        }

        calc_crc = bl_calc_flash_crc32(slot_addr, expected_size);
        if (calc_crc != expected_crc)
        {
            bl_puts("[BL] Slot ");
            bl_putc(bl_slot_char(slot));
            bl_puts(" CRC mismatch! calc=");
            bl_put_hex32(calc_crc);
            bl_puts(" exp=");
            bl_put_hex32(expected_crc);
            bl_puts("\r\n");
            return false;
        }
    }

    return true;
}

/* ==================== 5 步安全跳转 (彻底清理运行现场) ==================== */
static void bl_jump_to_app(uint32_t slot)
{
    uint32_t slot_addr = boot_slot_to_addr(slot);
    uint32_t app_msp   = *(volatile uint32_t *)(slot_addr);
    uint32_t app_reset = *(volatile uint32_t *)(slot_addr + 4UL);
    uint32_t i;

    bl_puts("[BL] Jump -> Slot ");
    bl_putc(bl_slot_char(slot));
    bl_puts(" (addr=");
    bl_put_hex32(slot_addr);
    bl_puts(", MSP=");
    bl_put_hex32(app_msp);
    bl_puts(", PC=");
    bl_put_hex32(app_reset);
    bl_puts(")\r\n");

    /* 等待最后一帧日志彻底发出移位寄存器, 防止串口乱码 */
    while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) == RESET)
    {
    }

    /* 跳转前喂满看门狗, 给 App 完整 3 s 启动窗口 */
    bl_feed_wdg();
    bl_led_set(LED0_GPIO_Port, LED0_Pin, false);
    bl_led_set(LED1_GPIO_Port, LED1_Pin, false);

    /* Step 1: 关全局中断, 禁止清理期间发生任何中断抢占 */
    __disable_irq();

    /* Step 2: 停掉 SysTick 并清除挂起标志 */
    SysTick->CTRL = 0UL;
    SysTick->LOAD = 0UL;
    SysTick->VAL  = 0UL;
    SCB->ICSR     = SCB_ICSR_PENDSTCLR_Msk;

    /* Step 3: 关闭并清除所有 NVIC 外设中断使能与挂起位 */
    for (i = 0U; i < 8U; i++)
    {
        NVIC->ICER[i] = 0xFFFFFFFFUL;
        NVIC->ICPR[i] = 0xFFFFFFFFUL;
    }

    /* Step 4: 透传真实 RCC->CSR 后反初始化外设与时钟
     * 注: HAL_RCC_DeInit() 内部会置位 RCC_CSR_RMVF 清零硬件复位标志,
     * 先把 RCC->CSR 存入 CCMRAM 固定信箱, 让 App 也能准确解析上次复位原因! */
    *(volatile uint32_t *)BOOT_CSR_MAILBOX_ADDR = RCC->CSR;
    *(volatile uint32_t *)BOOT_CSR_MAGIC_ADDR   = BOOT_CSR_MAILBOX_MAGIC;

    (void)HAL_UART_DeInit(&huart1);
    (void)HAL_DeInit();
    (void)HAL_RCC_DeInit();

    /* Step 5: 重定向中断向量表 VTOR -> 切回 MSP -> 恢复中断使能(对齐硬复位状态) -> 跳转 */
    SCB->VTOR = slot_addr;
    __DSB();
    __ISB();

    __set_CONTROL(0UL);
    __set_MSP(app_msp);
    __DSB();
    __ISB();

    __enable_irq();

    ((boot_entry_fn)app_reset)();

    /* 正常永不执行到此处 */
    while (1)
    {
    }
}

/* ==================== 信息打印与字符串解析 ==================== */
static void bl_print_meta(const boot_meta_t *meta, uint8_t copy_idx)
{
    uint32_t s;

    bl_puts("[BL] Meta: copy=");
    if (copy_idx == BOOT_META_COPY_A)      { bl_putc('A'); }
    else if (copy_idx == BOOT_META_COPY_B) { bl_putc('B'); }
    else                                   { bl_puts("NONE"); }

    bl_puts(" seq=");
    bl_put_u32(meta->seq);
    bl_puts(" active=");
    bl_putc(bl_slot_char(meta->active_slot));
    bl_puts(" state=");
    bl_puts((meta->state == BOOT_STATE_PENDING_VERIFY) ? "PENDING_VERIFY" : "CONFIRMED");
    bl_puts(" trials=");
    bl_put_u32(meta->trials_left);
    bl_puts(" rollbacks=");
    bl_put_u32(meta->rollback_count);
    bl_puts("\r\n");

    for (s = 0U; s < BOOT_SLOT_COUNT; s++)
    {
        uint32_t addr = boot_slot_to_addr(s);
        uint32_t msp  = *(volatile uint32_t *)addr;
        uint32_t rst  = *(volatile uint32_t *)(addr + 4UL);

        bl_puts("  Slot ");
        bl_putc(bl_slot_char(s));
        bl_puts(" (");
        bl_put_hex32(addr);
        bl_puts("): size=");
        bl_put_u32(meta->slot_size[s]);
        bl_puts(" crc=");
        bl_put_hex32(meta->slot_crc32[s]);
        bl_puts(" MSP=");
        bl_put_hex32(msp);
        bl_puts(" RST=");
        bl_put_hex32(rst);
        bl_puts("\r\n");
    }
}

static bool bl_parse_u32_dec(const char *s, uint32_t *out)
{
    uint32_t val = 0U;

    if ((s == NULL) || (*s == '\0'))
    {
        return false;
    }

    while (*s != '\0')
    {
        if ((*s < '0') || (*s > '9'))
        {
            return false;
        }
        val = (val * 10U) + (uint32_t)(*s - '0');
        s++;
    }

    *out = val;
    return true;
}

static bool bl_parse_u32_hex(const char *s, uint32_t *out)
{
    uint32_t val = 0U;
    int digits = 0;

    if ((s == NULL) || (*s == '\0'))
    {
        return false;
    }

    if ((s[0] == '0') && ((s[1] == 'x') || (s[1] == 'X')))
    {
        s += 2;
    }

    while (*s != '\0')
    {
        uint32_t nib;
        if ((*s >= '0') && (*s <= '9'))      { nib = (uint32_t)(*s - '0'); }
        else if ((*s >= 'a') && (*s <= 'f')) { nib = (uint32_t)(*s - 'a' + 10); }
        else if ((*s >= 'A') && (*s <= 'F')) { nib = (uint32_t)(*s - 'A' + 10); }
        else                                 { return false; }

        val = (val << 4U) | nib;
        digits++;
        s++;
    }

    if ((digits == 0) || (digits > 8))
    {
        return false;
    }

    *out = val;
    return true;
}

static bool bl_parse_slot(const char *s, uint32_t *out_slot)
{
    if ((s == NULL) || (s[1] != '\0'))
    {
        return false;
    }

    if ((s[0] == 'a') || (s[0] == 'A'))
    {
        *out_slot = BOOT_SLOT_A;
        return true;
    }
    if ((s[0] == 'b') || (s[0] == 'B'))
    {
        *out_slot = BOOT_SLOT_B;
        return true;
    }

    return false;
}

/* ==================== 串口分包可靠 OTA 接收器 ==================== */
/*
 * 帧格式 (Little-Endian):
 *   [0xAA][0x55][seq:u16][len:u16][payload:1..256B][crc32:u32]
 *   其中 crc32 覆盖 [seq..payload] 共 (4 + len) 字节。
 * 应答单字节:
 *   'K' = 本帧写入成功; 'R' = 帧校验错/超时请重传; 'E' = Flash 硬件写入错误中止
 * 掉电安全保障:
 *   传输期间只擦写目标槽位, 绝不改动 BootMeta; 仅当全部字节收齐且整包 Flash CRC32
 *   校验完全一致后, 才原子提交 BootMeta(PENDING_VERIFY, trials=3) 并复位试跑!
 */
static void bl_cmd_ota(uint32_t target_slot, uint32_t total_size, uint32_t expected_crc)
{
    static uint8_t frame_buf[4U + BL_OTA_MAX_CHUNK + 4U];
    uint32_t slot_addr = boot_slot_to_addr(target_slot);
    uint32_t offset = 0UL;
    uint16_t expected_seq = 0U;
    uint32_t retry_cnt = 0U;
    uint32_t calc_crc;
    boot_meta_t meta;

    if ((total_size == 0UL) || (total_size > BOOT_SLOT_SIZE))
    {
        bl_puts("ERR_SIZE\r\n");
        return;
    }

    bl_puts("[BL] OTA target=Slot ");
    bl_putc(bl_slot_char(target_slot));
    bl_puts(" size=");
    bl_put_u32(total_size);
    bl_puts(" crc=");
    bl_put_hex32(expected_crc);
    bl_puts("\r\n[BL] Erasing slot sectors...\r\n");

    bl_led_set(LED0_GPIO_Port, LED0_Pin, true);  /* 红灯亮: 擦写中 */
    if (!boot_flash_erase_slot(target_slot))
    {
        bl_led_set(LED0_GPIO_Port, LED0_Pin, false);
        bl_puts("ERR_ERASE\r\n");
        return;
    }

    bl_uart_flush_rx();
    bl_puts("READY\r\n");

    while (offset < total_size)
    {
        uint8_t b = 0U;
        uint16_t seq;
        uint16_t len;
        uint32_t pkt_crc;
        uint32_t calc_pkt_crc;
        uint32_t i;
        bool rx_ok = true;

        /* 同步帧头 0xAA 0x55 */
        if (!bl_getc_timeout(&b, BL_OTA_BYTE_TIMEOUT_MS))
        {
            retry_cnt++;
            if (retry_cnt >= BL_OTA_MAX_RETRIES)
            {
                bl_puts("\r\nERR_TIMEOUT\r\n");
                return;
            }
            bl_putc('R');
            continue;
        }
        if (b != BL_OTA_SOF0)
        {
            continue;
        }
        if (!bl_getc_timeout(&b, 200U) || (b != BL_OTA_SOF1))
        {
            continue;
        }

        /* 读 seq(2B) + len(2B) */
        for (i = 0U; i < 4U; i++)
        {
            if (!bl_getc_timeout(&frame_buf[i], 300U))
            {
                rx_ok = false;
                break;
            }
        }
        if (!rx_ok)
        {
            bl_putc('R');
            continue;
        }

        seq = (uint16_t)((uint16_t)frame_buf[0] | ((uint16_t)frame_buf[1] << 8U));
        len = (uint16_t)((uint16_t)frame_buf[2] | ((uint16_t)frame_buf[3] << 8U));

        if ((len == 0U) || (len > BL_OTA_MAX_CHUNK) || ((offset + len) > total_size))
        {
            bl_uart_flush_rx();
            bl_putc('R');
            continue;
        }

        /* 读 payload(len) + crc32(4B) */
        for (i = 0U; i < ((uint32_t)len + 4U); i++)
        {
            if (!bl_getc_timeout(&frame_buf[4U + i], 300U))
            {
                rx_ok = false;
                break;
            }
        }
        if (!rx_ok)
        {
            bl_putc('R');
            continue;
        }

        memcpy(&pkt_crc, &frame_buf[4U + len], sizeof(pkt_crc));
        calc_pkt_crc = boot_crc32_calc(frame_buf, (size_t)(4U + len));
        if (pkt_crc != calc_pkt_crc)
        {
            bl_putc('R');
            continue;
        }

        /* 若上次 ACK 丢包导致上位机重发上一帧, 直接回 'K' 不重复写 Flash */
        if ((expected_seq > 0U) && (seq == (uint16_t)(expected_seq - 1U)))
        {
            bl_putc('K');
            continue;
        }

        if (seq != expected_seq)
        {
            bl_putc('R');
            continue;
        }

        if (!boot_flash_write(slot_addr + offset, &frame_buf[4], len))
        {
            bl_putc('E');
            bl_puts("\r\nERR_FLASH_WRITE\r\n");
            return;
        }

        offset += len;
        expected_seq++;
        retry_cnt = 0U;

        /* 绿灯随帧翻转, 直观看到写入进度 */
        HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
        bl_putc('K');
    }

    /* 整包回读 Flash 计算总 CRC32 复验 */
    calc_crc = bl_calc_flash_crc32(slot_addr, total_size);
    if (calc_crc != expected_crc)
    {
        bl_puts("\r\nERR_CRC calc=");
        bl_put_hex32(calc_crc);
        bl_puts(" exp=");
        bl_put_hex32(expected_crc);
        bl_puts("\r\n");
        return;
    }

    /* 仅在 100% 写入并校验通过后, 原子更新 BootMeta 切槽试跑 */
    (void)boot_meta_load(&meta, NULL);
    meta.slot_size[target_slot]  = total_size;
    meta.slot_crc32[target_slot] = expected_crc;
    meta.active_slot             = target_slot;
    meta.state                   = BOOT_STATE_PENDING_VERIFY;
    meta.trials_left             = BOOT_DEFAULT_TRIALS;

    if (!boot_meta_save(&meta))
    {
        bl_puts("\r\nERR_META_SAVE\r\n");
        return;
    }

    bl_led_set(LED0_GPIO_Port, LED0_Pin, false);
    bl_puts("\r\nDONE_REBOOT\r\n");
    while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) == RESET)
    {
    }
    NVIC_SystemReset();
}

/* ==================== 救援命令行 (Rescue Shell) ==================== */
static void bl_print_help(void)
{
    bl_puts("\r\n[BL] Rescue Commands:\r\n"
            "  help                          - Show commands\r\n"
            "  info                          - Show BootMeta & Slot headers\r\n"
            "  boot [a|b]                    - Jump to active (or given) slot\r\n"
            "  switch <a|b> [pending]        - Switch active slot in BootMeta\r\n"
            "  devcrc <a|b>                  - Bypass CRC for ST-Link debug\r\n"
            "  erase <a|b>                   - Erase Slot A or Slot B\r\n"
            "  ota <a|b> <size> <crc32_hex>  - Framed UART OTA into target slot\r\n"
            "  reboot                        - System software reset\r\n");
}

static void bl_exec_line(char *line)
{
    char *argv[5];
    int argc = 0;
    char *p = line;
    boot_meta_t meta;
    uint8_t copy_idx = BOOT_META_COPY_NONE;

    while ((*p != '\0') && (argc < 5))
    {
        while ((*p == ' ') || (*p == '\t'))
        {
            p++;
        }
        if (*p == '\0')
        {
            break;
        }
        argv[argc++] = p;
        while ((*p != '\0') && (*p != ' ') && (*p != '\t'))
        {
            p++;
        }
        if (*p != '\0')
        {
            *p++ = '\0';
        }
    }

    if (argc == 0)
    {
        return;
    }

    if (strcmp(argv[0], "help") == 0)
    {
        bl_print_help();
    }
    else if (strcmp(argv[0], "info") == 0)
    {
        (void)boot_meta_load(&meta, &copy_idx);
        bl_print_meta(&meta, copy_idx);
    }
    else if (strcmp(argv[0], "reboot") == 0)
    {
        bl_puts("[BL] Rebooting...\r\n");
        while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) == RESET)
        {
        }
        NVIC_SystemReset();
    }
    else if (strcmp(argv[0], "boot") == 0)
    {
        uint32_t slot;
        (void)boot_meta_load(&meta, NULL);
        if (argc >= 2)
        {
            if (!bl_parse_slot(argv[1], &slot))
            {
                bl_puts("Usage: boot [a|b]\r\n");
                return;
            }
        }
        else
        {
            slot = meta.active_slot;
        }

        if (boot_is_app_valid(slot, meta.slot_size[slot], meta.slot_crc32[slot]))
        {
            bl_jump_to_app(slot);
        }
        else
        {
            bl_puts("[BL] Target slot invalid!\r\n");
        }
    }
    else if (strcmp(argv[0], "switch") == 0)
    {
        uint32_t slot;
        if ((argc < 2) || !bl_parse_slot(argv[1], &slot))
        {
            bl_puts("Usage: switch <a|b> [pending]\r\n");
            return;
        }
        (void)boot_meta_load(&meta, NULL);
        meta.active_slot = slot;
        if ((argc >= 3) && (strcmp(argv[2], "pending") == 0))
        {
            meta.state       = BOOT_STATE_PENDING_VERIFY;
            meta.trials_left = BOOT_DEFAULT_TRIALS;
        }
        else
        {
            meta.state       = BOOT_STATE_CONFIRMED;
            meta.trials_left = 0U;
        }
        if (boot_meta_save(&meta))
        {
            bl_puts("[BL] BootMeta updated.\r\n");
        }
        else
        {
            bl_puts("[BL] BootMeta save FAILED!\r\n");
        }
    }
    else if (strcmp(argv[0], "devcrc") == 0)
    {
        uint32_t slot;
        if ((argc < 2) || !bl_parse_slot(argv[1], &slot))
        {
            bl_puts("Usage: devcrc <a|b>\r\n");
            return;
        }
        (void)boot_meta_load(&meta, NULL);
        meta.slot_size[slot]  = 0U;
        meta.slot_crc32[slot] = BOOT_CRC_BYPASS_DEV;
        if (boot_meta_save(&meta))
        {
            bl_puts("[BL] Slot ");
            bl_putc(bl_slot_char(slot));
            bl_puts(" CRC set to DEV_BYPASS (0xFFFFFFFF).\r\n");
        }
        else
        {
            bl_puts("[BL] Save failed!\r\n");
        }
    }
    else if (strcmp(argv[0], "erase") == 0)
    {
        uint32_t slot;
        if ((argc < 2) || !bl_parse_slot(argv[1], &slot))
        {
            bl_puts("Usage: erase <a|b>\r\n");
            return;
        }
        bl_puts("[BL] Erasing Slot ");
        bl_putc(bl_slot_char(slot));
        bl_puts("...\r\n");
        if (boot_flash_erase_slot(slot))
        {
            bl_puts("[BL] Erase OK.\r\n");
        }
        else
        {
            bl_puts("[BL] Erase FAILED!\r\n");
        }
    }
    else if (strcmp(argv[0], "ota") == 0)
    {
        uint32_t slot;
        uint32_t size;
        uint32_t crc;
        if ((argc < 4) ||
            !bl_parse_slot(argv[1], &slot) ||
            !bl_parse_u32_dec(argv[2], &size) ||
            !bl_parse_u32_hex(argv[3], &crc))
        {
            bl_puts("Usage: ota <a|b> <size_dec> <crc32_hex>\r\n");
            return;
        }
        bl_cmd_ota(slot, size, crc);
    }
    else
    {
        bl_puts("Unknown cmd. Type 'help'.\r\n");
    }
}

static void bl_rescue_shell(void)
{
    char line[96];
    size_t len = 0U;
    uint32_t last_blink = HAL_GetTick();

    bl_print_help();
    bl_puts("bl> ");

    while (1)
    {
        uint8_t ch;

        if ((HAL_GetTick() - last_blink) >= 250U)
        {
            last_blink = HAL_GetTick();
            HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);
        }

        if (!bl_getc_timeout(&ch, 50U))
        {
            continue;
        }

        if ((ch == '\r') || (ch == '\n'))
        {
            bl_puts("\r\n");
            line[len] = '\0';
            if (len > 0U)
            {
                bl_exec_line(line);
                len = 0U;
            }
            bl_puts("bl> ");
        }
        else if ((ch == '\b') || (ch == 0x7FU))
        {
            if (len > 0U)
            {
                len--;
                bl_puts("\b \b");
            }
        }
        else if ((ch >= 0x20U) && (ch <= 0x7EU))
        {
            if (len < (sizeof(line) - 1U))
            {
                line[len++] = (char)ch;
                bl_putc((char)ch);
            }
        }
    }
}

/* ==================== Bootloader 主决策流程 ==================== */
static bool bl_check_rescue_trigger(void)
{
    volatile uint32_t *mailbox = (volatile uint32_t *)BOOT_RESCUE_MAILBOX_ADDR;
    uint32_t start;

    /* 1) App 软复位请求进入救援/OTA 模式 */
    if (*mailbox == BOOT_RESCUE_MAILBOX_MAGIC)
    {
        *mailbox = 0UL;
        bl_puts("[BL] Soft-reset mailbox -> Rescue Shell\r\n");
        return true;
    }

    /* 2) 上电按住 KEY0 (PE4 低电平) 强制进救援壳 */
    if (HAL_GPIO_ReadPin(KEY0_GPIO_Port, KEY0_Pin) == GPIO_PIN_RESET)
    {
        HAL_Delay(20U);
        if (HAL_GPIO_ReadPin(KEY0_GPIO_Port, KEY0_Pin) == GPIO_PIN_RESET)
        {
            bl_puts("[BL] KEY0 held -> Rescue Shell\r\n");
            return true;
        }
    }

    /* 3) 300 ms 窗口内串口收到 'b'/'B' 进救援壳 */
    bl_puts("[BL] Press 'b' (or hold KEY0) for Rescue Shell...\r\n");
    start = HAL_GetTick();
    while ((HAL_GetTick() - start) < BL_BOOT_WAIT_MS)
    {
        uint8_t ch = 0U;
        if (bl_getc_timeout(&ch, 20U))
        {
            if ((ch == 'b') || (ch == 'B'))
            {
                bl_puts("[BL] UART 'b' -> Rescue Shell\r\n");
                return true;
            }
        }
    }

    return false;
}

void boot_core_run(void)
{
    boot_meta_t meta;
    uint8_t copy_idx = BOOT_META_COPY_NONE;
    uint32_t fallback_slot;

    /* 调试器暂停时冻结 IWDG, 避免单步调试被看门狗踢复位 */
    __HAL_DBGMCU_FREEZE_IWDG();
    bl_feed_wdg();

    bl_led_set(LED1_GPIO_Port, LED1_Pin, true);  /* 绿灯亮: Bootloader 正在引导 */
    bl_led_set(LED0_GPIO_Port, LED0_Pin, false);

    bl_puts("\r\n========================================\r\n");
    bl_puts("[BL] f407-rtu A/B Bootloader v1.0\r\n");
    bl_print_reset_cause();

    /* 首次空白片自动初始化默认 Meta (默认指向 Slot A, 开发态跳过 CRC) */
    if (!boot_meta_load(&meta, &copy_idx))
    {
        bl_puts("[BL] Fresh BootMeta -> Init default (Slot A, DEV_BYPASS)\r\n");
        (void)boot_meta_save(&meta);
        (void)boot_meta_load(&meta, &copy_idx);
    }
    bl_print_meta(&meta, copy_idx);

    if (bl_check_rescue_trigger())
    {
        bl_rescue_shell();
    }

    /* ==================== 核心 A/B 状态机与自动回滚 ==================== */
    if (meta.state == BOOT_STATE_PENDING_VERIFY)
    {
        if (meta.trials_left > 0U)
        {
            bl_puts("[BL] Pending verify: trial ");
            bl_put_u32((BOOT_DEFAULT_TRIALS - meta.trials_left) + 1U);
            bl_puts("/");
            bl_put_u32(BOOT_DEFAULT_TRIALS);
            bl_puts(" on Slot ");
            bl_putc(bl_slot_char(meta.active_slot));
            bl_puts("\r\n");

            /* 先原子扣减剩余试跑次数再跳转, 防止新固件死机时无限重试 */
            meta.trials_left   -= 1U;
            meta.last_boot_slot = meta.active_slot;
            (void)boot_meta_save(&meta);

            if (boot_is_app_valid(meta.active_slot,
                                  meta.slot_size[meta.active_slot],
                                  meta.slot_crc32[meta.active_slot]))
            {
                bl_jump_to_app(meta.active_slot);
            }

            bl_puts("[BL] Pending slot corrupted -> immediate rollback!\r\n");
        }
        else
        {
            bl_puts("[BL] Trials exhausted (0 left) -> AUTO ROLLBACK!\r\n");
        }

        /* 触发自动回滚至另一槽位并恢复 CONFIRMED */
        fallback_slot = boot_other_slot(meta.active_slot);
        bl_puts("[BL] *** ROLLBACK: Slot ");
        bl_putc(bl_slot_char(meta.active_slot));
        bl_puts(" -> Slot ");
        bl_putc(bl_slot_char(fallback_slot));
        bl_puts(" ***\r\n");

        meta.active_slot     = fallback_slot;
        meta.state           = BOOT_STATE_CONFIRMED;
        meta.trials_left     = 0U;
        meta.last_boot_slot  = fallback_slot;
        meta.rollback_count += 1U;
        (void)boot_meta_save(&meta);
    }

    /* 正常 CONFIRMED 引导 */
    if (boot_is_app_valid(meta.active_slot,
                          meta.slot_size[meta.active_slot],
                          meta.slot_crc32[meta.active_slot]))
    {
        bl_jump_to_app(meta.active_slot);
    }

    /* 主槽损坏时尝试紧急降级到备用槽 */
    fallback_slot = boot_other_slot(meta.active_slot);
    bl_puts("[BL] Active slot invalid, trying fallback Slot ");
    bl_putc(bl_slot_char(fallback_slot));
    bl_puts("...\r\n");

    if (boot_is_app_valid(fallback_slot,
                          meta.slot_size[fallback_slot],
                          meta.slot_crc32[fallback_slot]))
    {
        meta.active_slot     = fallback_slot;
        meta.state           = BOOT_STATE_CONFIRMED;
        meta.trials_left     = 0U;
        meta.last_boot_slot  = fallback_slot;
        meta.rollback_count += 1U;
        (void)boot_meta_save(&meta);
        bl_jump_to_app(fallback_slot);
    }

    /* 双槽均无合法固件: 进入救援命令行 */
    bl_puts("[BL] No valid App in Slot A or B -> Rescue Shell!\r\n");
    bl_rescue_shell();
}
