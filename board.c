#include "arm.h"
#include "chassis.h"
#include "firmware.h"
#include "gimbal.h"
#include "stm32h723xx.h"

#include <string.h>

/*
 * DM-MC02 (STM32H723VGT6) Board Support Package — 520 MHz Unified Firmware
 *
 * Clock Tree (HSE = 24 MHz, VOS0, LDO supply):
 *   PLL1: M=6 (4 MHz ref, RGE_2), N=130 (VCO=520 MHz), P=1 -> SYSCLK = 520 MHz
 *   HCLK (AXI/AHB) = SYSCLK / 2 = 260 MHz (FLASH 3WS, WRHIGHFREQ = 2)
 *   APB1/APB2/APB3/APB4 = HCLK / 2 = 130 MHz
 *   PLL2: M=5 (4.8 MHz ref, RGE_2), N=100 (VCO=480 MHz), Q=6 -> FDCAN = 80 MHz
 *   UART5 (PD2 AF8, PCLK1 = 130 MHz): 100,000 bps 8E1 -> BRR = 1300 exact
 *
 * Shared FDCAN Message RAM (SRAMCAN_BASE = 0x4000AC00, 10 KB):
 *   FDCAN1 (PD0/PD1 AF9, Classic CAN 1 Mbps): RXF0 @ +0x0000 (32x16B), TXB0 @ +0x0200 (1x16B)
 *   FDCAN2 (PB5/PB6 AF9, CAN FD 1M/5M):       RXF0 @ +0x2000 (16x24B), TXB0 @ +0x2400 (1x24B)
 */

#define CAN1_RX_BASE    (SRAMCAN_BASE + 0x0000U)
#define CAN1_TX_BASE    (SRAMCAN_BASE + 0x0200U)
#define CAN2_RX_BASE    (SRAMCAN_BASE + 0x2000U)
#define CAN2_TX_BASE    (SRAMCAN_BASE + 0x2400U)

volatile RemoteControl rc;
volatile SysStatus sys_status;

static uint8_t  rc_rx_buf[32];
static uint8_t  rc_rx_len;
static bool     rc_frame_bad;
static uint32_t rc_pol_ticks;
static uint32_t rc_pol_errors;

static bool wait_bits(volatile uint32_t *reg, uint32_t mask, uint32_t want)
{
    for (uint32_t n = 0; n < 4000000U; ++n) {
        if ((*reg & mask) == want) return true;
    }
    return false;
}

uint32_t board_cycles(void)
{
    return DWT->CYCCNT;
}

void board_kick_wdg(void)
{
    IWDG1->KR = 0xAAAAU;
}

bool board_pc14_is_on(void)
{
    return (GPIOC->ODR & (1U << 14)) != 0U;
}

/* ==================== CAN1 (Classic CAN 1 Mbps, Gimbal) ==================== */

static bool fdcan1_configure(void)
{
    /* PD0 = FDCAN1_RX (AF9), PD1 = FDCAN1_TX (AF9); preserve PD2 (UART5_RX) */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIODEN;
    (void)RCC->AHB4ENR;
    GPIOD->AFR[0]  = (GPIOD->AFR[0] & ~0x000000FFU) | 0x00000099U;
    GPIOD->OTYPER &= ~0x0003U;
    GPIOD->OSPEEDR = (GPIOD->OSPEEDR & ~0x0000000FU) | 0x0000000AU;
    GPIOD->PUPDR   = (GPIOD->PUPDR & ~0x0000000FU) | 0x00000005U;
    GPIOD->MODER   = (GPIOD->MODER & ~0x0000000FU) | 0x0000000AU;

    FDCAN1->CCCR = FDCAN_CCCR_INIT;
    if (!wait_bits(&FDCAN1->CCCR, FDCAN_CCCR_INIT | FDCAN_CCCR_CSA, FDCAN_CCCR_INIT)) return false;
    FDCAN1->CCCR = FDCAN_CCCR_INIT | FDCAN_CCCR_CCE;
    if (!wait_bits(&FDCAN1->CCCR, 3U, 3U)) return false;

    /* 80 MHz kernel -> 1 Mbps Classic CAN, 75% sample point (same as gimbal_goto.py) */
    FDCAN1->NBTP  = 0x0E011C09U;
    FDCAN1->GFC   = 0x0000000BU;
    FDCAN1->SIDFC = 0U;
    FDCAN1->XIDFC = 0U;
    FDCAN1->RXF0C = 0x00200000U; /* 32 slots @ +0x0000 */
    FDCAN1->RXF1C = 0U;
    FDCAN1->RXESC = 0U;          /* 8-byte data field (4 words per slot) */
    FDCAN1->TXBC  = 0x00010200U; /* 1 dedicated TX buffer @ +0x0200 */
    FDCAN1->TXESC = 0U;
    FDCAN1->IE    = 0U;
    FDCAN1->IR    = 0x3FFFFFFFU;

    /* Zero FDCAN1 Message RAM region */
    volatile uint32_t *ram = (volatile uint32_t *)CAN1_RX_BASE;
    for (unsigned i = 0; i < (0x210U / 4U); ++i) ram[i] = 0U;

    /* Classic CAN, DAR=1 (arbitration retry handled in can1_tx), normal mode */
    FDCAN1->CCCR = FDCAN_CCCR_DAR;
    return wait_bits(&FDCAN1->CCCR, 0x3FFU, FDCAN_CCCR_DAR);
}

void can1_reinit(void)
{
    sys_status.can1_ready = fdcan1_configure() ? 1U : 0U;
}

bool can1_bus_ok(void)
{
    uint32_t psr = FDCAN1->PSR;
    return !(FDCAN1->CCCR & FDCAN_CCCR_INIT) && !(psr & FDCAN_PSR_BO) && !(psr & FDCAN_PSR_EP);
}

uint32_t can1_ecr(void) { return FDCAN1->ECR; }
uint32_t can1_psr(void) { return FDCAN1->PSR; }

bool can1_rx_pop(Can1Frame *out)
{
    uint32_t fs = FDCAN1->RXF0S;
    if ((fs & FDCAN_RXF0S_F0FL) == 0U) return false;
    uint32_t idx = (fs >> 8) & 0x3FU;
    if (idx >= 32U) {
        FDCAN1->RXF0A = idx & 0x1FU;
        return false;
    }
    volatile const uint32_t *slot = (volatile const uint32_t *)CAN1_RX_BASE + idx * 4U;
    uint32_t w0 = slot[0], w1 = slot[1], w2 = slot[2], w3 = slot[3];
    FDCAN1->RXF0A = idx;
    __DSB();

    if ((w0 & 0x60000000U) != 0U) return false; /* skip ext/RTR */
    if ((w1 & 0x00300000U) != 0U) return false; /* skip FDF/BRS */
    out->cid = (w0 >> 18) & 0x7FFU;
    out->dlc = (uint8_t)((w1 >> 16) & 0xFU);
    memcpy(out->data, &w2, 4);
    memcpy(out->data + 4, &w3, 4);
    return true;
}

bool can1_tx(uint32_t std_id, uint8_t dlc, uint32_t w2, uint32_t w3, uint32_t *retries_out)
{
    if ((FDCAN1->CCCR & FDCAN_CCCR_INIT) || (FDCAN1->PSR & FDCAN_PSR_BO)) return false;

    volatile uint32_t *tx = (volatile uint32_t *)CAN1_TX_BASE;
    for (uint32_t attempt = 0; attempt < 8U; ++attempt) {
        if (FDCAN1->TXBRP & 1U) {
            FDCAN1->TXBCR = 1U;
            uint32_t t0 = DWT->CYCCNT;
            while ((FDCAN1->TXBRP & 1U) && (uint32_t)(DWT->CYCCNT - t0) < 200U * SYSCLK_MHZ) {}
            if (FDCAN1->TXBRP & 1U) return false;
        }
        tx[0] = (std_id & 0x7FFU) << 18;
        tx[1] = ((uint32_t)dlc & 0xFU) << 16;
        tx[2] = w2;
        tx[3] = w3;
        __DSB();
        FDCAN1->TXBAR = 1U;
        __DSB();

        uint32_t t0 = DWT->CYCCNT;
        while ((FDCAN1->TXBRP & 1U) != 0U) {
            board_kick_wdg();
            if ((uint32_t)(DWT->CYCCNT - t0) >= 350U * SYSCLK_MHZ) {
                FDCAN1->TXBCR = 1U;
                break;
            }
        }
        if ((FDCAN1->TXBTO & 1U) != 0U) return true;

        /* If ACK error (LEC==3, unplugged bus), don't waste retries */
        if ((FDCAN1->PSR & 7U) == 3U) return false;

        if (retries_out) (*retries_out)++;
        uint32_t tb = DWT->CYCCNT;
        while ((uint32_t)(DWT->CYCCNT - tb) < 70U * SYSCLK_MHZ) {
            board_kick_wdg();
        }
    }
    return false;
}

/* ==================== CAN2 (CAN FD 1M/5M, 7-Axis Arm) ==================== */

static bool fdcan2_configure(void)
{
    /* PB5 = FDCAN2_RX (AF9), PB6 = FDCAN2_TX (AF9) */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN;
    (void)RCC->AHB4ENR;

    FDCAN2->CCCR = FDCAN_CCCR_INIT;
    if (!wait_bits(&FDCAN2->CCCR, FDCAN_CCCR_INIT | FDCAN_CCCR_CSA, FDCAN_CCCR_INIT)) return false;
    FDCAN2->CCCR = FDCAN_CCCR_INIT | FDCAN_CCCR_CCE;
    if (!wait_bits(&FDCAN2->CCCR, 3U, 3U)) return false;

    /* 80 MHz kernel -> 1 Mbps arbitration / 5 Mbps data, 75% sample point, TDC enabled */
    FDCAN2->NBTP  = 0x0E011C09U;
    FDCAN2->DBTP  = 0x00800A33U;
    FDCAN2->TDCR  = 0x00000C00U;
    FDCAN2->GFC   = 3U;
    FDCAN2->SIDFC = 0U;
    FDCAN2->XIDFC = 0U;
    FDCAN2->RXF0C = 0x00102000U; /* 16 slots @ +0x2000 */
    FDCAN2->RXF1C = 0U;
    FDCAN2->RXESC = 2U;          /* 16-byte data field (6 words per slot) */
    FDCAN2->TXBC  = 0x00012400U; /* 1 dedicated TX buffer @ +0x2400 */
    FDCAN2->TXESC = 2U;
    FDCAN2->IE    = 0U;
    FDCAN2->IR    = 0x3FFFFFFFU;
    FDCAN2->CCCR  = 0x343U;      /* FDOE | BRSE | DAR | CCE | INIT */

    GPIOB->AFR[0]  = (GPIOB->AFR[0] & ~0x0FF00000U) | 0x09900000U;
    GPIOB->OTYPER &= ~0x60U;
    GPIOB->OSPEEDR |= 0x3C00U;
    GPIOB->PUPDR   = (GPIOB->PUPDR & ~0x3C00U) | 0x400U;
    GPIOB->MODER   = (GPIOB->MODER & ~0x3C00U) | 0x2800U;

    FDCAN2->CCCR = 0x340U;       /* FDOE | BRSE | DAR, normal mode */
    return wait_bits(&FDCAN2->CCCR, 0x3FFU, 0x340U);
}

void can2_reinit(void)
{
    sys_status.can2_ready = fdcan2_configure() ? 1U : 0U;
}

bool can2_bus_ok(void)
{
    return !(FDCAN2->CCCR & FDCAN_CCCR_INIT) && !(FDCAN2->PSR & FDCAN_PSR_BO);
}

void can2_flush_rx(void)
{
    for (unsigned k = 0; k < 16U; ++k) {
        uint32_t fs = FDCAN2->RXF0S;
        if (!(fs & FDCAN_RXF0S_F0FL)) break;
        uint32_t idx = (fs >> 8) & 63U;
        if (idx >= 16U) break;
        FDCAN2->RXF0A = idx;
    }
    FDCAN2->IR = 0x3FFFFFFFU;
}

Can2Reply can2_exchange(uint8_t id, uint32_t tx_id, uint8_t len, const uint8_t *data,
                        uint8_t reply[16], uint32_t timeout_us)
{
    if ((FDCAN2->CCCR & FDCAN_CCCR_INIT) || (FDCAN2->PSR & FDCAN_PSR_BO)) {
        return REPLY_ERROR;
    }
    if (FDCAN2->TXBRP & 1U) {
        FDCAN2->TXBCR = 1U;
        uint32_t t0 = DWT->CYCCNT;
        while (FDCAN2->TXBRP & 1U) {
            if ((uint32_t)(DWT->CYCCNT - t0) >= 200U * SYSCLK_MHZ) return REPLY_ERROR;
        }
    }
    can2_flush_rx();

    volatile uint32_t *tx = (volatile uint32_t *)CAN2_TX_BASE;
    tx[0] = (tx_id > 0x7FFU) ? (0x40000000U | tx_id) : (tx_id << 18);
    tx[1] = 0x300000U | ((len == 16U ? 10U : (uint32_t)len) << 16);
    uint32_t words[4] = {0};
    memcpy(words, data, len == 16U ? 16U : 8U);
    tx[2] = words[0];
    tx[3] = words[1];
    if (len == 16U) {
        tx[4] = words[2];
        tx[5] = words[3];
    }
    __DSB();
    uint32_t start = DWT->CYCCNT;
    FDCAN2->TXBAR = 1U;
    __DSB();
    uint32_t timeout = timeout_us * SYSCLK_MHZ;

    for (;;) {
        uint32_t now = DWT->CYCCNT;
        if (FDCAN2->PSR & FDCAN_PSR_BO) return REPLY_ERROR;
        if ((uint32_t)(now - start) >= timeout) {
            if (FDCAN2->TXBRP & 1U) FDCAN2->TXBCR = 1U;
            return REPLY_MISSING;
        }
        if ((FDCAN2->TXBRP & 1U) || !(FDCAN2->TXBTO & 1U)) continue;
        uint32_t fs = FDCAN2->RXF0S;
        if (!(fs & FDCAN_RXF0S_F0FL)) continue;
        uint32_t idx = (fs >> 8) & 63U;
        if (idx >= 16U) {
            can2_flush_rx();
            continue;
        }
        volatile const uint32_t *rx = (volatile const uint32_t *)CAN2_RX_BASE + idx * 6U;
        uint32_t h = rx[0], fmt = (rx[1] >> 16) & 63U;
        uint32_t payload[4] = { rx[2], rx[3], 0, 0 };
        if (id > 4U) payload[2] = rx[4];
        if (id == 7U) payload[3] = rx[5];
        FDCAN2->RXF0A = idx;
        FDCAN2->IR = FDCAN_IR_RF0N;
        __DSB();

        bool match = (id <= 4U)
            ? ((h >> 18) == (16U + id) && fmt == 0x38U)
            : (id == 7U ? (h == 0x40020700U && fmt == 0x3AU)
                        : (h == (0x40010000U | ((uint32_t)id << 8)) && fmt == 0x39U));
        if (!match) continue;

        memcpy(reply, payload, sizeof(payload));
        return REPLY_OK;
    }
}

bool can2_stop_axis(uint8_t id, uint8_t reply[12], bool *replied_out)
{
    board_kick_wdg();
    if (replied_out) *replied_out = false;
    if ((FDCAN2->CCCR & FDCAN_CCCR_INIT) || (FDCAN2->PSR & FDCAN_PSR_BO)) return false;

    uint32_t started = DWT->CYCCNT;
    if (FDCAN2->TXBRP & 1U) {
        FDCAN2->TXBCR = 1U;
        while (FDCAN2->TXBRP & 1U) {
            if ((uint32_t)(DWT->CYCCNT - started) >= 300U * SYSCLK_MHZ) return false;
        }
    }
    can2_flush_rx();

    volatile uint32_t *tx = (volatile uint32_t *)CAN2_TX_BASE;
    if (id <= 4U) {
        tx[0] = (uint32_t)id << 18;
        tx[1] = 0x380000U;
        tx[2] = 0xFFFFFFFFU;
        tx[3] = 0xFDFFFFFFU;
    } else {
        tx[0] = 0x40018000U | id;
        tx[1] = 0x320000U;
        tx[2] = 0x00000B01U;
        tx[3] = 0U;
    }
    __DSB();
    uint32_t sent_at = DWT->CYCCNT;
    FDCAN2->TXBAR = 1U;
    __DSB();

    bool sent = false;
    while ((uint32_t)(DWT->CYCCNT - sent_at) < 350U * SYSCLK_MHZ) {
        if (FDCAN2->TXBRP & 1U) continue;
        if (FDCAN2->TXBTO & 1U) { sent = true; break; }
        if (FDCAN2->TXBCF & 1U) return false;
    }
    if (!sent) return false;

    while ((uint32_t)(DWT->CYCCNT - sent_at) < 550U * SYSCLK_MHZ) {
        uint32_t fs = FDCAN2->RXF0S;
        if (!(fs & FDCAN_RXF0S_F0FL)) continue;
        uint32_t idx = (fs >> 8) & 63U;
        if (idx >= 16U) break;
        volatile const uint32_t *rx = (volatile const uint32_t *)CAN2_RX_BASE + idx * 6U;
        uint32_t h = rx[0], fmt = (rx[1] >> 16) & 63U;
        uint32_t payload[3] = { rx[2], rx[3], 0 };
        if (id > 4U) payload[2] = rx[4];
        FDCAN2->RXF0A = idx;
        __DSB();

        const uint8_t *b = (const uint8_t *)payload;
        bool match = (id <= 4U)
            ? ((h >> 18) == (16U + id) && fmt == 0x38U && (b[0] & 15U) == id)
            : (h == (0x40010000U | ((uint32_t)id << 8)) && fmt == 0x39U && b[0] == 0x0BU);
        if (!match) continue;

        memcpy(reply, b, 12);
        if (replied_out) *replied_out = true;
        return (id <= 4U) ? (b[0] == id) : (b[1] == 1U && b[2] == 0U);
    }
    return false;
}

/* ==================== UART5 DR16 / SBUS Receiver ==================== */

static int16_t rc_clamp(int32_t v)
{
    if (v > 660) return 660;
    if (v < -660) return -660;
    return (int16_t)v;
}

static uint8_t sbus_to_switch(uint16_t val, bool inv)
{
    if (val < 700U) return inv ? RC_SWITCH_DOWN : RC_SWITCH_UP;
    if (val > 1350U) return inv ? RC_SWITCH_UP : RC_SWITCH_DOWN;
    return RC_SWITCH_MID;
}

static bool rc_decode_dbus(const uint8_t b[18])
{
    uint16_t c0 = (uint16_t)(((uint16_t)b[0] | ((uint16_t)b[1] << 8)) & 0x07FFU);
    uint16_t c1 = (uint16_t)((((uint16_t)b[1] >> 3) | ((uint16_t)b[2] << 5)) & 0x07FFU);
    uint16_t c2 = (uint16_t)((((uint16_t)b[2] >> 6) | ((uint16_t)b[3] << 2) | ((uint16_t)b[4] << 10)) & 0x07FFU);
    uint16_t c3 = (uint16_t)((((uint16_t)b[4] >> 1) | ((uint16_t)b[5] << 7)) & 0x07FFU);
    uint8_t  s2 = (uint8_t)((b[5] >> 4) & 0x03U);
    uint8_t  s1 = (uint8_t)((b[5] >> 6) & 0x03U);
    uint16_t wheel = (uint16_t)(((uint16_t)b[16] | ((uint16_t)b[17] << 8)) & 0x07FFU);

    if (c0 < 344U || c0 > 1704U || c1 < 344U || c1 > 1704U ||
        c2 < 344U || c2 > 1704U || c3 < 344U || c3 > 1704U ||
        s1 < 1U || s1 > 3U || s2 < 1U || s2 > 3U ||
        (wheel != 0U && (wheel < 344U || wheel > 1704U))) {
        return false;
    }

    rc.ch[0] = rc_clamp((int32_t)c0 - 1024);
    rc.ch[1] = rc_clamp((int32_t)c1 - 1024);
    rc.ch[2] = rc_clamp((int32_t)c2 - 1024);
    rc.ch[3] = rc_clamp((int32_t)c3 - 1024);
    rc.ch[4] = wheel ? rc_clamp((int32_t)wheel - 1024) : 0;
    rc.s1 = s1;
    rc.s2 = s2;
    rc.last_len = 18U;
    rc.proto = 1U;
    rc.flags = 0U;
    rc.sbus[0] = c0;
    rc.sbus[1] = c1;
    rc.sbus[2] = c2;
    rc.sbus[3] = c3;
    rc.sbus[4] = wheel;
    rc.last_tick = sys_status.tick;
    rc.online = 1U;
    __DMB();
    rc.frames++;
    return true;
}

static bool rc_decode_sbus(const uint8_t b[25])
{
    if (b[0] != 0x0FU || (b[24] != 0x00U && (b[24] & 0x0FU) != 0x04U)) {
        return false;
    }
    uint8_t flags = b[23];
    rc.flags = flags;
    rc.last_len = 25U;
    if (flags & 0x08U) return false; /* SBUS failsafe */

    uint16_t ch[16];
    ch[0]  = (uint16_t)(((uint16_t)b[1]  | ((uint16_t)b[2]  << 8)) & 0x07FFU);
    ch[1]  = (uint16_t)((((uint16_t)b[2]  >> 3) | ((uint16_t)b[3]  << 5)) & 0x07FFU);
    ch[2]  = (uint16_t)((((uint16_t)b[3]  >> 6) | ((uint16_t)b[4]  << 2) | ((uint16_t)b[5]  << 10)) & 0x07FFU);
    ch[3]  = (uint16_t)((((uint16_t)b[5]  >> 1) | ((uint16_t)b[6]  << 7)) & 0x07FFU);
    ch[4]  = (uint16_t)((((uint16_t)b[6]  >> 4) | ((uint16_t)b[7]  << 4)) & 0x07FFU);
    ch[5]  = (uint16_t)((((uint16_t)b[7]  >> 7) | ((uint16_t)b[8]  << 1) | ((uint16_t)b[9]  << 9)) & 0x07FFU);
    ch[6]  = (uint16_t)((((uint16_t)b[9]  >> 2) | ((uint16_t)b[10] << 6)) & 0x07FFU);
    ch[7]  = (uint16_t)((((uint16_t)b[10] >> 5) | ((uint16_t)b[11] << 3)) & 0x07FFU);
    ch[8]  = (uint16_t)(((uint16_t)b[12] | ((uint16_t)b[13] << 8)) & 0x07FFU);
    ch[9]  = (uint16_t)((((uint16_t)b[13] >> 3) | ((uint16_t)b[14] << 5)) & 0x07FFU);
    ch[10] = (uint16_t)((((uint16_t)b[14] >> 6) | ((uint16_t)b[15] << 2) | ((uint16_t)b[16] << 10)) & 0x07FFU);
    ch[11] = (uint16_t)((((uint16_t)b[16] >> 1) | ((uint16_t)b[17] << 7)) & 0x07FFU);
    ch[12] = (uint16_t)((((uint16_t)b[17] >> 4) | ((uint16_t)b[18] << 4)) & 0x07FFU);
    ch[13] = (uint16_t)((((uint16_t)b[18] >> 7) | ((uint16_t)b[19] << 1) | ((uint16_t)b[20] << 9)) & 0x07FFU);
    ch[14] = (uint16_t)((((uint16_t)b[20] >> 2) | ((uint16_t)b[21] << 6)) & 0x07FFU);
    ch[15] = (uint16_t)((((uint16_t)b[21] >> 5) | ((uint16_t)b[22] << 3)) & 0x07FFU);

    for (unsigned i = 0; i < 16U; ++i) rc.sbus[i] = ch[i];

    rc.ch[0] = rc_clamp((int32_t)ch[0] - 1024);
    rc.ch[1] = rc_clamp((int32_t)ch[1] - 1024);
    rc.ch[2] = rc_clamp((int32_t)ch[3] - 1024);
    rc.ch[3] = rc_clamp((int32_t)ch[2] - 1024);
    rc.ch[4] = rc_clamp((int32_t)ch[6] - 1024);

    uint8_t s1_idx = rc.s1_ch < 16U ? rc.s1_ch : 4U;
    uint8_t s2_idx = rc.s2_ch < 16U ? rc.s2_ch : 5U;
    rc.s1 = sbus_to_switch(ch[s1_idx], (rc.sw_inv & 2U) != 0U);
    rc.s2 = sbus_to_switch(ch[s2_idx], (rc.sw_inv & 1U) != 0U);
    rc.proto = 2U;
    rc.last_tick = sys_status.tick;
    rc.online = 1U;
    __DMB();
    rc.frames++;
    return true;
}

void UART5_IRQHandler(void)
{
    for (unsigned n = 0; n < 32U; ++n) {
        uint32_t isr = UART5->ISR;
        if (!(isr & USART_ISR_RXNE_RXFNE)) break;
        if (isr & (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE)) {
            rc_frame_bad = true;
            UART5->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
        }
        uint8_t byte = (uint8_t)(UART5->RDR & 0xFFU);
        if (rc_rx_len < sizeof(rc_rx_buf)) {
            rc_rx_buf[rc_rx_len++] = byte;
        } else {
            rc_frame_bad = true;
        }
    }
    uint32_t isr = UART5->ISR;
    if (isr & (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE)) {
        rc_frame_bad = true;
        UART5->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
    }
    if (isr & USART_ISR_IDLE) {
        UART5->ICR = USART_ICR_IDLECF;
        bool ok = false;
        if (!rc_frame_bad) {
            if (rc_rx_len == 18U)      ok = rc_decode_dbus(rc_rx_buf);
            else if (rc_rx_len == 25U) ok = rc_decode_sbus(rc_rx_buf);
        }
        if (!ok && (rc_rx_len > 0U || rc_frame_bad)) {
            rc.errors++;
            if (!rc.online) rc.last_len = rc_rx_len;
        }
        rc_rx_len = 0U;
        rc_frame_bad = false;
    }
}

void board_rc_set_rxinv(uint8_t inv)
{
    NVIC_DisableIRQ(UART5_IRQn);
    UART5->CR1 &= ~USART_CR1_UE;
    if (inv) UART5->CR2 |= USART_CR2_RXINV;
    else     UART5->CR2 &= ~USART_CR2_RXINV;
    UART5->ICR = 0xFFFFFFFFU;
    rc_rx_len = 0U;
    rc_frame_bad = false;
    rc.rx_inv = inv ? 1U : 0U;
    UART5->CR1 |= USART_CR1_UE;
    NVIC_EnableIRQ(UART5_IRQn);
}

static void rc_supervise_tick(void)
{
    if (rc.online) {
        if ((uint32_t)(sys_status.tick - rc.last_tick) > RC_TIMEOUT_TICKS) {
            rc.online = 0U;
            rc.s1 = 0U;
            rc.s2 = 0U;
            for (unsigned i = 0; i < 5U; ++i) rc.ch[i] = 0;
            rc_pol_ticks = 0U;
            rc_pol_errors = rc.errors;
        } else {
            rc_pol_ticks = 0U;
            rc_pol_errors = rc.errors;
        }
    } else if (++rc_pol_ticks >= RC_POLARITY_TICKS) {
        if (rc.rx_inv) {
            board_rc_set_rxinv(0U);
        } else if (rc.errors != rc_pol_errors) {
            board_rc_set_rxinv(1U);
        }
        rc_pol_errors = rc.errors;
        rc_pol_ticks = 0U;
    }
}

static RcMode rc_compute_mode(void)
{
    if (!rc.online) return RC_MODE_SAFE_HOLD;
    if (rc.s1 == RC_SWITCH_UP) {
        /* 左上：控制机械臂 (右上原位保持, 右中/右下控制六个末端自由度) */
        if (rc.s2 == RC_SWITCH_MID)  return RC_MODE_ARM_DOF1;
        if (rc.s2 == RC_SWITCH_DOWN) return RC_MODE_ARM_DOF2;
        return RC_MODE_ARM_HOLD;
    }
    if (rc.s1 == RC_SWITCH_MID) {
        /* 左中：控制云台 (右上安全档原位保持, 右中控制云台) */
        if (rc.s2 == RC_SWITCH_MID)  return RC_MODE_GIMBAL_CTRL;
        return RC_MODE_GIMBAL_SAFE;
    }
    if (rc.s1 == RC_SWITCH_DOWN) {
        /* 左下：控制底盘 (右上安全, 右中使能) */
        if (rc.s2 == RC_SWITCH_MID)  return RC_MODE_CHASSIS_CTRL;
        return RC_MODE_CHASSIS_SAFE;
    }
    return RC_MODE_SAFE_HOLD;
}

static void power_and_rc_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOCEN | RCC_AHB4ENR_GPIODEN;
    (void)RCC->AHB4ENR;

    /* PC14 = CAN1 24V power enable, PC15 = 5V RC receiver power enable (PC13 untouched) */
    GPIOC->BSRR = GPIO_BSRR_BS14 | GPIO_BSRR_BS15;
    GPIOC->OTYPER &= ~(GPIO_OTYPER_OT14 | GPIO_OTYPER_OT15);
    GPIOC->OSPEEDR &= ~(GPIO_OSPEEDR_OSPEED14 | GPIO_OSPEEDR_OSPEED15);
    GPIOC->PUPDR &= ~(GPIO_PUPDR_PUPD14 | GPIO_PUPDR_PUPD15);
    GPIOC->MODER = (GPIOC->MODER & ~(GPIO_MODER_MODE14 | GPIO_MODER_MODE15)) |
                   GPIO_MODER_MODE14_0 | GPIO_MODER_MODE15_0;

    /* PD2 = UART5_RX (AF8), pull-up */
    GPIOD->AFR[0]  = (GPIOD->AFR[0] & ~(0xFU << 8)) | (8U << 8);
    GPIOD->OSPEEDR = (GPIOD->OSPEEDR & ~(3U << 4)) | (2U << 4);
    GPIOD->PUPDR   = (GPIOD->PUPDR & ~(3U << 4)) | (1U << 4);
    GPIOD->MODER   = (GPIOD->MODER & ~(3U << 4)) | (2U << 4);

    /* UART5: PCLK1 = 130 MHz -> 100,000 bps exact with BRR = 1300, 8E1 (M0=1 + PCE=1), RX FIFO */
    RCC->APB1LENR |= RCC_APB1LENR_UART5EN;
    (void)RCC->APB1LENR;
    RCC->APB1LRSTR |= RCC_APB1LRSTR_UART5RST;
    RCC->APB1LRSTR &= ~RCC_APB1LRSTR_UART5RST;
    UART5->CR1 = 0U;
    UART5->CR2 = 0U;
    UART5->CR3 = (2U << USART_CR3_RXFTCFG_Pos) | USART_CR3_RXFTIE;
    UART5->BRR = PCLK1_MHZ * 10U; /* 1300 exact for 100 kbps */
    UART5->ICR = 0xFFFFFFFFU;
    rc_rx_len = 0U;
    rc_frame_bad = false;
    rc.rx_inv = 0U;
    rc.s1_ch = 4U;
    rc.s2_ch = 5U;
    rc.sw_inv = 0U;
    UART5->CR1 = USART_CR1_FIFOEN | USART_CR1_M0 | USART_CR1_PCE | USART_CR1_IDLEIE | USART_CR1_RE;
    UART5->CR1 |= USART_CR1_UE;
    NVIC_SetPriority(UART5_IRQn, 4U);
    NVIC_EnableIRQ(UART5_IRQn);
}

/* ==================== 520 MHz System Clock Init ==================== */

static bool clock_init_520mhz(void)
{
    /* Enable Cortex-M7 I-Cache (keeps 520 MHz Flash execution fast; DTCM data needs no D-Cache) */
    SCB_EnableICache();

    /* STM32H723 VOS0: PWR->D3CR.VOS[1:0] = 0b00 (up to 550 MHz with LDO supply) */
    PWR->D3CR &= ~PWR_D3CR_VOS;
    (void)PWR->D3CR;
    if (!wait_bits(&PWR->D3CR, PWR_D3CR_VOSRDY, PWR_D3CR_VOSRDY)) return false;
    if (!wait_bits(&PWR->CSR1, PWR_CSR1_ACTVOSRDY, PWR_CSR1_ACTVOSRDY)) return false;

    /* Enable HSE 24 MHz */
    RCC->CR |= RCC_CR_HSEON;
    if (!wait_bits(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY)) return false;

    /* Configure bus prescalers BEFORE switching SYSCLK:
     *   D1CPRE = /1 (SYSCLK = 520 MHz)
     *   HPRE   = /2 (HCLK   = 260 MHz <= 275 MHz max)
     *   APB1/2/3/4 = /2 (130 MHz <= 137.5 MHz max)
     */
    RCC->D1CFGR = RCC_D1CFGR_D1CPRE_DIV1 | RCC_D1CFGR_HPRE_DIV2 | RCC_D1CFGR_D1PPRE_DIV2;
    RCC->D2CFGR = RCC_D2CFGR_D2PPRE1_DIV2 | RCC_D2CFGR_D2PPRE2_DIV2;
    RCC->D3CFGR = RCC_D3CFGR_D3PPRE_DIV2;

    /* PLL1: HSE 24 MHz / 6 = 4 MHz (RGE_2), * 130 = 520 MHz VCO, / 1 = 520 MHz SYSCLK
     * PLL2: HSE 24 MHz / 5 = 4.8 MHz (RGE_2), * 100 = 480 MHz VCO, / 6 = 80 MHz FDCAN
     */
    RCC->PLLCKSELR = RCC_PLLCKSELR_PLLSRC_HSE | (6U << 4) | (5U << 12) | (32U << 20);
    RCC->PLLCFGR   = RCC_PLLCFGR_DIVP1EN | RCC_PLLCFGR_PLL1RGE_2 |
                     RCC_PLLCFGR_DIVQ2EN | RCC_PLLCFGR_PLL2RGE_2;
    RCC->PLL1FRACR = 0U;
    RCC->PLL1DIVR  = ((130U - 1U) << 0) | ((1U - 1U) << 9) | ((4U - 1U) << 16) | ((2U - 1U) << 24);
    RCC->PLL2FRACR = 0U;
    RCC->PLL2DIVR  = 0x01050263U;

    RCC->CR |= RCC_CR_PLL1ON | RCC_CR_PLL2ON;
    uint32_t ready_bits = RCC_CR_PLL1RDY | RCC_CR_PLL2RDY;
    if (!wait_bits(&RCC->CR, ready_bits, ready_bits)) return false;

    /* FLASH wait states for HCLK = 260 MHz @ VOS0: 3 WS + WRHIGHFREQ = 2 (RM0468 Table 17) */
    uint32_t want_acr = FLASH_ACR_LATENCY_3WS | FLASH_ACR_WRHIGHFREQ_1;
    FLASH->ACR = want_acr;
    if ((FLASH->ACR & (FLASH_ACR_LATENCY | FLASH_ACR_WRHIGHFREQ)) != want_acr) return false;

    /* Switch SYSCLK to PLL1 (520 MHz) */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL1;
    if (!wait_bits(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL1)) return false;

    SystemCoreClockUpdate();
    if (SystemCoreClock != SYSCLK_MHZ * 1000000U) return false;

    /* Enable DWT cycle counter @ 520 MHz */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55U;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __DSB();
    __ISB();
    return (DWT->CYCCNT != 0U);
}

void HardFault_Handler(void) { NVIC_SystemReset(); }
void NMI_Handler(void)       { NVIC_SystemReset(); }

void _init(void)
{
    SCB->VTOR = FLASH_BASE;
    __DSB();
    __ISB();
}

int main(void)
{
    memset((void *)&sys_status, 0, sizeof(sys_status));
    sys_status.magic   = FW_MAGIC;
    sys_status.version = FW_VERSION;
    sys_status.reset_flags = RCC->RSR;
    RCC->RSR = RCC_RSR_RMVF;

    bool cold = (sys_status.reset_flags & RCC_RSR_PORRSTF) &&
                !(sys_status.reset_flags & (RCC_RSR_SFTRSTF | RCC_RSR_IWDG1RSTF |
                                            RCC_RSR_WWDG1RSTF | RCC_RSR_LPWRRSTF));

    if (!clock_init_520mhz()) {
        for (;;) __NOP();
    }
    sys_status.sysclk_hz = SystemCoreClock;

    /* IWDG ~100 ms timeout (LSI 32 kHz / 32 = 1 kHz, RLR = 99) */
    IWDG1->KR = 0xCCCCU;
    IWDG1->KR = 0x5555U;
    IWDG1->PR = 3U;
    IWDG1->RLR = 99U;
    if (!wait_bits(&IWDG1->SR, 7U, 0U)) {
        for (;;) __NOP();
    }
    board_kick_wdg();

    /* Power enables (PC14 CAN1 24V, PC15 5V RC) + UART5 DR16/SBUS */
    power_and_rc_init();

    /* Select PLL2Q (80 MHz) as shared FDCAN kernel clock and reset FDCAN block once */
    RCC->D2CCIP1R = (RCC->D2CCIP1R & ~RCC_D2CCIP1R_FDCANSEL) | RCC_D2CCIP1R_FDCANSEL_1;
    RCC->APB1HENR |= RCC_APB1HENR_FDCANEN;
    (void)RCC->APB1HENR;
    RCC->APB1HRSTR |= RCC_APB1HRSTR_FDCANRST;
    RCC->APB1HRSTR &= ~RCC_APB1HRSTR_FDCANRST;

    sys_status.can1_ready = fdcan1_configure() ? 1U : 0U;
    sys_status.can2_ready = fdcan2_configure() ? 1U : 0U;

    /* Wait for motor power-up settle (1.5 s cold boot, 150 ms warm reset) */
    {
        uint32_t wait_start = DWT->CYCCNT;
        uint32_t wait_cycles = (cold ? 1500000U : 150000U) * SYSCLK_MHZ;
        while ((uint32_t)(DWT->CYCCNT - wait_start) < wait_cycles) {
            board_kick_wdg();
        }
    }

    can2_flush_rx();
    gimbal_init();
    chassis_init();
    arm_init();

    uint32_t cycle_start = DWT->CYCCNT;
    for (;;) {
        board_kick_wdg();
        uint32_t tick = ++sys_status.tick;

        /* Optional SWD maintenance commands */
        if (sys_status.cmd_arm_release) {
            sys_status.cmd_arm_release = 0U;
            arm_request_release();
        }
        if (sys_status.cmd_gimbal_release) {
            sys_status.cmd_gimbal_release = 0U;
            gimbal_request_disable();
        }
        if (sys_status.cmd_arm_recover) {
            sys_status.cmd_arm_recover = 0U;
            arm_request_recover();
        }
        if (sys_status.cmd_gimbal_recover) {
            sys_status.cmd_gimbal_recover = 0U;
            gimbal_request_recover();
        }

        rc_supervise_tick();
        RcMode mode = rc_compute_mode();
        sys_status.rc_mode = (uint32_t)mode;

        /* Independent subsystems: CAN1 Gimbal (125 Hz staggered) + CAN2 Arm (500 Hz + 100 Hz IK) */
        if (sys_status.can1_ready) {
            gimbal_tick(tick, mode);
        }
        if (sys_status.can2_ready) {
            arm_tick(tick, mode);
        }

        uint32_t elapsed = DWT->CYCCNT - cycle_start;
        sys_status.last_loop_cycles = elapsed;
        if (elapsed > sys_status.max_loop_cycles) {
            sys_status.max_loop_cycles = elapsed;
        }
        board_kick_wdg();

        if (elapsed >= LOOP_CYCLES) {
            cycle_start = DWT->CYCCNT;
        } else {
            while ((uint32_t)(DWT->CYCCNT - cycle_start) < LOOP_CYCLES) {}
            cycle_start += LOOP_CYCLES;
        }
    }
}
