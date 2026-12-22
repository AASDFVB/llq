#include "stm32f4xx_hal.h"
#include "follower.h"
#include "can_tx.h"
#include "can_abort.h"
#include "uart_stream.h"
#include <string.h>
static CAN_HandleTypeDef can[2];
static follower_t app;
static can_tx_t tx;
#ifdef FOLLOWER_BOOT_GRAVITY
/* CAN2 has four axes (J3..J6) but only three TX mailboxes. Queueing is
 * required so the fourth axis is not dropped on every control tick. */
#define BOOT_CAN_QUEUE 64u
#define BOOT_CAN_MAX_AGE_MS 20u
typedef struct {
    uint16_t id;
    uint8_t data[8];
    uint32_t queued;
} boot_can_frame_t;
static boot_can_frame_t boot_queue[2][BOOT_CAN_QUEUE];
static uint8_t boot_head[2], boot_tail[2];
static uint32_t boot_can_drops;
#endif
static void diagnostic_masks(void)
{
    if (can_diagnostics.first.magic == CAN_DIAG_MAGIC) return;
    uint32_t seen = 0;
    for (unsigned i = 0; i < AXES; ++i) if (app.axis[i].seen) seen |= 1u << i;
    can_diagnostics.first.seen_mask = seen;
    can_diagnostics.first.enabled_mask = app.enabled;
}
static can_tx_status_t tx_status(unsigned b)
{
    can_tx_status_t r = {can[b].Instance->TSR, can[b].Instance->ESR, can[b].Instance->RF0R};
    return r;
}
static void tx_ack(unsigned b, uint32_t mask) { can[b].Instance->TSR = mask; }
static void tx_abort(unsigned b)
{
    LLQ_CAN_ABORT_ALL(can[b].Instance->TSR);
}
static bool tx_submit(unsigned b, uint16_t id, const uint8_t *data, unsigned *mailbox)
{
    CAN_TxHeaderTypeDef h = {0};
    h.StdId = id; h.IDE = CAN_ID_STD; h.RTR = CAN_RTR_DATA; h.DLC = 8;
    uint32_t box;
    if (HAL_CAN_AddTxMessage(&can[b], &h, data, &box) != HAL_OK) return false;
    for (*mailbox = 0; *mailbox < 3; ++*mailbox) if (box & (1u << *mailbox)) return true;
    return false;
}
#ifndef FOLLOWER_BOOT_GRAVITY
static void bus_fault(unsigned b, unsigned reason, uint32_t now)
{
    diagnostic_masks();
    can_tx_record_fault(&tx, b, UINT32_MAX, 2, reason, 0, now);
    follower_transport_fault(&app);
}
#endif
static void fatal(void)
{
    __disable_irq();
    while (1)
    {
    }
}
static bool enqueue(uint8_t bus, uint16_t id, const uint8_t*d)
{
    diagnostic_masks();
#ifdef FOLLOWER_BOOT_GRAVITY
    if (bus<1 || bus>2) return false;
    unsigned b=bus-1u, next=(boot_head[b]+1u)%BOOT_CAN_QUEUE;
    if (next==boot_tail[b]) {
        ++boot_can_drops;
        return false;
    }
    boot_queue[b][boot_head[b]].id=id;
    memcpy(boot_queue[b][boot_head[b]].data,d,8);
    boot_queue[b][boot_head[b]].queued=HAL_GetTick();
    boot_head[b]=(uint8_t)next;
    return true;
#else
    return can_tx_enqueue(&tx, bus, id, d, HAL_GetTick());
#endif
}
static uint32_t drops(void)
{
#ifdef FOLLOWER_BOOT_GRAVITY
    return boot_can_drops;
#else
    return 0u;
#endif
}
static void clear(void)
{
#ifdef FOLLOWER_BOOT_GRAVITY
    for (unsigned b=0;b<2;++b) {
        boot_head[b]=boot_tail[b]=0;
        tx_abort(b);
    }
#else
    can_tx_cancel(&tx);
#endif
}
#ifdef FOLLOWER_BOOT_GRAVITY
static void boot_can_service(uint32_t now)
{
    for (unsigned b=0;b<2;++b) {
        while (boot_head[b]!=boot_tail[b]) {
            boot_can_frame_t *f=&boot_queue[b][boot_tail[b]];
            if ((uint32_t)(now-f->queued)>BOOT_CAN_MAX_AGE_MS) {
                boot_tail[b]=(uint8_t)((boot_tail[b]+1u)%BOOT_CAN_QUEUE);
                ++boot_can_drops;
                continue;
            }
            CAN_TxHeaderTypeDef h = {0};
            uint32_t box = 0;
            h.StdId = f->id; h.IDE = CAN_ID_STD; h.RTR = CAN_RTR_DATA; h.DLC = 8;
            if (HAL_CAN_AddTxMessage(&can[b], &h, f->data, &box) != HAL_OK)
                break;
            boot_tail[b]=(uint8_t)((boot_tail[b]+1u)%BOOT_CAN_QUEUE);
        }
    }
}
#endif
void SysTick_Handler(void)
{
    HAL_IncTick();
}
static void clock_init(void)
{
    RCC_OscInitTypeDef o = {
        0
    };
    RCC_ClkInitTypeDef c = {
        0
    };
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    o.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    o.HSEState = RCC_HSE_ON;
    o.PLL.PLLState = RCC_PLL_ON;
    o.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    o.PLL.PLLM = 6;
    o.PLL.PLLN = 168;
    o.PLL.PLLP = RCC_PLLP_DIV2;
    o.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&o) != HAL_OK)
    {
        fatal();
    }
    c.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 |
                  RCC_CLOCKTYPE_PCLK2;
    c.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    c.AHBCLKDivider = RCC_SYSCLK_DIV1;
    c.APB1CLKDivider = RCC_HCLK_DIV4;
    c.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&c, FLASH_LATENCY_5) != HAL_OK)
    {
        fatal();
    }
}
static void gpio(GPIO_TypeDef*p, uint32_t pins, uint32_t af)
{
    GPIO_InitTypeDef g = {
        0
    };
    g.Pin = pins;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = af;
    HAL_GPIO_Init(p, &g);
}
uint32_t uart_irq_lock(void) { uint32_t key = __get_PRIMASK(); __disable_irq(); return key; }
void uart_irq_unlock(uint32_t key) { __set_PRIMASK(key); }
uint32_t uart_now(void) { return HAL_GetTick(); }
void uart_tx_irq_enable(bool enable)
{
    if (enable) USART1->CR1 |= USART_CR1_TXEIE;
    else USART1->CR1 &= ~USART_CR1_TXEIE;
}
void USART1_IRQHandler(void)
{
    /* One SR snapshot/DR read and at most one TX byte per IRQ. SR then DR
     * clears PE/FE/NE/ORE (RM0090). Errors discard the byte and fail closed. */
    uint32_t sr = USART1->SR;
    if (sr & (USART_SR_RXNE | USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE)) {
        uint8_t byte = (uint8_t)USART1->DR;
        if (sr & (USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE)) uart_stream_error_irq(sr);
        else uart_stream_rx_irq(byte, sr);
    }
    if ((sr & USART_SR_TXE) && (USART1->CR1 & USART_CR1_TXEIE)) {
        uint8_t byte;
        if (uart_stream_tx_irq(&byte, HAL_GetTick())) USART1->DR = byte;
    }
}
static void uart_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    gpio(GPIOA, GPIO_PIN_9, GPIO_AF7_USART1); /* TX */
    gpio(GPIOB, GPIO_PIN_7, GPIO_AF7_USART1); /* RX */
    USART1->CR1 = 0;
    USART1->CR2 = 0; /* 1 stop bit */
    USART1->CR3 = USART_CR3_EIE; /* no flow control; error IRQ */
    USART1->BRR = (HAL_RCC_GetPCLK2Freq() + 57600u) / 115200u;
    (void)USART1->SR; (void)USART1->DR;
    HAL_NVIC_SetPriority(USART1_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    /* 8 data, no parity, oversampling16; receive IRQ only until TX queued. */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_PEIE;
}
static void init(void)
{
    HAL_Init();
    clock_init();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef key_gpio = {0};
    key_gpio.Pin = GPIO_PIN_0;
    key_gpio.Mode = GPIO_MODE_INPUT;
    key_gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &key_gpio);
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_CAN1_CLK_ENABLE();
    __HAL_RCC_CAN2_CLK_ENABLE();
    gpio(GPIOD, GPIO_PIN_0 | GPIO_PIN_1, GPIO_AF9_CAN1);
    gpio(GPIOB, GPIO_PIN_5 | GPIO_PIN_6, GPIO_AF9_CAN2);
    for (int b = 0; b < 2; b++)
    {
        can[b].Instance = b?CAN2:CAN1;
        can[b].Init.Prescaler = 3;
        can[b].Init.Mode = CAN_MODE_NORMAL;
        can[b].Init.SyncJumpWidth = CAN_SJW_1TQ;
        can[b].Init.TimeSeg1 = CAN_BS1_10TQ;
        can[b].Init.TimeSeg2 = CAN_BS2_3TQ;
        can[b].Init.AutoBusOff = ENABLE;
        can[b].Init.AutoRetransmission = DISABLE;
        can[b].Init.TransmitFifoPriority = ENABLE;
        if (HAL_CAN_Init(&can[b]) != HAL_OK)
        {
            fatal();
        }
        CAN_FilterTypeDef f = {
            0
        };
        f.FilterBank = b?14:0;
        f.FilterMode = CAN_FILTERMODE_IDMASK;
        f.FilterScale = CAN_FILTERSCALE_32BIT;
        f.FilterFIFOAssignment = CAN_RX_FIFO0;
        f.FilterActivation = ENABLE;
        f.SlaveStartFilterBank = 14;
        if (HAL_CAN_ConfigFilter(&can[b], &f) != HAL_OK||HAL_CAN_Start(&can[b]) != HAL_OK)
        {
            fatal();
        }
    }

}
int main(void)
{
    uart_stream_init();
    init();
    follower_io_t io = {
        enqueue, clear, uart_stream_send, drops
    };
    can_tx_adapter_t adapter = {tx_status, tx_submit, tx_ack, tx_abort};
    can_tx_init(&tx, adapter);
    /* IRQ only touches initialized stream. Queue startup FD after all slow
     * hardware init, using current HAL time; no USB initialization or input. */
    uart_init();
    follower_init(&app, io, HAL_GetTick());
#ifdef FOLLOWER_BOOT_GRAVITY
    follower_request_boot_gravity(&app);
#endif
    while (1)
    {
        uint32_t now = HAL_GetTick();
        diagnostic_masks();
#ifndef FOLLOWER_BOOT_GRAVITY
        if (!can_tx_service(&tx, HAL_GetTick())) follower_transport_fault(&app);
#endif
        for (int b = 0; b < 2; b++)
        {
            while (HAL_CAN_GetRxFifoFillLevel(&can[b], CAN_RX_FIFO0))
            {
                CAN_RxHeaderTypeDef h;
                uint8_t d[8];
                if (HAL_CAN_GetRxMessage(&can[b], CAN_RX_FIFO0, &h, d) != HAL_OK)
                {
#ifndef FOLLOWER_BOOT_GRAVITY
                    bus_fault(b, CAN_FAULT_RX_READ, HAL_GetTick());
#endif
                    break;
                }
                if (h.IDE == CAN_ID_STD&&h.RTR == CAN_RTR_DATA)
                {
                    follower_feedback(&app, b + 1, h.StdId, d, h.DLC, now);
                }
            }
            if ((can[b].Instance->ESR & CAN_ESR_BOFF)||(can[b].Instance->RF0R & CAN_RF0R_FOVR0))
            {
#ifdef FOLLOWER_BOOT_GRAVITY
                static uint32_t recover_ms[2];
                if (can[b].Instance->ESR & CAN_ESR_BOFF) {
                    if (now-recover_ms[b]>=500u) {
                        recover_ms[b]=now;
                        (void)HAL_CAN_Stop(&can[b]);
                        (void)HAL_CAN_Start(&can[b]);
                    }
                }
                if (can[b].Instance->RF0R & CAN_RF0R_FOVR0)
                    can[b].Instance->RF0R = CAN_RF0R_FOVR0;
#else
                bus_fault(b, (can[b].Instance->ESR & CAN_ESR_BOFF) ?
                          CAN_FAULT_BUS_OFF : CAN_FAULT_RX_OVERRUN, HAL_GetTick());
                can[b].Instance->RF0R = CAN_RF0R_FOVR0;
#endif
            }
        }
        uart_stream_service(&app, now);
        follower_key_sample(&app, HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET, now);
        follower_tick(&app, now);
        diagnostic_masks();
#ifdef FOLLOWER_BOOT_GRAVITY
        boot_can_service(now);
#endif
#ifndef FOLLOWER_BOOT_GRAVITY
        if (!can_tx_service(&tx, HAL_GetTick())) follower_transport_fault(&app);
#endif
    }
}
