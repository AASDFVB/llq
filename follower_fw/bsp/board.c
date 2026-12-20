#include "stm32f4xx_hal.h"
#include "follower.h"
#include "can_tx.h"
#include "can_abort.h"
#include "uart_stream.h"
#include <string.h>
static CAN_HandleTypeDef can[2];
static follower_t app;
static can_tx_t tx;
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
static void bus_fault(unsigned b, unsigned reason, uint32_t now)
{
    diagnostic_masks();
    can_tx_record_fault(&tx, b, UINT32_MAX, 2, reason, 0, now);
    follower_transport_fault(&app);
}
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
    return can_tx_enqueue(&tx, bus, id, d, HAL_GetTick());
}
static void clear(void)
{
    can_tx_cancel(&tx);
}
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
        enqueue, clear, uart_stream_send
    };
    can_tx_adapter_t adapter = {tx_status, tx_submit, tx_ack, tx_abort};
    can_tx_init(&tx, adapter);
    /* IRQ only touches initialized stream. Queue startup FD after all slow
     * hardware init, using current HAL time; no USB initialization or input. */
    uart_init();
    follower_init(&app, io, HAL_GetTick());
    while (1)
    {
        uint32_t now = HAL_GetTick();
        diagnostic_masks();
        if (!can_tx_service(&tx, HAL_GetTick())) follower_transport_fault(&app);
        for (int b = 0; b < 2; b++)
        {
            while (HAL_CAN_GetRxFifoFillLevel(&can[b], CAN_RX_FIFO0))
            {
                CAN_RxHeaderTypeDef h;
                uint8_t d[8];
                if (HAL_CAN_GetRxMessage(&can[b], CAN_RX_FIFO0, &h, d) != HAL_OK)
                {
                    bus_fault(b, CAN_FAULT_RX_READ, HAL_GetTick());
                    break;
                }
                if (h.IDE == CAN_ID_STD&&h.RTR == CAN_RTR_DATA)
                {
                    follower_feedback(&app, b + 1, h.StdId, d, h.DLC, now);
                }
            }
            if ((can[b].Instance->ESR & CAN_ESR_BOFF)||(can[b].Instance->RF0R & CAN_RF0R_FOVR0))
            {
                bus_fault(b, (can[b].Instance->ESR & CAN_ESR_BOFF) ?
                          CAN_FAULT_BUS_OFF : CAN_FAULT_RX_OVERRUN, HAL_GetTick());
                can[b].Instance->RF0R = CAN_RF0R_FOVR0;
            }
        }
        uart_stream_service(&app, now);
        follower_key_sample(&app, HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET, now);
        follower_tick(&app, now);
        diagnostic_masks();
        if (!can_tx_service(&tx, HAL_GetTick())) follower_transport_fault(&app);
    }
}
