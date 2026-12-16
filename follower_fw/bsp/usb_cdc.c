#ifdef USB_CDC_HOST_TEST
#include "usb_stack_stub.h"
#else
#include "stm32f4xx_hal.h"
#include "usbd_core.h"
#include "usbd_cdc.h"
#include "usbd_desc.h"
#endif
#include "usb_stream.h"
#include "usb_cdc.h"
static USBD_HandleTypeDef device;
static uint8_t rx_packet[64], initial_tx[1];
static uint8_t line_coding[7] = {0x00, 0xc2, 0x01, 0, 0, 0, 8};
extern PCD_HandleTypeDef hpcd_USB_OTG_FS;
uint32_t usb_irq_lock(void) { uint32_t k = __get_PRIMASK(); __disable_irq(); return k; }
void usb_irq_unlock(uint32_t k) { __set_PRIMASK(k); }
void OTG_FS_IRQHandler(void) { HAL_PCD_IRQHandler(&hpcd_USB_OTG_FS); }
static int8_t cdc_init(void)
{
    USBD_CDC_SetTxBuffer(&device, initial_tx, 0);
    USBD_CDC_SetRxBuffer(&device, rx_packet);
    usb_stream_online();
    return USBD_OK;
}
static int8_t cdc_deinit(void) { usb_stream_offline(); return USBD_OK; }
static int8_t cdc_control(uint8_t cmd, uint8_t *p, uint16_t n)
{
    if (cmd == CDC_SET_LINE_CODING && n == 7) memcpy(line_coding, p, 7);
    if (cmd == CDC_GET_LINE_CODING && n == 7) memcpy(p, line_coding, 7);
    /* Line coding and DTR never enable motors or refresh either watchdog. */
    return USBD_OK;
}
static int8_t cdc_rx(uint8_t *p, uint32_t *n)
{
    usb_stream_rx(p, *n);
    USBD_CDC_SetRxBuffer(&device, rx_packet);
    if (USBD_CDC_ReceivePacket(&device) != USBD_OK) usb_stream_offline();
    return USBD_OK;
}
static int8_t cdc_complete(uint8_t *p, uint32_t *n, uint8_t ep)
{
    (void)p; (void)n; (void)ep;
    usb_stream_complete();
    return USBD_OK;
}
static USBD_CDC_ItfTypeDef callbacks = {cdc_init, cdc_deinit, cdc_control, cdc_rx, cdc_complete};
usb_send_result_t follower_usb_start(uint8_t *p, uint16_t n)
{
    if (device.dev_state != USBD_STATE_CONFIGURED || !device.pClassData) return USB_SEND_FAIL;
    USBD_CDC_HandleTypeDef *cdc = device.pClassData;
    if (cdc->TxState) return USB_SEND_BUSY;
    if (USBD_CDC_SetTxBuffer(&device, p, n) != USBD_OK) return USB_SEND_FAIL;
    uint8_t result = USBD_CDC_TransmitPacket(&device);
    return result == USBD_OK ? USB_SEND_OK : result == USBD_BUSY ? USB_SEND_BUSY : USB_SEND_FAIL;
}
bool follower_usb_init(void)
{
    return USBD_Init(&device, &FS_Desc, DEVICE_FS) == USBD_OK &&
           USBD_RegisterClass(&device, &USBD_CDC) == USBD_OK &&
           USBD_CDC_RegisterInterface(&device, &callbacks) == USBD_OK &&
           USBD_Start(&device) == USBD_OK;
}
