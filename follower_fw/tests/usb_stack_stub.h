#ifndef USB_STACK_STUB_H
#define USB_STACK_STUB_H
#include <stdint.h>
#include <string.h>
#define USBD_OK 0
#define USBD_BUSY 1
#define USBD_FAIL 2
#define DEVICE_FS 0
#define USBD_STATE_CONFIGURED 3
#define CDC_SET_LINE_CODING 0x20
#define CDC_GET_LINE_CODING 0x21
typedef struct { unsigned TxState; } USBD_CDC_HandleTypeDef;
typedef struct { unsigned dev_state; void *pClassData; } USBD_HandleTypeDef;
typedef struct { int unused; } PCD_HandleTypeDef;
typedef struct {
 int8_t (*Init)(void); int8_t (*DeInit)(void);
 int8_t (*Control)(uint8_t,uint8_t*,uint16_t);
 int8_t (*Receive)(uint8_t*,uint32_t*);
 int8_t (*TransmitCplt)(uint8_t*,uint32_t*,uint8_t);
} USBD_CDC_ItfTypeDef;
extern int FS_Desc, USBD_CDC;
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t k) { (void)k; }
void HAL_PCD_IRQHandler(PCD_HandleTypeDef *p);
uint8_t USBD_Init(USBD_HandleTypeDef *,void*,uint8_t);
uint8_t USBD_RegisterClass(USBD_HandleTypeDef *,void*);
uint8_t USBD_CDC_RegisterInterface(USBD_HandleTypeDef *,USBD_CDC_ItfTypeDef*);
uint8_t USBD_Start(USBD_HandleTypeDef *);
uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *,uint8_t*,uint16_t);
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *,uint8_t*);
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *);
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *);
#endif
