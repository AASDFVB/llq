"""Static actual board adapter/sole linked input checks, no hardware I/O."""
from pathlib import Path
import subprocess
root = Path(__file__).resolve().parents[1]
board = (root / 'bsp/board.c').read_text()
stream = (root / 'bsp/uart_stream.c').read_text()
assert '#include "uart_stream.h"' in board
assert 'follower_usb_init' not in board and 'usb_stream_' not in board
assert 'follower_receive(' not in board
assert 'uart_stream_service(&app, now)' in board
assert 'gpio(GPIOA, GPIO_PIN_9, GPIO_AF7_USART1)' in board
assert 'gpio(GPIOB, GPIO_PIN_7, GPIO_AF7_USART1)' in board
assert '__HAL_RCC_GPIOA_CLK_ENABLE()' in board and '__HAL_RCC_GPIOB_CLK_ENABLE()' in board
assert '__HAL_RCC_USART1_CLK_ENABLE()' in board
assert 'USART6' not in board and 'GPIOG' not in board
assert '(HAL_RCC_GetPCLK2Freq() + 57600u) / 115200u' in board
assert 'USART1->CR2 = 0' in board and 'USART1->CR3 = USART_CR3_EIE' in board
assert 'USART1_IRQHandler' in board and 'USART_CR1_RXNEIE | USART_CR1_PEIE' in board
for flag in ['USART_SR_PE', 'USART_SR_FE', 'USART_SR_NE', 'USART_SR_ORE']:
    assert flag in board
irq = board.split('void USART1_IRQHandler(void)')[1].split('static void uart_init')[0]
assert 'while' not in irq and 'for (' not in irq and 'follower_' not in irq
assert 'uart_stream_error_irq(sr)' in irq and 'uart_stream_rx_irq(byte, sr)' in irq
assert irq.index('uint32_t sr = USART1->SR') < irq.index('USART1->DR')
assert '__get_PRIMASK()' in board and '__set_PRIMASK(key)' in board
sources = subprocess.check_output(['make', '-s', '--eval=print-src:;@echo $(SRC)', 'print-src'], cwd=root, text=True).split()
assert 'bsp/uart_stream.c' in sources
assert 'status_beacon_tick' not in board
assert 'app/status_beacon.c' not in sources
assert not any('usb' in src or 'pcd' in src for src in sources)
assert 'uint8_t rx[512], tx[2048]' in stream
assert 'budget < 128' in stream and '>= 100u' in stream
print('USART1 PA9 TX / PB7 RX AF7 115200 8N1 sole-linked-input checks PASS')
