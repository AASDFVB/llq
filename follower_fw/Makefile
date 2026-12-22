TARGET=build/follower
CC=arm-none-eabi-gcc
HAL=vendor/Drivers/STM32F4xx_HAL_Driver
CMSIS=vendor/Drivers/CMSIS
USB=vendor/Middlewares/ST/STM32_USB_Device_Library
CPU=-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
INC=-I$(USB)/Core/Inc -I$(USB)/Class/CDC/Inc -Iapp -Ibsp -I$(HAL)/Inc -I$(CMSIS)/Include -I$(CMSIS)/Device/ST/STM32F4xx/Include
FLAGS=$(CPU) $(INC) -DSTM32F407xx -DUSE_HAL_DRIVER -DHSE_VALUE=12000000U -std=c11 -Os -g3 -Wall -Wextra -ffunction-sections -fdata-sections
HALSRC=$(addprefix $(HAL)/Src/stm32f4xx_hal,$(addsuffix .c, _rcc _rcc_ex _flash _flash_ex _gpio _can _pwr _pwr_ex _cortex)) $(HAL)/Src/stm32f4xx_hal.c
USBSRC=$(wildcard $(USB)/Core/Src/*.c) $(USB)/Class/CDC/Src/usbd_cdc.c $(HAL)/Src/stm32f4xx_ll_usb.c
CORE=app/follower.c app/config.c app/serial_protocol.c app/gravity_control.c app/gravity_model.c app/local_key.c app/gravity_preflight.c app/gravity_home.c app/gravity_gripper.c
SRC=app/can_tx.c bsp/uart_stream.c $(CORE) bsp/board.c vendor/system_stm32f4xx.c $(HALSRC)
OBJ=$(addprefix build/,$(SRC:.c=.o)) build/vendor/startup_stm32f407xx.o
all: $(TARGET).elf $(TARGET).bin
boot-gravity: build/follower_boot_gravity.elf build/follower_boot_gravity.bin
build/boot/board.o: bsp/board.c
	@mkdir -p $(@D)
	$(CC) $(FLAGS) -DFOLLOWER_BOOT_GRAVITY -MMD -MP -c $< -o $@
build/follower_boot_gravity.elf: $(filter-out build/bsp/board.o,$(OBJ)) build/boot/board.o vendor/STM32F407xx_FLASH.ld
	$(CC) $(CPU) -specs=nano.specs -specs=nosys.specs -Tvendor/STM32F407xx_FLASH.ld $(filter %.o,$^) -Wl,--gc-sections,-Map=build/follower_boot_gravity.map -lm -lc -o $@
build/follower_boot_gravity.bin: build/follower_boot_gravity.elf
	arm-none-eabi-objcopy -O binary $< $@
-include build/boot/board.d
.PHONY: boot-gravity
build/%.o: %.c
	@mkdir -p $(@D)
	$(CC) $(FLAGS) -MMD -MP -c $< -o $@
build/vendor/startup_stm32f407xx.o: vendor/startup_stm32f407xx.s
	@mkdir -p $(@D)
	$(CC) $(CPU) -c $< -o $@
# Third-party ST HAL sources are not clean under -Wextra (unused 'Banks' parameter).
# Keep our own app/bsp code strict and silence only the vendor HAL objects.
build/vendor/Drivers/STM32F4xx_HAL_Driver/Src/%.o: vendor/Drivers/STM32F4xx_HAL_Driver/Src/%.c
	@mkdir -p $(@D)
	$(CC) $(FLAGS) -Wno-unused-parameter -MMD -MP -c $< -o $@
$(TARGET).elf: $(OBJ) vendor/STM32F407xx_FLASH.ld
	$(CC) $(CPU) -specs=nano.specs -specs=nosys.specs -Tvendor/STM32F407xx_FLASH.ld $(OBJ) -Wl,--gc-sections,-Map=build/follower.map -lm -lc -o $@
	arm-none-eabi-size $@
$(TARGET).bin: $(TARGET).elf
	arm-none-eabi-objcopy -O binary $< $@
test: build/test build/test_usb build/test_can_tx build/test_cancel_empty build/test_uart build/test_beacon build/test_gravity_control build/test_local_key build/test_gravity_preflight build/test_gravity_home build/test_gravity_gripper
	./build/test_beacon
	./build/test
	./build/test_usb
	./build/test_can_tx
	./build/test_cancel_empty
	./build/test_cancel_empty --delayed
	./build/test_uart
	./build/test_gravity_control
	./build/test_local_key
	./build/test_gravity_preflight
	./build/test_gravity_home
	./build/test_gravity_gripper
	python3 tests/check_usb_wiring.py
	python3 tests/check_uart_wiring.py
build/test_beacon: tests/test_beacon.c app/status_beacon.c app/status_beacon.h $(CORE)
	@mkdir -p $(@D)
	gcc -std=c11 -Wall -Wextra -Werror -fsanitize=undefined,address -g -Iapp tests/test_beacon.c app/status_beacon.c $(CORE) -lm -o $@
build/test_uart: tests/test_uart.c bsp/uart_stream.c bsp/uart_stream.h $(CORE)
	@mkdir -p $(@D)
	gcc -std=c11 -Wall -Wextra -Werror -fsanitize=undefined,address -g -Ibsp -Iapp tests/test_uart.c bsp/uart_stream.c $(CORE) -lm -o $@
build/test_cancel_empty: tests/test_cancel_empty.c app/can_tx.c app/can_tx.h bsp/can_abort.h
	@mkdir -p $(@D)
	gcc -std=c11 -Wall -Wextra -Werror -fsanitize=undefined,address -g -Iapp -Ibsp tests/test_cancel_empty.c app/can_tx.c -o $@
build/test_can_tx: tests/test_can_tx.c app/can_tx.c app/can_tx.h
	@mkdir -p $(@D)
	gcc -std=c11 -Wall -Wextra -Werror -fsanitize=undefined,address -g -Iapp tests/test_can_tx.c app/can_tx.c -o $@
build/test_usb: tests/test_usb.c tests/usb_stack_stub.h bsp/usb_cdc.c bsp/usb_stream.c bsp/usb_stream.h $(CORE)
	@mkdir -p $(@D)
	gcc -std=c11 -Wall -Wextra -Werror -fsanitize=undefined,address -g -DUSB_CDC_HOST_TEST -Itests -Ibsp -Iapp tests/test_usb.c bsp/usb_cdc.c bsp/usb_stream.c $(CORE) -lm -o $@
build/test: tests/test.c $(CORE) app/follower.h app/serial_protocol.h
	@mkdir -p $(@D)
	gcc -std=c11 -Wall -Wextra -Werror -fsanitize=undefined,address -g -Iapp tests/test.c $(CORE) -lm -o $@
build/test_gravity_control: tests/test_gravity_control.c $(CORE) app/follower.h app/gravity_control.h
	@mkdir -p $(@D)
	gcc -std=c11 -Wall -Wextra -Werror -fsanitize=undefined,address -g -Iapp $< $(filter-out app/config.c,$(CORE)) -lm -o $@
build/test_local_key: tests/test_local_key.c app/local_key.c app/local_key.h
	@mkdir -p $(@D)
	gcc -std=c11 -Wall -Wextra -Werror -fsanitize=undefined,address -g -Iapp tests/test_local_key.c app/local_key.c -o $@
-include $(OBJ:.o=.d)
build/test_gravity_preflight: tests/test_gravity_preflight.c app/gravity_preflight.c app/gravity_preflight.h app/gravity_ros_config.h
	@mkdir -p $(@D)
	gcc -std=c11 -Wall -Wextra -Werror -fsanitize=undefined,address -g -Iapp tests/test_gravity_preflight.c app/gravity_preflight.c -lm -o $@
.PHONY: all test
build/test_gravity_home: tests/test_gravity_home.c app/gravity_home.c app/gravity_home.h
	@mkdir -p $(@D)
	gcc -std=c11 -Wall -Wextra -Werror -fsanitize=undefined,address -g -Iapp tests/test_gravity_home.c app/gravity_home.c -lm -o $@
build/test_gravity_gripper: tests/test_gravity_gripper.c app/gravity_gripper.c app/gravity_gripper.h
	@mkdir -p $(@D)
	gcc -std=c11 -Wall -Wextra -Werror -fsanitize=undefined,address -g -Iapp tests/test_gravity_gripper.c app/gravity_gripper.c -lm -o $@
