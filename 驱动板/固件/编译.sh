#!/bin/sh
# 生成引脚表 -> 编译 -> 出 rover_drive.bin
cd "$(dirname "$0")"; B=~/.platformio/packages/toolchain-gccarmnoneeabi/bin
/d/anconda/python -X utf8 生成引脚.py && $B/arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -Os -Wall -ffunction-sections -Wl,--gc-sections -nostartfiles --specs=nano.specs --specs=nosys.specs -T f103.ld main.c core.c -lm -o rover_drive.elf && $B/arm-none-eabi-size rover_drive.elf && $B/arm-none-eabi-objcopy -O binary rover_drive.elf rover_drive.bin
