/* SPDX-License-Identifier: MIT */
/* STM32G491RE, category 4 (RM0440 1.5, 2.4, 4.3.1): 512 KiB flash at 0x08000000 (one bank);
 * SRAM1 80 KiB + SRAM2 16 KiB contiguous at 0x20000000; CCM SRAM 16 KiB at 0x10000000
 * (112 KiB SRAM in total, CCM unused). */
MEMORY
{
    FLASH  (rx)  : ORIGIN = 0x08000000, LENGTH = 512K
    RAM    (rwx) : ORIGIN = 0x20000000, LENGTH = 96K
    CCMRAM (rwx) : ORIGIN = 0x10000000, LENGTH = 16K
}

INCLUDE stm32g4re_sections.ld
