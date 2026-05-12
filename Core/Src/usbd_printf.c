/**
 ******************************************************************************
 * @file      usbd_printf.c
 * @brief     USB CDC printf 支持 - 实现 __io_putchar 通过 USB CDC 输出
 ******************************************************************************
 */

#include "usbd_cdc_if.h"
#include <stdint.h>

/**
 * @brief  USB CDC 字符输出（供 _write / printf 调用）
 * @param  ch: 要输出的字符
 * @retval 输出的字符
 */
int __io_putchar(int ch)
{
    uint8_t c = (uint8_t)ch;
    while (CDC_Transmit_FS(&c, 1) == USBD_BUSY) {
        /* 等待上一个数据包发送完成 */
    }
    return ch;
}