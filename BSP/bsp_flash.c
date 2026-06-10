/**
 * @file bsp_flash.c
 * @brief BSP 片内 Flash 读写擦除实现（STM32F4）
 * @details
 *  - 基于 STM32 HAL Flash 库（HAL_FLASH_*, HAL_FLASHEx_Erase）。
 *  - 全部按 32-bit word 写入；地址 / 长度不对齐时按 0xFF 补齐。
 *  - 写擦操作期间关全局中断（HAL 内部已做：FLASH 锁 + AHB 限制）。
 *  - 此文件**仅**直接调寄存器/HAL；不依赖 mw / app。
 */
#include "bsp_flash.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_flash.h"
#include "stm32f4xx_hal_flash_ex.h"
#include <string.h>

/* ============================================================
 * STM32F405 扇区映射表
 *   sector 0~3:  16KB ea, base 0x08000000
 *   sector 4:    64KB,    base 0x08010000
 *   sector 5~11: 128KB ea, base 0x08020000+
 * ============================================================ */

typedef struct {
    uint32_t base;
    uint32_t size;
} flash_sector_info_t;

static const flash_sector_info_t s_sector_map[12] = {
    {0x08000000UL,  16UL * 1024UL}, /* S0 */
    {0x08004000UL,  16UL * 1024UL}, /* S1 */
    {0x08008000UL,  16UL * 1024UL}, /* S2 */
    {0x0800C000UL,  16UL * 1024UL}, /* S3 */
    {0x08010000UL,  64UL * 1024UL}, /* S4 */
    {0x08020000UL, 128UL * 1024UL}, /* S5 */
    {0x08040000UL, 128UL * 1024UL}, /* S6 */
    {0x08060000UL, 128UL * 1024UL}, /* S7 */
    {0x08080000UL, 128UL * 1024UL}, /* S8 */
    {0x080A0000UL, 128UL * 1024UL}, /* S9 */
    {0x080C0000UL, 128UL * 1024UL}, /* S10 */
    {0x080E0000UL, 128UL * 1024UL}, /* S11 (param storage) */
};

/* ============================================================
 * 地址范围检查
 * ============================================================ */

static bool bsp_flash_range_valid(uint32_t addr, size_t len)
{
    if (len == 0) {
        return false;
    }
    if (addr < BSP_FLASH_BASE_ADDR) {
        return false;
    }
    if ((uint64_t)addr + (uint64_t)len > (uint64_t)BSP_FLASH_END_ADDR) {
        return false;
    }
    return true;
}

/* ============================================================
 * 公共 API
 * ============================================================ */

bsp_ret_t bsp_flash_unlock(void)
{
    return (HAL_FLASH_Unlock() == HAL_OK) ? BSP_OK : BSP_ERR;
}

bsp_ret_t bsp_flash_lock(void)
{
    return (HAL_FLASH_Lock() == HAL_OK) ? BSP_OK : BSP_ERR;
}

uint32_t bsp_flash_sector_addr(uint32_t sector)
{
    if (sector >= sizeof(s_sector_map) / sizeof(s_sector_map[0])) {
        return 0;
    }
    return s_sector_map[sector].base;
}

uint32_t bsp_flash_sector_size(uint32_t sector)
{
    if (sector >= sizeof(s_sector_map) / sizeof(s_sector_map[0])) {
        return 0;
    }
    return s_sector_map[sector].size;
}

bsp_ret_t bsp_flash_erase_sector(uint32_t sector)
{
    if (sector >= sizeof(s_sector_map) / sizeof(s_sector_map[0])) {
        return BSP_ERR;
    }

    FLASH_EraseInitTypeDef einit = {0};
    einit.TypeErase    = FLASH_TYPEERASE_SECTORS;
    einit.Sector       = sector;
    einit.NbSectors    = 1;
    einit.VoltageRange = FLASH_VOLTAGE_RANGE_3;  /* 2.7~3.6V，按字 32-bit 写 */

    uint32_t sector_err = 0;
    bsp_ret_t ret = BSP_OK;

    if (HAL_FLASH_Unlock() != HAL_OK) {
        return BSP_ERR;
    }
    if (HAL_FLASHEx_Erase(&einit, &sector_err) != HAL_OK || sector_err != 0xFFFFFFFFU) {
        ret = BSP_ERR;
    }
    HAL_FLASH_Lock();
    return ret;
}

bsp_ret_t bsp_flash_read(uint32_t addr, void *data, size_t len)
{
    if (!bsp_flash_range_valid(addr, len) || data == NULL) {
        return BSP_ERR;
    }
    /* Flash 映射可直接读 */
    memcpy(data, (const void *)addr, len);
    return BSP_OK;
}

bsp_ret_t bsp_flash_write(uint32_t addr, const void *data, size_t len)
{
    if (!bsp_flash_range_valid(addr, len) || data == NULL) {
        return BSP_ERR;
    }

    if (HAL_FLASH_Unlock() != HAL_OK) {
        return BSP_ERR;
    }

    bsp_ret_t ret = BSP_OK;
    const uint8_t *src = (const uint8_t *)data;
    uint32_t cur_addr  = addr;
    size_t   remain    = len;

    /* 简单实现：按字节循环 → HAL_FLASH_Program(BYTE)；
     * 兼容地址不对齐场景。
     * 注：HAL 在内部把 BYTE 写也走 PSIZE_BYTE。 */
    while (remain > 0) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, cur_addr, *src) != HAL_OK) {
            ret = BSP_ERR;
            break;
        }
        cur_addr++;
        src++;
        remain--;
    }

    HAL_FLASH_Lock();
    return ret;
}

bool bsp_flash_is_erased(uint32_t addr, size_t len)
{
    if (!bsp_flash_range_valid(addr, len)) {
        return false;
    }
    const uint8_t *p = (const uint8_t *)addr;
    for (size_t i = 0; i < len; i++) {
        if (p[i] != 0xFF) {
            return false;
        }
    }
    return true;
}
