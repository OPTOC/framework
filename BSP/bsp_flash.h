/**
 * @file bsp_flash.h
 * @brief BSP 片内 Flash 读写擦除接口
 * @details
 *  - STM32F405 共 12 个扇区：sector 0~3 各 16KB，sector 4 64KB，
 *    sector 5~11 各 128KB。本接口按扇区号（FLASH_SECTOR_x）操作。
 *  - 写入对齐 4 字节（FLASH_TYPEPROGRAM_WORD），上层调用前保证对齐。
 *  - 写入只能 1→0，0→1 必须先 erase 整扇区。
 *  - 仅 Flash 读写；无并发保护，由上层（中间层 storage）持锁。
 *
 * @par 跨芯片移植
 *  对外只暴露 sector 编号 / 物理地址（uint32_t）。
 *  若移植到非 STM32F4 平台（如 GD32 / STM32H7），重新实现 .c 即可，
 *  扇区编号 / 物理地址定义在 bsp_board_conf.h 中（见 BSP_FLASH_PARAM_*）。
 */
#ifndef BSP_FLASH_H
#define BSP_FLASH_H

#include "bsp_ret.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 类型
 * ============================================================ */

/**
 * @brief 写入字宽
 * @note  本框架统一按 32-bit word 写（F4 上最高速、HAL 默认）。
 */
typedef enum {
    BSP_FLASH_WORD_BYTE     = 0,  ///< 8-bit （仅低速场景）
    BSP_FLASH_WORD_HALFWORD = 1,  ///< 16-bit
    BSP_FLASH_WORD_WORD     = 2,  ///< 32-bit （默认）
} bsp_flash_word_t;

/* ============================================================
 * 物理地址范围（运行时检查使用）
 * ============================================================ */

#define BSP_FLASH_BASE_ADDR   0x08000000UL                  ///< STM32F4 片内 Flash 起始
#define BSP_FLASH_TOTAL_SIZE  (1024UL * 1024UL)              ///< STM32F405RG 1MB
#define BSP_FLASH_END_ADDR    (BSP_FLASH_BASE_ADDR + BSP_FLASH_TOTAL_SIZE)

/* ============================================================
 * API
 * ============================================================ */

/**
 * @brief 解锁 Flash（写/擦前必须）
 * @note  bsp_flash_write/erase 内部已自动加锁解锁；外部一般无需调用。
 */
bsp_ret_t bsp_flash_unlock(void);

/**
 * @brief 锁定 Flash
 */
bsp_ret_t bsp_flash_lock(void);

/**
 * @brief 擦除指定扇区（整块）
 * @param sector  STM32 扇区编号（FLASH_SECTOR_0 ~ FLASH_SECTOR_11）
 * @return BSP_OK / BSP_ERR
 * @warning
 *  - 擦除期间 CPU 不能从同扇区取指（STM32F4 文档）。
 *    本驱动只擦数据扇区，与 .text 所在扇区不重叠（链接脚本已限制）。
 *  - 擦除耗时 1~4s（128KB 扇区）。建议在初始化阶段或低优先级线程调用。
 */
bsp_ret_t bsp_flash_erase_sector(uint32_t sector);

/**
 * @brief 按物理地址写入数据
 * @param addr     起始物理地址（必须在 0x08000000 ~ 0x080FFFFF 范围内）
 * @param data     数据指针
 * @param len      字节数
 * @return BSP_OK / BSP_ERR
 *
 * @note  - 写入字宽固定为 32-bit。addr / len 不要求 4 字节对齐，
 *          内部会拼装/补 0xFF 保证对齐写入。
 *        - 调用前必须确保目标地址为 0xFF（已擦除），否则只能"1→0"。
 */
bsp_ret_t bsp_flash_write(uint32_t addr, const void *data, size_t len);

/**
 * @brief 按物理地址读取数据（实际是 memcpy）
 * @details Flash 映射在 CPU 地址空间，可直接读。此接口仅做范围检查。
 */
bsp_ret_t bsp_flash_read(uint32_t addr, void *data, size_t len);

/**
 * @brief 检查指定区域是否全部为 0xFF（已擦除）
 * @return true=全 0xFF
 */
bool bsp_flash_is_erased(uint32_t addr, size_t len);

/**
 * @brief 取扇区物理起始地址
 * @return 地址；非法扇区返回 0
 */
uint32_t bsp_flash_sector_addr(uint32_t sector);

/**
 * @brief 取扇区字节数
 * @return 字节数；非法扇区返回 0
 */
uint32_t bsp_flash_sector_size(uint32_t sector);

#ifdef __cplusplus
}
#endif

#endif /* BSP_FLASH_H */
