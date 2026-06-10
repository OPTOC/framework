/**
 * @file crc.h
 * @brief Middleware utils - CRC 校验
 * @details
 *  - CRC32-IEEE 802.3：常用于参数 Flash 校验、文件完整性校验等。
 *    多项式 0xEDB88320（反射后），初值 0xFFFFFFFF，结果 XOR 0xFFFFFFFF。
 *  - 纯算法，无 OS / BSP 依赖（符合 middleware/utils 规范）。
 */
#ifndef MW_UTILS_CRC_H
#define MW_UTILS_CRC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 计算 CRC32（IEEE 802.3, reflected, init 0xFFFFFFFF, xor-out 0xFFFFFFFF）
 * @param init   初值（首次调用传 0xFFFFFFFF；流式分多次调用时回填上次结果）
 * @param data   数据
 * @param len    字节数
 * @return       本次累计 CRC（仍未做 xor-out；最终调用 mw_crc32_finalize 完成）
 *
 * @par 单次计算示例
 * @code
 *  uint32_t crc = mw_crc32_finalize(mw_crc32_update(0xFFFFFFFFu, buf, len));
 * @endcode
 *
 * @par 流式计算示例
 * @code
 *  uint32_t crc = 0xFFFFFFFFu;
 *  crc = mw_crc32_update(crc, part1, n1);
 *  crc = mw_crc32_update(crc, part2, n2);
 *  uint32_t final = mw_crc32_finalize(crc);
 * @endcode
 */
uint32_t mw_crc32_update(uint32_t init, const void *data, size_t len);

/**
 * @brief 收尾（xor out 0xFFFFFFFF）
 */
static inline uint32_t mw_crc32_finalize(uint32_t crc)
{
    return crc ^ 0xFFFFFFFFu;
}

/**
 * @brief 一次性 CRC32 计算（包含 init 与 finalize）
 */
static inline uint32_t mw_crc32(const void *data, size_t len)
{
    return mw_crc32_finalize(mw_crc32_update(0xFFFFFFFFu, data, len));
}

#ifdef __cplusplus
}
#endif

#endif /* MW_UTILS_CRC_H */
