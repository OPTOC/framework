/**
 * @file crc.c
 * @brief Middleware utils - CRC32-IEEE 实现
 * @details
 *  按位计算（无查表）：以代码体积换空间，飞控参数存储一次只校验几百字节，
 *  按位每字节 ≈ 1us @168MHz，完全够用。
 *  如对速度敏感（如黑盒日志），可改用 256 entry table（+1KB rodata）。
 */
#include "crc.h"

uint32_t mw_crc32_update(uint32_t crc, const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    while (len--) {
        crc ^= *p++;
        for (int i = 0; i < 8; i++) {
            uint32_t mask = -(int32_t)(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return crc;
}
