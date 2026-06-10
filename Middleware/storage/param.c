/**
 * @file param.c
 * @brief Middleware - Flash 参数缓存存储实现
 * @details 见 param.h 顶部的整体说明 / Flash 布局 / 工作流程图。
 *
 * @par 关键设计点
 *  - **整体读 / 整体写**：每次 save 序列化所有 group 后一次性写入；
 *    虽然 Flash 寿命略浪费，但代码简单、原子性好。F4 写擦寿命 ≥ 10000 次，
 *    飞控配置一般每天改不到 10 次，可用数百年。
 *  - **双扇区乒乓**：哪个 slot 是"主用"由 seq 决定（更大者赢）。
 *    写入时永远写 "非主用"slot，写完后顺势完成切换。
 *  - **CRC32**：覆盖 payload（不含 slot_header_t）。CRC 错 → 整个 slot 视为无效。
 *
 * @par 序列化布局（slot 内）
 *  @code
 *   [slot_header_t (24B)]
 *   [group_header_t #1 (8B)] [data #1 (data_size_1 bytes, 4B 对齐)]
 *   [group_header_t #2 (8B)] [data #2 ...]
 *   ...
 *  @endcode
 */
#include "param.h"
#include "bsp_flash.h"
#include "bsp_board_conf.h"
#include "crc.h"
#include "debug.h"
#include <string.h>

#define TAG "PARAM"

/* ============================================================
 * 常量
 * ============================================================ */

#define PARAM_MAGIC            0xA00DBABEu   /**< slot_header 魔数 */
#define PARAM_DATA_ALIGN       4u            /**< 每个 group 数据 4 字节对齐 */

/* ============================================================
 * 序列化结构（直接照搬到 Flash）
 * ============================================================ */

typedef struct __attribute__((packed)) {
    uint32_t magic;         /**< == PARAM_MAGIC */
    uint32_t seq;           /**< 单调递增；更大者为主用 */
    uint16_t group_count;   /**< 本 slot 中 group 数量 */
    uint16_t reserved;      /**< 4 字节对齐 */
    uint32_t payload_len;   /**< 紧跟在本结构之后的字节数（不含 header 自己） */
    uint32_t payload_crc;   /**< payload 的 CRC32（IEEE 802.3） */
} slot_header_t;            /* 20 字节 */

typedef struct __attribute__((packed)) {
    uint16_t group_id;
    uint16_t version;
    uint16_t data_size;
    uint16_t reserved;      /**< 4 字节对齐 */
} group_header_t;           /* 8 字节 */

/* ============================================================
 * 注册表 / 状态
 * ============================================================ */

static mw_param_group_t s_groups[MW_PARAM_MAX_GROUPS];   /* 注册表 */
static uint8_t          s_group_count;                   /* 已注册数量 */
static int8_t           s_active_slot = -1;              /* 0=A, 1=B, -1=都无效 */
static uint32_t         s_active_seq;                    /* 当前 slot 的 seq */

/* 序列化用临时缓冲。放 .bss，避免栈溢出 */
static uint8_t          s_payload_buf[MW_PARAM_MAX_PAYLOAD] __attribute__((aligned(4)));

/* ============================================================
 * 内部辅助
 * ============================================================ */

static inline uint32_t align4(uint32_t v)
{
    return (v + 3u) & ~3u;
}

static uint32_t slot_addr(int slot)
{
    return (slot == 0) ? BSP_FLASH_PARAM_SLOT_A_ADDR : BSP_FLASH_PARAM_SLOT_B_ADDR;
}

static uint32_t slot_sector(int slot)
{
    return (slot == 0) ? BSP_FLASH_PARAM_SLOT_A_SECTOR : BSP_FLASH_PARAM_SLOT_B_SECTOR;
}

static mw_param_group_t *find_group(uint16_t group_id)
{
    for (uint8_t i = 0; i < s_group_count; i++) {
        if (s_groups[i].group_id == group_id) {
            return &s_groups[i];
        }
    }
    return NULL;
}

/* 调默认值回调（NULL 时 memset 0） */
static void load_default(mw_param_group_t *g)
{
    if (g == NULL || g->data == NULL) return;
    memset(g->data, 0, g->data_size);
    if (g->on_load_default != NULL) {
        g->on_load_default(g->data);
    }
    MW_LOG_I(TAG, "group %s(id=0x%04X) -> defaults",
             g->name ? g->name : "?", g->group_id);
}

/* 把所有已注册 group 序列化到 buf，返回写入字节数；超长返回 0 */
static size_t serialize_payload(uint8_t *buf, size_t cap)
{
    size_t pos = 0;
    for (uint8_t i = 0; i < s_group_count; i++) {
        const mw_param_group_t *g = &s_groups[i];
        size_t aligned = align4(g->data_size);
        if (pos + sizeof(group_header_t) + aligned > cap) {
            return 0;
        }
        group_header_t gh = {
            .group_id  = g->group_id,
            .version   = g->version,
            .data_size = g->data_size,
            .reserved  = 0,
        };
        memcpy(buf + pos, &gh, sizeof(gh));
        pos += sizeof(gh);
        memcpy(buf + pos, g->data, g->data_size);
        /* 余下 padding 字节填 0xFF（与 erase 后状态一致） */
        if (aligned > g->data_size) {
            memset(buf + pos + g->data_size, 0xFF, aligned - g->data_size);
        }
        pos += aligned;
    }
    return pos;
}

/* 从 slot 读 header；返回 true 表示 header 合法（magic + payload_len 合理） */
static bool read_slot_header(int slot, slot_header_t *out)
{
    if (bsp_flash_read(slot_addr(slot), out, sizeof(*out)) != BSP_OK) {
        return false;
    }
    if (out->magic != PARAM_MAGIC) return false;
    if (out->payload_len == 0 || out->payload_len > MW_PARAM_MAX_PAYLOAD) return false;
    if (sizeof(slot_header_t) + out->payload_len > BSP_FLASH_PARAM_SLOT_SIZE) return false;
    return true;
}

/* 校验某 slot 的 payload CRC */
static bool verify_slot_payload(int slot, const slot_header_t *hdr)
{
    uint32_t addr = slot_addr(slot) + sizeof(slot_header_t);
    /* Flash 映射可直接读，省一次 memcpy */
    uint32_t crc = mw_crc32((const void *)addr, hdr->payload_len);
    return crc == hdr->payload_crc;
}

/* 解析 slot 中的所有 group 到 RAM；未匹配的 group 调默认值 */
static void parse_slot(int slot, const slot_header_t *hdr)
{
    /* 标记位：记录哪些 group_id 在 slot 中被赋值过 */
    bool loaded[MW_PARAM_MAX_GROUPS] = {0};

    const uint8_t *p   = (const uint8_t *)(slot_addr(slot) + sizeof(slot_header_t));
    const uint8_t *end = p + hdr->payload_len;
    uint16_t parsed = 0;

    while (p + sizeof(group_header_t) <= end && parsed < hdr->group_count) {
        group_header_t gh;
        memcpy(&gh, p, sizeof(gh));
        p += sizeof(gh);

        size_t aligned = align4(gh.data_size);
        if (p + aligned > end) {
            MW_LOG_W(TAG, "truncated payload");
            break;
        }

        mw_param_group_t *g = find_group(gh.group_id);
        if (g == NULL) {
            /* 已不再注册的旧 group；跳过即可（保持二进制兼容） */
            MW_LOG_W(TAG, "skip unknown group id=0x%04X (size=%u)",
                     gh.group_id, gh.data_size);
        } else if (gh.version != g->version) {
            /* 结构版本不兼容 → 让该 group 用默认值 */
            MW_LOG_W(TAG, "group %s ver mismatch (flash=%u, rt=%u) -> defaults",
                     g->name ? g->name : "?", gh.version, g->version);
            load_default(g);
            /* 标记已处理，下面的兜底循环就不会再走一遍 */
            for (uint8_t i = 0; i < s_group_count; i++) {
                if (&s_groups[i] == g) { loaded[i] = true; break; }
            }
        } else if (gh.data_size != g->data_size) {
            /* 同 version 但 size 不一致 = 描述符出错 → 用默认值 */
            MW_LOG_W(TAG, "group %s size mismatch (flash=%u, rt=%u) -> defaults",
                     g->name ? g->name : "?", gh.data_size, g->data_size);
            load_default(g);
            for (uint8_t i = 0; i < s_group_count; i++) {
                if (&s_groups[i] == g) { loaded[i] = true; break; }
            }
        } else {
            memcpy(g->data, p, g->data_size);
            for (uint8_t i = 0; i < s_group_count; i++) {
                if (&s_groups[i] == g) { loaded[i] = true; break; }
            }
            MW_LOG_I(TAG, "load %s(id=0x%04X v%u, %uB) OK",
                     g->name ? g->name : "?", g->group_id, g->version, g->data_size);
        }

        p += aligned;
        parsed++;
    }

    /* 兜底：注册了但 slot 里没出现的 group → 默认值 */
    for (uint8_t i = 0; i < s_group_count; i++) {
        if (!loaded[i]) {
            MW_LOG_W(TAG, "group %s not in slot, use defaults",
                     s_groups[i].name ? s_groups[i].name : "?");
            load_default(&s_groups[i]);
        }
    }
}

/* ============================================================
 * 公共 API
 * ============================================================ */

void mw_param_init(void)
{
    memset(s_groups, 0, sizeof(s_groups));
    s_group_count = 0;
    s_active_slot = -1;
    s_active_seq  = 0;
}

mw_param_ret_t mw_param_register(const mw_param_group_t *g)
{
    if (g == NULL || g->data == NULL || g->data_size == 0) {
        return MW_PARAM_E_INVALID;
    }
    if (g->group_id == 0 || g->group_id == MW_PARAM_GROUP_RESERVED) {
        return MW_PARAM_E_INVALID;
    }
    if (s_group_count >= MW_PARAM_MAX_GROUPS) {
        return MW_PARAM_E_FULL;
    }
    if (find_group(g->group_id) != NULL) {
        MW_LOG_E(TAG, "dup register id=0x%04X", g->group_id);
        return MW_PARAM_E_DUPLICATE;
    }
    s_groups[s_group_count++] = *g;
    MW_LOG_I(TAG, "register %s(id=0x%04X v%u, %uB)",
             g->name ? g->name : "?", g->group_id, g->version, g->data_size);
    return MW_PARAM_OK;
}

mw_param_ret_t mw_param_load_all(void)
{
    slot_header_t ha, hb;
    bool va = read_slot_header(0, &ha);
    bool vb = read_slot_header(1, &hb);

    if (va && !verify_slot_payload(0, &ha)) {
        MW_LOG_W(TAG, "slot A crc bad");
        va = false;
    }
    if (vb && !verify_slot_payload(1, &hb)) {
        MW_LOG_W(TAG, "slot B crc bad");
        vb = false;
    }

    int slot = -1;
    if (va && vb) {
        slot = (ha.seq >= hb.seq) ? 0 : 1;
    } else if (va) {
        slot = 0;
    } else if (vb) {
        slot = 1;
    }

    if (slot < 0) {
        /* 两个 slot 都不可用 → 所有 group 用默认值 */
        MW_LOG_W(TAG, "no valid slot, defaults for all (%u groups)",
                 s_group_count);
        for (uint8_t i = 0; i < s_group_count; i++) {
            load_default(&s_groups[i]);
        }
        s_active_slot = -1;
        s_active_seq  = 0;
        return MW_PARAM_E_NO_VALID;
    }

    const slot_header_t *hdr = (slot == 0) ? &ha : &hb;
    s_active_slot = (int8_t)slot;
    s_active_seq  = hdr->seq;
    MW_LOG_I(TAG, "active slot=%c seq=%lu groups=%u payload=%lu",
             slot ? 'B' : 'A', (unsigned long)hdr->seq,
             hdr->group_count, (unsigned long)hdr->payload_len);
    parse_slot(slot, hdr);
    return MW_PARAM_OK;
}

mw_param_ret_t mw_param_save_all(void)
{
    if (s_group_count == 0) {
        return MW_PARAM_E_INVALID;
    }

    /* 1. 选备用 slot（如果还没有主用，默认写 A） */
    int dst = (s_active_slot == 0) ? 1 : 0;

    /* 2. 序列化到 RAM */
    size_t payload_len = serialize_payload(s_payload_buf, sizeof(s_payload_buf));
    if (payload_len == 0) {
        MW_LOG_E(TAG, "payload overflow, MW_PARAM_MAX_PAYLOAD too small");
        return MW_PARAM_E_FULL;
    }

    /* 3. 准备 header */
    slot_header_t hdr = {
        .magic       = PARAM_MAGIC,
        .seq         = s_active_seq + 1,
        .group_count = s_group_count,
        .reserved    = 0,
        .payload_len = (uint32_t)payload_len,
        .payload_crc = mw_crc32(s_payload_buf, payload_len),
    };

    /* 4. 擦除目标扇区 */
    if (bsp_flash_erase_sector(slot_sector(dst)) != BSP_OK) {
        MW_LOG_E(TAG, "erase sector %lu fail", (unsigned long)slot_sector(dst));
        return MW_PARAM_E_FLASH;
    }

    /* 5. 写 payload（先写 payload，最后写 header，保证 header 完成 == 整个 slot 有效） */
    uint32_t addr = slot_addr(dst);
    if (bsp_flash_write(addr + sizeof(slot_header_t), s_payload_buf, payload_len) != BSP_OK) {
        MW_LOG_E(TAG, "flash write payload fail");
        return MW_PARAM_E_FLASH;
    }
    if (bsp_flash_write(addr, &hdr, sizeof(hdr)) != BSP_OK) {
        MW_LOG_E(TAG, "flash write header fail");
        return MW_PARAM_E_FLASH;
    }

    /* 6. 回读校验 */
    slot_header_t verify_hdr;
    if (!read_slot_header(dst, &verify_hdr) ||
        verify_hdr.seq != hdr.seq ||
        verify_hdr.payload_crc != hdr.payload_crc ||
        !verify_slot_payload(dst, &verify_hdr)) {
        MW_LOG_E(TAG, "verify after write FAIL");
        return MW_PARAM_E_FLASH;
    }

    /* 7. 切换主用 */
    s_active_slot = (int8_t)dst;
    s_active_seq  = hdr.seq;
    MW_LOG_I(TAG, "save OK -> slot %c seq=%lu (%lu bytes payload)",
             dst ? 'B' : 'A', (unsigned long)hdr.seq,
             (unsigned long)payload_len);
    return MW_PARAM_OK;
}

mw_param_ret_t mw_param_reset_group(uint16_t group_id)
{
    mw_param_group_t *g = find_group(group_id);
    if (g == NULL) return MW_PARAM_E_NOT_FOUND;
    load_default(g);
    return MW_PARAM_OK;
}

mw_param_ret_t mw_param_erase_all(void)
{
    bsp_ret_t r1 = bsp_flash_erase_sector(BSP_FLASH_PARAM_SLOT_A_SECTOR);
    bsp_ret_t r2 = bsp_flash_erase_sector(BSP_FLASH_PARAM_SLOT_B_SECTOR);
    s_active_slot = -1;
    s_active_seq  = 0;
    if (r1 != BSP_OK || r2 != BSP_OK) return MW_PARAM_E_FLASH;
    return MW_PARAM_OK;
}

int mw_param_get_active_slot(void)
{
    return s_active_slot;
}

uint32_t mw_param_get_seq(void)
{
    return s_active_seq;
}
