/**
 * @file mag_dev.h
 * @brief 磁力计统一前端抽象接口
 * @details 后续新增其他磁力计芯片时，只需要实现同一组 ops。
 */
#ifndef MAG_DEV_H
#define MAG_DEV_H

#include <stdbool.h>
#include <stdint.h>

#define MAG_READ_OK        0
#define MAG_READ_NODATA    1
#define MAG_READ_ERR     (-1)

/*
 * 读返回值采用三态语义：
 * - MAG_READ_OK：成功拿到一帧新数据。
 * - MAG_READ_NODATA：芯片正常应答，但 DRDY 未置位，表示暂时没有新样本。
 * - MAG_READ_ERR：总线错误、设备未初始化、溢出等真实异常。
 *
 * 这样 APP 层可以区分“轮询太快”和“设备异常”，避免把正常无数据误判为故障。
 */

/**
 * @brief 磁力计数据
 */
typedef struct {
    int16_t raw_x;          /* X 轴原始值 */
    int16_t raw_y;          /* Y 轴原始值 */
    int16_t raw_z;          /* Z 轴原始值 */
    float x_ut;             /* X 轴磁场，单位 uT */
    float y_ut;             /* Y 轴磁场，单位 uT */
    float z_ut;             /* Z 轴磁场，单位 uT */
    int16_t temp_raw;       /* 温度原始值，部分芯片可能无效 */
    float temp_c;           /* 温度，单位摄氏度，部分芯片可能无效 */
    uint8_t status;         /* 芯片状态寄存器快照 */
    uint32_t timestamp_ms;  /* 读取时间戳 */
    bool temp_valid;        /* 温度是否有效 */
} mag_data_t;

/**
 * @brief 磁力计设备前端
 */
typedef struct mag_dev_s {
    /*
     * 这是磁力计设备前端。APP/Middleware 上层只依赖 mag_dev_t，
     * 不直接依赖 QMC5883、HMC5883 或后续新增芯片的寄存器实现。
     * 新增磁力计芯片时，只需要实现 init/read/self_test 这一组 ops。
     */
    const char *name;                         /* 设备名 */
    int (*init)(struct mag_dev_s *dev);       /* 初始化 */
    int (*read)(struct mag_dev_s *dev, mag_data_t *data); /* 读取 */
    int (*self_test)(struct mag_dev_s *dev);  /* 自检，可选 */
    void *priv;                               /* 后端驱动私有数据 */
} mag_dev_t;

#define mag_init(dev)       ((dev)->init ? (dev)->init(dev) : -1)
#define mag_read(dev, data) ((dev)->read ? (dev)->read(dev, data) : -1)
#define mag_self_test(dev)  ((dev)->self_test ? (dev)->self_test(dev) : -1)

#endif /* MAG_DEV_H */
