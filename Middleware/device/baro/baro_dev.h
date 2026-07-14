/**
 * @file baro_dev.h
 * @brief 气压计统一前端抽象接口
 * @details 参考 ArduPilot AP_Baro 的前后端思路：APP/Middleware 上层只依赖 baro_dev_t，
 *          SPL06/BMP280 等具体芯片放在后端驱动，后续新增芯片只需实现同一组 ops。
 */
#ifndef BARO_DEV_H
#define BARO_DEV_H

#include <stdbool.h>
#include <stdint.h>

#define BARO_READ_OK        0
#define BARO_READ_NODATA    1
#define BARO_READ_ERR     (-1)

/*
 * 读返回值采用与 IMU/磁力计一致的三态语义：
 * - BARO_READ_OK：成功拿到一帧新的气压/温度数据。
 * - BARO_READ_NODATA：芯片正常应答，但本轮还没有新采样（连续测量的 RDY 未置位）。
 * - BARO_READ_ERR：总线错误、设备未初始化等真实异常。
 * 这样 APP 层可以区分“轮询太快”和“设备异常”。
 */

/**
 * @brief 气压计数据
 *
 * 物理量采用浮点直接表达，量纲固定：
 * - pressure_pa: 帕斯卡（Pa）
 * - temperature_c: 摄氏度（℃）
 * - altitude_m: 由标准大气压推算的海拔（m），未做地面基准校准，仅供验证/相对变化观察。
 */
typedef struct {
    int32_t raw_pressure;   /* 24 位有符号原始气压值 */
    int32_t raw_temp;       /* 24 位有符号原始温度值 */
    float pressure_pa;      /* 补偿后气压，Pa */
    float temperature_c;    /* 补偿后温度，℃ */
    float altitude_m;       /* 标准大气压推算的海拔，m */
    uint8_t status;         /* 芯片状态寄存器快照 */
    uint32_t timestamp_ms;  /* 读取时间戳 */
} baro_data_t;

/**
 * @brief 气压计设备前端
 */
typedef struct baro_dev_s {
    /*
     * 这是气压计设备前端。上层只依赖 baro_dev_t，不直接依赖 SPL06 或后续
     * 新增芯片的寄存器实现。新增气压计芯片时，只需要实现 init/read/self_test 这组 ops。
     */
    const char *name;                                      /* 设备名 */
    int (*init)(struct baro_dev_s *dev);                   /* 初始化 */
    int (*read)(struct baro_dev_s *dev, baro_data_t *data);/* 读取 */
    int (*self_test)(struct baro_dev_s *dev);              /* 自检，可选 */
    void *priv;                                            /* 后端驱动私有数据 */
} baro_dev_t;

#define baro_init(dev)       ((dev)->init ? (dev)->init(dev) : -1)
#define baro_read(dev, data) ((dev)->read ? (dev)->read(dev, data) : -1)
#define baro_self_test(dev)  ((dev)->self_test ? (dev)->self_test(dev) : -1)

#endif /* BARO_DEV_H */
