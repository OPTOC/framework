/**
 * @file bsp_spi.c
 * @brief BSP SPI 层实现
 * @details 直接操作寄存器，零业务逻辑
 */
#include "bsp_spi.h"
#include "bsp_board_conf.h"
#include "stm32f4xx_hal_gpio_ex.h"
#include <string.h>

/* ============================================================
 * SPI GPIO 复用配置表
 * ============================================================ */

/**
 * @brief SPI GPIO 配置
 */
typedef struct {
    GPIO_TypeDef  *sck_port;     /* SCK 端口 */
    uint16_t       sck_pin;      /* SCK 引脚 */
    GPIO_TypeDef  *miso_port;    /* MISO 端口 */
    uint16_t       miso_pin;     /* MISO 引脚 */
    GPIO_TypeDef  *mosi_port;    /* MOSI 端口 */
    uint16_t       mosi_pin;     /* MOSI 引脚 */
    uint8_t        af;           /* 复用功能（SPI1/2/3 均为 AF5） */
} spi_gpio_config_t;

/**
 * @brief 获取 SPI GPIO 配置（默认引脚映射，跨芯片仅修改此表）
 */
static const spi_gpio_config_t *bsp_spi_get_gpio_config(SPI_TypeDef *instance)
{
    static const spi_gpio_config_t configs[] = {
        /* SPI1: PA5=SCK, PA6=MISO, PA7=MOSI */
        {GPIOA, GPIO_PIN_5, GPIOA, GPIO_PIN_6, GPIOA, GPIO_PIN_7, GPIO_AF5_SPI1},
        /* SPI2: PB13=SCK, PB14=MISO, PB15=MOSI */
        {GPIOB, GPIO_PIN_13, GPIOB, GPIO_PIN_14, GPIOB, GPIO_PIN_15, GPIO_AF5_SPI2},
        /* SPI3: PB3=SCK, PB4=MISO, PB5=MOSI (F405 上 SPI3 为 AF6) */
        {GPIOB, GPIO_PIN_3, GPIOB, GPIO_PIN_4, GPIOB, GPIO_PIN_5, GPIO_AF6_SPI3},
    };

    if (instance == SPI1) return &configs[0];
    if (instance == SPI2) return &configs[1];
    if (instance == SPI3) return &configs[2];
    return NULL;
}

/**
 * @brief 配置 SPI GPIO 引脚
 */
static void bsp_spi_config_gpio(SPI_TypeDef *instance)
{
    const spi_gpio_config_t *gpio_config = bsp_spi_get_gpio_config(instance);
    if (gpio_config == NULL) {
        return;
    }

    GPIO_InitTypeDef gpio_init = {0};

    /* 使能 GPIO 时钟 */
    BSP_GPIO_CLK_ENABLE(gpio_config->sck_port);
    if (gpio_config->miso_port != gpio_config->sck_port) {
        BSP_GPIO_CLK_ENABLE(gpio_config->miso_port);
    }
    if (gpio_config->mosi_port != gpio_config->sck_port &&
        gpio_config->mosi_port != gpio_config->miso_port) {
        BSP_GPIO_CLK_ENABLE(gpio_config->mosi_port);
    }

    /* SCK 引脚：复用推挽 */
    gpio_init.Pin       = gpio_config->sck_pin;
    gpio_init.Mode      = GPIO_MODE_AF_PP;
    gpio_init.Pull      = GPIO_NOPULL;
    gpio_init.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio_init.Alternate = gpio_config->af;
    HAL_GPIO_Init(gpio_config->sck_port, &gpio_init);

    /* MISO 引脚：复用推挽（上拉由外设控制，I/O 配置为输入） */
    gpio_init.Pin       = gpio_config->miso_pin;
    gpio_init.Mode      = GPIO_MODE_AF_PP;
    gpio_init.Pull      = GPIO_NOPULL;
    gpio_init.Alternate = gpio_config->af;
    HAL_GPIO_Init(gpio_config->miso_port, &gpio_init);

    /* MOSI 引脚：复用推挽 */
    gpio_init.Pin       = gpio_config->mosi_pin;
    gpio_init.Mode      = GPIO_MODE_AF_PP;
    gpio_init.Pull      = GPIO_NOPULL;
    gpio_init.Alternate = gpio_config->af;
    HAL_GPIO_Init(gpio_config->mosi_port, &gpio_init);
}

/* ============================================================
 * 内部类型定义
 * ============================================================ */

/**
 * @brief SPI 内部状态
 */
struct bsp_spi_dev_s {
    SPI_TypeDef        *instance;     ///< SPI 外设基地址
    SPI_HandleTypeDef   handle;       ///< HAL SPI 句柄
    GPIO_TypeDef       *cs_port;      ///< 软件 NSS 端口
    uint16_t            cs_pin;       ///< 软件 NSS 引脚
    bsp_spi_nss_t       nss;          ///< NSS 管理方式
    bsp_spi_callback_t  callback;     ///< 事件回调
    void               *callback_arg; ///< 回调参数
    volatile uint8_t    busy;         ///< 忙标志
};

/* ============================================================
 * 静态配置区域
 * ============================================================ */

#define BSP_SPI_MAX_DEVICES  3

static struct bsp_spi_dev_s spi_devices[BSP_SPI_MAX_DEVICES];
static uint8_t spi_device_count = 0;

/* DMA 缓冲区对齐 */
static uint8_t spi_tx_dma_buf[BSP_SPI_MAX_DEVICES][256] __attribute__((aligned(4)));
static uint8_t spi_rx_dma_buf[BSP_SPI_MAX_DEVICES][256] __attribute__((aligned(4)));

/* ============================================================
 * 内部函数
 * ============================================================ */

/**
 * @brief 查找 SPI 设备
 */
static struct bsp_spi_dev_s *bsp_spi_find_by_instance(SPI_TypeDef *instance)
{
    for (uint8_t i = 0; i < spi_device_count; i++) {
        if (spi_devices[i].instance == instance) {
            return &spi_devices[i];
        }
    }
    return NULL;
}

/**
 * @brief 转换 CPOL/CPHA
 */
static uint32_t bsp_spi_convert_mode(bsp_spi_mode_t mode)
{
    switch (mode) {
        case BSP_SPI_MODE_0: return SPI_MODE_MASTER | SPI_PHASE_1EDGE | SPI_POLARITY_LOW;
        case BSP_SPI_MODE_1: return SPI_MODE_MASTER | SPI_PHASE_2EDGE | SPI_POLARITY_LOW;
        case BSP_SPI_MODE_2: return SPI_MODE_MASTER | SPI_PHASE_1EDGE | SPI_POLARITY_HIGH;
        case BSP_SPI_MODE_3: return SPI_MODE_MASTER | SPI_PHASE_2EDGE | SPI_POLARITY_HIGH;
        default:             return SPI_MODE_MASTER | SPI_PHASE_1EDGE | SPI_POLARITY_LOW;
    }
}

/**
 * @brief 获取 SPI 中断号
 */
static IRQn_Type bsp_spi_get_irqn(SPI_TypeDef *instance)
{
    if (instance == SPI1) return SPI1_IRQn;
    if (instance == SPI2) return SPI2_IRQn;
    if (instance == SPI3) return SPI3_IRQn;
    return SPI1_IRQn;
}

/**
 * @brief 转换 HAL 返回码
 */
static bsp_ret_t bsp_spi_convert_status(HAL_StatusTypeDef status)
{
    switch (status) {
        case HAL_OK:       return BSP_OK;
        case HAL_TIMEOUT:  return BSP_TIMEOUT;
        case HAL_BUSY:     return BSP_BUSY;
        default:           return BSP_ERR;
    }
}

/* ============================================================
 * HAL 回调处理
 * ============================================================ */

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    struct bsp_spi_dev_s *dev = bsp_spi_find_by_instance(hspi->Instance);
    if (dev) {
        dev->busy = 0;
        if (dev->callback) {
            dev->callback(BSP_SPI_EVENT_TX_COMPLETE, dev->callback_arg);
        }
    }
}

void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef *hspi)
{
    struct bsp_spi_dev_s *dev = bsp_spi_find_by_instance(hspi->Instance);
    if (dev) {
        dev->busy = 0;
        if (dev->callback) {
            dev->callback(BSP_SPI_EVENT_RX_COMPLETE, dev->callback_arg);
        }
    }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    struct bsp_spi_dev_s *dev = bsp_spi_find_by_instance(hspi->Instance);
    if (dev) {
        dev->busy = 0;
        if (dev->callback) {
            dev->callback(BSP_SPI_EVENT_TX_RX_COMPLETE, dev->callback_arg);
        }
    }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    struct bsp_spi_dev_s *dev = bsp_spi_find_by_instance(hspi->Instance);
    if (dev) {
        dev->busy = 0;
        if (dev->callback) {
            dev->callback(BSP_SPI_EVENT_ERROR, dev->callback_arg);
        }
    }
}

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

bsp_spi_dev bsp_spi_init(const bsp_spi_config_t *config)
{
    if (config == NULL || config->instance == NULL) {
        return NULL;
    }

    if (spi_device_count >= BSP_SPI_MAX_DEVICES) {
        return NULL;
    }

    /* 分配设备 */
    struct bsp_spi_dev_s *dev = &spi_devices[spi_device_count++];
    memset(dev, 0, sizeof(*dev));

    dev->instance     = config->instance;
    dev->cs_port      = config->cs_port;
    dev->cs_pin       = config->cs_pin;
    dev->nss          = config->nss;
    dev->callback     = NULL;
    dev->callback_arg = NULL;
    dev->busy         = 0;

    /* 使能 SPI 时钟 */
    BSP_SPI_CLK_ENABLE(config->instance);

    /* 配置 SCK/MISO/MOSI GPIO */
    bsp_spi_config_gpio(config->instance);

    /* 配置软件 NSS 引脚（空闲态为高） */
    if (config->nss == BSP_SPI_NSS_SOFT && config->cs_port != NULL) {
        BSP_GPIO_CLK_ENABLE(config->cs_port);
        GPIO_InitTypeDef cs_init = {0};
        cs_init.Pin   = config->cs_pin;
        cs_init.Mode  = GPIO_MODE_OUTPUT_PP;
        cs_init.Pull  = GPIO_NOPULL;
        cs_init.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        HAL_GPIO_Init(config->cs_port, &cs_init);
        HAL_GPIO_WritePin(config->cs_port, config->cs_pin, GPIO_PIN_SET);
    }

    /* 配置 SPI 参数 */
    dev->handle.Instance               = config->instance;
    dev->handle.Init.Mode              = bsp_spi_convert_mode(config->mode);
    dev->handle.Init.Direction         = SPI_DIRECTION_2LINES;
    dev->handle.Init.DataSize          = (config->datasize == BSP_SPI_DATASIZE_16)
                                         ? SPI_DATASIZE_16BIT : SPI_DATASIZE_8BIT;
    dev->handle.Init.CLKPolarity       = (config->mode == BSP_SPI_MODE_2 || config->mode == BSP_SPI_MODE_3)
                                         ? SPI_POLARITY_HIGH : SPI_POLARITY_LOW;
    dev->handle.Init.CLKPhase          = (config->mode == BSP_SPI_MODE_1 || config->mode == BSP_SPI_MODE_3)
                                         ? SPI_PHASE_2EDGE : SPI_PHASE_1EDGE;
    dev->handle.Init.NSS               = (config->nss == BSP_SPI_NSS_HARD_INPUT)
                                         ? SPI_NSS_HARD_INPUT
                                         : (config->nss == BSP_SPI_NSS_HARD_OUTPUT)
                                           ? SPI_NSS_HARD_OUTPUT
                                           : SPI_NSS_SOFT;
    dev->handle.Init.BaudRatePrescaler = config->baudrate_prescaler;
    dev->handle.Init.FirstBit          = (config->firstbit == BSP_SPI_FIRSTBIT_LSB)
                                         ? SPI_FIRSTBIT_LSB : SPI_FIRSTBIT_MSB;
    dev->handle.Init.TIMode            = SPI_TIMODE_DISABLE;
    dev->handle.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;

    /* 初始化 SPI */
    if (HAL_SPI_Init(&dev->handle) != HAL_OK) {
        spi_device_count--;
        return NULL;
    }

    /* 配置 DMA（如果使用） */
    if (config->tx_dma_stream != NULL) {
        DMA_TypeDef *dma_base = (DMA_TypeDef *)((uint32_t)config->tx_dma_stream & ~0x3FFUL);
        BSP_DMA_CLK_ENABLE(dma_base);
    }
    if (config->rx_dma_stream != NULL) {
        DMA_TypeDef *dma_base = (DMA_TypeDef *)((uint32_t)config->rx_dma_stream & ~0x3FFUL);
        BSP_DMA_CLK_ENABLE(dma_base);
    }

    /* 使能中断 */
    IRQn_Type irqn = bsp_spi_get_irqn(config->instance);
    HAL_NVIC_SetPriority(irqn, BSP_NVIC_PRIORITY_SPI, 0);
    HAL_NVIC_EnableIRQ(irqn);

    return dev;
}

bsp_ret_t bsp_spi_deinit(bsp_spi_dev dev)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    /* 禁用中断 */
    IRQn_Type irqn = bsp_spi_get_irqn(dev->instance);
    HAL_NVIC_DisableIRQ(irqn);

    /* 复位 SPI */
    HAL_SPI_DeInit(&dev->handle);

    /* 复位软件 CS 引脚 */
    if (dev->nss == BSP_SPI_NSS_SOFT && dev->cs_port != NULL) {
        HAL_GPIO_DeInit(dev->cs_port, dev->cs_pin);
    }

    dev->busy     = 0;
    dev->callback = NULL;

    return BSP_OK;
}

bsp_ret_t bsp_spi_transmit(bsp_spi_dev dev, const uint8_t *data, size_t len,
                           uint32_t timeout)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }

    HAL_StatusTypeDef status = HAL_SPI_Transmit(&dev->handle, (uint8_t *)data, len, timeout);
    return bsp_spi_convert_status(status);
}

bsp_ret_t bsp_spi_receive(bsp_spi_dev dev, uint8_t *data, size_t len,
                          uint32_t timeout)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }

    HAL_StatusTypeDef status = HAL_SPI_Receive(&dev->handle, data, len, timeout);
    return bsp_spi_convert_status(status);
}

bsp_ret_t bsp_spi_transmit_receive(bsp_spi_dev dev,
                                   const uint8_t *tx_data,
                                   uint8_t *rx_data, size_t len,
                                   uint32_t timeout)
{
    if (dev == NULL || len == 0) {
        return BSP_ERR;
    }
    if (tx_data == NULL && rx_data == NULL) {
        return BSP_ERR;
    }

    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&dev->handle,
                                                       (uint8_t *)tx_data,
                                                       rx_data, len, timeout);
    return bsp_spi_convert_status(status);
}

/* ============================================================
 * 非阻塞（IT）接口
 * ============================================================ */

bsp_ret_t bsp_spi_transmit_it(bsp_spi_dev dev, const uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }
    if (dev->busy) {
        return BSP_BUSY;
    }

    size_t copy_len = (len > 256) ? 256 : len;
    memcpy(spi_tx_dma_buf[0], data, copy_len);

    HAL_StatusTypeDef status = HAL_SPI_Transmit_IT(&dev->handle, spi_tx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->busy = 1;
        return BSP_OK;
    }
    return bsp_spi_convert_status(status);
}

bsp_ret_t bsp_spi_receive_it(bsp_spi_dev dev, uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }
    if (dev->busy) {
        return BSP_BUSY;
    }

    size_t copy_len = (len > 256) ? 256 : len;
    memset(spi_rx_dma_buf[0], 0, copy_len);
    memcpy(data, spi_rx_dma_buf[0], copy_len);

    HAL_StatusTypeDef status = HAL_SPI_Receive_IT(&dev->handle, spi_rx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->busy = 1;
        return BSP_OK;
    }
    return bsp_spi_convert_status(status);
}

bsp_ret_t bsp_spi_transmit_receive_it(bsp_spi_dev dev,
                                      const uint8_t *tx_data,
                                      uint8_t *rx_data, size_t len)
{
    if (dev == NULL || len == 0) {
        return BSP_ERR;
    }
    if (dev->busy) {
        return BSP_BUSY;
    }

    size_t copy_len = (len > 256) ? 256 : len;
    if (tx_data) {
        memcpy(spi_tx_dma_buf[0], tx_data, copy_len);
    } else {
        memset(spi_tx_dma_buf[0], 0xFF, copy_len);
    }
    if (rx_data) {
        memcpy(spi_rx_dma_buf[0], rx_data, copy_len);
    } else {
        memset(spi_rx_dma_buf[0], 0, copy_len);
    }

    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive_IT(&dev->handle,
                                                          spi_tx_dma_buf[0],
                                                          spi_rx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->busy = 1;
        return BSP_OK;
    }
    return bsp_spi_convert_status(status);
}

/* ============================================================
 * 非阻塞（DMA）接口
 * ============================================================ */

bsp_ret_t bsp_spi_transmit_dma(bsp_spi_dev dev, const uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }
    if (dev->busy) {
        return BSP_BUSY;
    }

    size_t copy_len = (len > 256) ? 256 : len;
    memcpy(spi_tx_dma_buf[0], data, copy_len);

    HAL_StatusTypeDef status = HAL_SPI_Transmit_DMA(&dev->handle, spi_tx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->busy = 1;
        return BSP_OK;
    }
    return bsp_spi_convert_status(status);
}

bsp_ret_t bsp_spi_receive_dma(bsp_spi_dev dev, uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }
    if (dev->busy) {
        return BSP_BUSY;
    }

    size_t copy_len = (len > 256) ? 256 : len;
    memset(spi_rx_dma_buf[0], 0, copy_len);
    memcpy(data, spi_rx_dma_buf[0], copy_len);

    HAL_StatusTypeDef status = HAL_SPI_Receive_DMA(&dev->handle, spi_rx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->busy = 1;
        return BSP_OK;
    }
    return bsp_spi_convert_status(status);
}

bsp_ret_t bsp_spi_transmit_receive_dma(bsp_spi_dev dev,
                                       const uint8_t *tx_data,
                                       uint8_t *rx_data, size_t len)
{
    if (dev == NULL || len == 0) {
        return BSP_ERR;
    }
    if (dev->busy) {
        return BSP_BUSY;
    }

    size_t copy_len = (len > 256) ? 256 : len;
    if (tx_data) {
        memcpy(spi_tx_dma_buf[0], tx_data, copy_len);
    } else {
        memset(spi_tx_dma_buf[0], 0xFF, copy_len);
    }
    if (rx_data) {
        memcpy(spi_rx_dma_buf[0], rx_data, copy_len);
    } else {
        memset(spi_rx_dma_buf[0], 0, copy_len);
    }

    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive_DMA(&dev->handle,
                                                           spi_tx_dma_buf[0],
                                                           spi_rx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->busy = 1;
        return BSP_OK;
    }
    return bsp_spi_convert_status(status);
}

/* ============================================================
 * 片选控制（仅软件 NSS 模式）
 * ============================================================ */

bsp_ret_t bsp_spi_cs_low(bsp_spi_dev dev)
{
    if (dev == NULL || dev->nss != BSP_SPI_NSS_SOFT || dev->cs_port == NULL) {
        return BSP_ERR;
    }

    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
    return BSP_OK;
}

bsp_ret_t bsp_spi_cs_high(bsp_spi_dev dev)
{
    if (dev == NULL || dev->nss != BSP_SPI_NSS_SOFT || dev->cs_port == NULL) {
        return BSP_ERR;
    }

    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
    return BSP_OK;
}

/* ============================================================
 * 回调注册 / 轮询 / 实例获取
 * ============================================================ */

bsp_ret_t bsp_spi_register_callback(bsp_spi_dev dev,
                                    bsp_spi_callback_t callback, void *arg)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    dev->callback     = callback;
    dev->callback_arg = arg;
    return BSP_OK;
}

void bsp_spi_poll(bsp_spi_dev dev)
{
    if (dev == NULL) {
        return;
    }

    /* IT 和 DMA 模式需要调用 HAL_SPI_IRQHandler */
    HAL_SPI_IRQHandler(&dev->handle);
}

SPI_TypeDef *bsp_spi_get_instance(bsp_spi_dev dev)
{
    if (dev == NULL) {
        return NULL;
    }
    return dev->instance;
}
