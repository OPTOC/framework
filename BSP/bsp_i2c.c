/**
 * @file bsp_i2c.c
 * @brief BSP I2C 层实现
 * @details 直接操作寄存器，零业务逻辑
 */
#include "bsp_i2c.h"
#include "bsp_board_conf.h"
#include <string.h>

/* ============================================================
 * I2C GPIO 复用配置表
 * ============================================================ */

/**
 * @brief I2C GPIO 配置
 */
typedef struct {
    GPIO_TypeDef  *scl_port;     /* SCL 端口 */
    uint16_t       scl_pin;      /* SCL 引脚 */
    GPIO_TypeDef  *sda_port;     /* SDA 端口 */
    uint16_t       sda_pin;      /* SDA 引脚 */
    uint8_t        af;           /* 复用功能（I2C 均为 AF4） */
} i2c_gpio_config_t;

/**
 * @brief 获取 I2C GPIO 配置（默认引脚映射，跨芯片仅修改此表）
 */
static const i2c_gpio_config_t *bsp_i2c_get_gpio_config(I2C_TypeDef *instance)
{
    static const i2c_gpio_config_t configs[] = {
        /* I2C1: PB8=SCL, PB9=SDA */
        {GPIOB, GPIO_PIN_8, GPIOB, GPIO_PIN_9, GPIO_AF4_I2C1},
        /* I2C2: PB10=SCL, PB11=SDA */
        {GPIOB, GPIO_PIN_10, GPIOB, GPIO_PIN_11, GPIO_AF4_I2C2},
        /* I2C3: PA8=SCL, PC9=SDA */
        {GPIOA, GPIO_PIN_8, GPIOC, GPIO_PIN_9, GPIO_AF4_I2C3},
    };

    if (instance == I2C1) return &configs[0];
    if (instance == I2C2) return &configs[1];
    if (instance == I2C3) return &configs[2];
    return NULL;
}

/**
 * @brief 配置 I2C GPIO 引脚（开漏 + 上拉）
 */
static void bsp_i2c_config_gpio(I2C_TypeDef *instance)
{
    const i2c_gpio_config_t *gpio_config = bsp_i2c_get_gpio_config(instance);
    if (gpio_config == NULL) {
        return;
    }

    GPIO_InitTypeDef gpio_init = {0};

    /* 使能 GPIO 时钟 */
    BSP_GPIO_CLK_ENABLE(gpio_config->scl_port);
    if (gpio_config->sda_port != gpio_config->scl_port) {
        BSP_GPIO_CLK_ENABLE(gpio_config->sda_port);
    }

    /* SCL 引脚：复用开漏 + 上拉 */
    gpio_init.Pin       = gpio_config->scl_pin;
    gpio_init.Mode      = GPIO_MODE_AF_OD;
    gpio_init.Pull      = GPIO_PULLUP;
    gpio_init.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio_init.Alternate = gpio_config->af;
    HAL_GPIO_Init(gpio_config->scl_port, &gpio_init);

    /* SDA 引脚：复用开漏 + 上拉 */
    gpio_init.Pin   = gpio_config->sda_pin;
    gpio_init.Alternate = gpio_config->af;
    HAL_GPIO_Init(gpio_config->sda_port, &gpio_init);
}

/* ============================================================
 * 内部类型定义
 * ============================================================ */

/**
 * @brief I2C 内部状态
 */
struct bsp_i2c_dev_s {
    I2C_TypeDef        *instance;     ///< I2C 外设基地址
    I2C_HandleTypeDef   handle;       ///< HAL I2C 句柄
    bsp_i2c_callback_t  callback;     ///< 事件回调
    void               *callback_arg; ///< 回调参数
    volatile uint8_t    busy;         ///< 忙标志
};

/* ============================================================
 * 静态配置区域
 * ============================================================ */

#define BSP_I2C_MAX_DEVICES  3

static struct bsp_i2c_dev_s i2c_devices[BSP_I2C_MAX_DEVICES];
static uint8_t i2c_device_count = 0;

/* DMA 缓冲区对齐 */
static uint8_t i2c_tx_dma_buf[BSP_I2C_MAX_DEVICES][256] __attribute__((aligned(4)));
static uint8_t i2c_rx_dma_buf[BSP_I2C_MAX_DEVICES][256] __attribute__((aligned(4)));

/* ============================================================
 * 内部函数
 * ============================================================ */

/**
 * @brief 查找 I2C 设备
 */
static struct bsp_i2c_dev_s *bsp_i2c_find_by_instance(I2C_TypeDef *instance)
{
    for (uint8_t i = 0; i < i2c_device_count; i++) {
        if (i2c_devices[i].instance == instance) {
            return &i2c_devices[i];
        }
    }
    return NULL;
}

/**
 * @brief 转换速率
 */
static uint32_t bsp_i2c_convert_speed(bsp_i2c_speed_t speed)
{
    switch (speed) {
        case BSP_I2C_SPEED_STANDARD:  return 100000;   /* 100kHz */
        case BSP_I2C_SPEED_FAST:      return 400000;   /* 400kHz */
        case BSP_I2C_SPEED_FAST_PLUS: return 1000000;  /* 1MHz */
        default:                      return 100000;
    }
}

/**
 * @brief 获取 I2C 事件中断号
 */
static IRQn_Type bsp_i2c_get_ev_irqn(I2C_TypeDef *instance)
{
    if (instance == I2C1) return I2C1_EV_IRQn;
    if (instance == I2C2) return I2C2_EV_IRQn;
    if (instance == I2C3) return I2C3_EV_IRQn;
    return I2C1_EV_IRQn;
}

/**
 * @brief 获取 I2C 错误中断号
 */
static IRQn_Type bsp_i2c_get_er_irqn(I2C_TypeDef *instance)
{
    if (instance == I2C1) return I2C1_ER_IRQn;
    if (instance == I2C2) return I2C2_ER_IRQn;
    if (instance == I2C3) return I2C3_ER_IRQn;
    return I2C1_ER_IRQn;
}

/**
 * @brief 转换 HAL 返回码
 */
static bsp_ret_t bsp_i2c_convert_status(HAL_StatusTypeDef status)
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

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    struct bsp_i2c_dev_s *dev = bsp_i2c_find_by_instance(hi2c->Instance);
    if (dev) {
        dev->busy = 0;
        if (dev->callback) {
            dev->callback(BSP_I2C_EVENT_TX_COMPLETE, dev->callback_arg);
        }
    }
}

void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    struct bsp_i2c_dev_s *dev = bsp_i2c_find_by_instance(hi2c->Instance);
    if (dev) {
        dev->busy = 0;
        if (dev->callback) {
            dev->callback(BSP_I2C_EVENT_RX_COMPLETE, dev->callback_arg);
        }
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    struct bsp_i2c_dev_s *dev = bsp_i2c_find_by_instance(hi2c->Instance);
    if (dev) {
        dev->busy = 0;
        if (dev->callback) {
            dev->callback(BSP_I2C_EVENT_ERROR, dev->callback_arg);
        }
    }
}

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

bsp_i2c_dev bsp_i2c_init(const bsp_i2c_config_t *config)
{
    if (config == NULL || config->instance == NULL) {
        return NULL;
    }

    if (i2c_device_count >= BSP_I2C_MAX_DEVICES) {
        return NULL;
    }

    /* 分配设备 */
    struct bsp_i2c_dev_s *dev = &i2c_devices[i2c_device_count++];
    memset(dev, 0, sizeof(*dev));

    dev->instance     = config->instance;
    dev->callback     = NULL;
    dev->callback_arg = NULL;
    dev->busy         = 0;

    /* 使能 I2C 时钟 */
    if (config->instance == I2C1) __HAL_RCC_I2C1_CLK_ENABLE();
    else if (config->instance == I2C2) __HAL_RCC_I2C2_CLK_ENABLE();
    else if (config->instance == I2C3) __HAL_RCC_I2C3_CLK_ENABLE();

    /* 配置 GPIO 复用 */
    bsp_i2c_config_gpio(config->instance);

    /* 配置 I2C 参数 */
    dev->handle.Instance             = config->instance;
    dev->handle.Init.ClockSpeed      = bsp_i2c_convert_speed(config->speed);
    dev->handle.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    dev->handle.Init.OwnAddress1     = config->own_address;
    dev->handle.Init.OwnAddress2     = 0;
    dev->handle.Init.AddressingMode  = (config->addr_mode == BSP_I2C_ADDR_10BIT)
                                       ? I2C_ADDRESSINGMODE_10BIT
                                       : I2C_ADDRESSINGMODE_7BIT;
    dev->handle.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    dev->handle.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    dev->handle.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;

    /* 初始化 I2C */
    if (HAL_I2C_Init(&dev->handle) != HAL_OK) {
        i2c_device_count--;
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
    IRQn_Type ev_irqn = bsp_i2c_get_ev_irqn(config->instance);
    IRQn_Type er_irqn = bsp_i2c_get_er_irqn(config->instance);
    HAL_NVIC_SetPriority(ev_irqn, BSP_NVIC_PRIORITY_I2C_EV, 0);
    HAL_NVIC_SetPriority(er_irqn, BSP_NVIC_PRIORITY_I2C_ER, 0);
    HAL_NVIC_EnableIRQ(ev_irqn);
    HAL_NVIC_EnableIRQ(er_irqn);

    return dev;
}

bsp_ret_t bsp_i2c_deinit(bsp_i2c_dev dev)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    /* 禁用中断 */
    IRQn_Type ev_irqn = bsp_i2c_get_ev_irqn(dev->instance);
    IRQn_Type er_irqn = bsp_i2c_get_er_irqn(dev->instance);
    HAL_NVIC_DisableIRQ(ev_irqn);
    HAL_NVIC_DisableIRQ(er_irqn);

    /* 复位 I2C */
    HAL_I2C_DeInit(&dev->handle);

    dev->busy     = 0;
    dev->callback = NULL;

    return BSP_OK;
}

bsp_ret_t bsp_i2c_master_transmit(bsp_i2c_dev dev, uint16_t addr,
                                  const uint8_t *data, size_t len,
                                  uint32_t timeout)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }

    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(&dev->handle, addr,
                                                       (uint8_t *)data, len, timeout);
    return bsp_i2c_convert_status(status);
}

bsp_ret_t bsp_i2c_master_receive(bsp_i2c_dev dev, uint16_t addr,
                                 uint8_t *data, size_t len,
                                 uint32_t timeout)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }

    HAL_StatusTypeDef status = HAL_I2C_Master_Receive(&dev->handle, addr,
                                                      data, len, timeout);
    return bsp_i2c_convert_status(status);
}

bsp_ret_t bsp_i2c_mem_write(bsp_i2c_dev dev, uint16_t addr, uint16_t reg,
                            uint8_t reg_size, const uint8_t *data, size_t len,
                            uint32_t timeout)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }

    uint16_t mem_addr_size = (reg_size == 2) ? I2C_MEMADD_SIZE_16BIT : I2C_MEMADD_SIZE_8BIT;
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(&dev->handle, addr, reg,
                                                 mem_addr_size,
                                                 (uint8_t *)data, len, timeout);
    return bsp_i2c_convert_status(status);
}

bsp_ret_t bsp_i2c_mem_read(bsp_i2c_dev dev, uint16_t addr, uint16_t reg,
                           uint8_t reg_size, uint8_t *data, size_t len,
                           uint32_t timeout)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }

    uint16_t mem_addr_size = (reg_size == 2) ? I2C_MEMADD_SIZE_16BIT : I2C_MEMADD_SIZE_8BIT;
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&dev->handle, addr, reg,
                                                mem_addr_size,
                                                data, len, timeout);
    return bsp_i2c_convert_status(status);
}

bsp_ret_t bsp_i2c_is_device_ready(bsp_i2c_dev dev, uint16_t addr,
                                  uint32_t trials, uint32_t timeout)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    HAL_StatusTypeDef status = HAL_I2C_IsDeviceReady(&dev->handle, addr,
                                                     trials, timeout);
    return bsp_i2c_convert_status(status);
}

/* ============================================================
 * 非阻塞（IT）接口
 * ============================================================ */

bsp_ret_t bsp_i2c_master_transmit_it(bsp_i2c_dev dev, uint16_t addr,
                                     const uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }
    if (dev->busy) {
        return BSP_BUSY;
    }

    size_t copy_len = (len > 256) ? 256 : len;
    memcpy(i2c_tx_dma_buf[0], data, copy_len);

    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit_IT(&dev->handle, addr,
                                                          i2c_tx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->busy = 1;
        return BSP_OK;
    }
    return bsp_i2c_convert_status(status);
}

bsp_ret_t bsp_i2c_master_receive_it(bsp_i2c_dev dev, uint16_t addr,
                                    uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }
    if (dev->busy) {
        return BSP_BUSY;
    }

    size_t copy_len = (len > 256) ? 256 : len;
    memcpy(i2c_rx_dma_buf[0], data, copy_len);

    HAL_StatusTypeDef status = HAL_I2C_Master_Receive_IT(&dev->handle, addr,
                                                         i2c_rx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->busy = 1;
        return BSP_OK;
    }
    return bsp_i2c_convert_status(status);
}

bsp_ret_t bsp_i2c_mem_write_it(bsp_i2c_dev dev, uint16_t addr, uint16_t reg,
                               uint8_t reg_size, const uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }
    if (dev->busy) {
        return BSP_BUSY;
    }

    size_t copy_len = (len > 256) ? 256 : len;
    memcpy(i2c_tx_dma_buf[0], data, copy_len);

    uint16_t mem_addr_size = (reg_size == 2) ? I2C_MEMADD_SIZE_16BIT : I2C_MEMADD_SIZE_8BIT;
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write_IT(&dev->handle, addr, reg,
                                                    mem_addr_size,
                                                    i2c_tx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->busy = 1;
        return BSP_OK;
    }
    return bsp_i2c_convert_status(status);
}

bsp_ret_t bsp_i2c_mem_read_it(bsp_i2c_dev dev, uint16_t addr, uint16_t reg,
                              uint8_t reg_size, uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }
    if (dev->busy) {
        return BSP_BUSY;
    }

    size_t copy_len = (len > 256) ? 256 : len;
    memcpy(i2c_rx_dma_buf[0], data, copy_len);

    uint16_t mem_addr_size = (reg_size == 2) ? I2C_MEMADD_SIZE_16BIT : I2C_MEMADD_SIZE_8BIT;
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read_IT(&dev->handle, addr, reg,
                                                   mem_addr_size,
                                                   i2c_rx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->busy = 1;
        return BSP_OK;
    }
    return bsp_i2c_convert_status(status);
}

/* ============================================================
 * 非阻塞（DMA）接口
 * ============================================================ */

bsp_ret_t bsp_i2c_master_transmit_dma(bsp_i2c_dev dev, uint16_t addr,
                                      const uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }
    if (dev->busy) {
        return BSP_BUSY;
    }

    size_t copy_len = (len > 256) ? 256 : len;
    memcpy(i2c_tx_dma_buf[0], data, copy_len);

    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit_DMA(&dev->handle, addr,
                                                           i2c_tx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->busy = 1;
        return BSP_OK;
    }
    return bsp_i2c_convert_status(status);
}

bsp_ret_t bsp_i2c_master_receive_dma(bsp_i2c_dev dev, uint16_t addr,
                                     uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }
    if (dev->busy) {
        return BSP_BUSY;
    }

    size_t copy_len = (len > 256) ? 256 : len;
    memcpy(i2c_rx_dma_buf[0], data, copy_len);

    HAL_StatusTypeDef status = HAL_I2C_Master_Receive_DMA(&dev->handle, addr,
                                                          i2c_rx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->busy = 1;
        return BSP_OK;
    }
    return bsp_i2c_convert_status(status);
}

bsp_ret_t bsp_i2c_mem_write_dma(bsp_i2c_dev dev, uint16_t addr, uint16_t reg,
                                uint8_t reg_size, const uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }
    if (dev->busy) {
        return BSP_BUSY;
    }

    size_t copy_len = (len > 256) ? 256 : len;
    memcpy(i2c_tx_dma_buf[0], data, copy_len);

    uint16_t mem_addr_size = (reg_size == 2) ? I2C_MEMADD_SIZE_16BIT : I2C_MEMADD_SIZE_8BIT;
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write_DMA(&dev->handle, addr, reg,
                                                     mem_addr_size,
                                                     i2c_tx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->busy = 1;
        return BSP_OK;
    }
    return bsp_i2c_convert_status(status);
}

bsp_ret_t bsp_i2c_mem_read_dma(bsp_i2c_dev dev, uint16_t addr, uint16_t reg,
                               uint8_t reg_size, uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }
    if (dev->busy) {
        return BSP_BUSY;
    }

    size_t copy_len = (len > 256) ? 256 : len;
    memcpy(i2c_rx_dma_buf[0], data, copy_len);

    uint16_t mem_addr_size = (reg_size == 2) ? I2C_MEMADD_SIZE_16BIT : I2C_MEMADD_SIZE_8BIT;
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read_DMA(&dev->handle, addr, reg,
                                                    mem_addr_size,
                                                    i2c_rx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->busy = 1;
        return BSP_OK;
    }
    return bsp_i2c_convert_status(status);
}

bsp_ret_t bsp_i2c_register_callback(bsp_i2c_dev dev,
                                    bsp_i2c_callback_t callback, void *arg)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    dev->callback     = callback;
    dev->callback_arg = arg;
    return BSP_OK;
}

void bsp_i2c_poll(bsp_i2c_dev dev)
{
    if (dev == NULL) {
        return;
    }

    /* IT 和 DMA 模式需要调用 HAL_I2C_EV_IRQHandler 与 HAL_I2C_ER_IRQHandler */
    if (dev->handle.Instance == I2C1) {
        HAL_I2C_EV_IRQHandler(&dev->handle);
        HAL_I2C_ER_IRQHandler(&dev->handle);
    } else if (dev->handle.Instance == I2C2) {
        HAL_I2C_EV_IRQHandler(&dev->handle);
        HAL_I2C_ER_IRQHandler(&dev->handle);
    } else if (dev->handle.Instance == I2C3) {
        HAL_I2C_EV_IRQHandler(&dev->handle);
        HAL_I2C_ER_IRQHandler(&dev->handle);
    }
}

I2C_TypeDef *bsp_i2c_get_instance(bsp_i2c_dev dev)
{
    if (dev == NULL) {
        return NULL;
    }
    return dev->instance;
}
