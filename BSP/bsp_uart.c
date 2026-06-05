/**
 * @file bsp_uart.c
 * @brief BSP UART 层实现
 * @details 直接操作寄存器，零业务逻辑
 */
#include "bsp_uart.h"
#include "bsp_board_conf.h"
#include <string.h>

/* ============================================================
 * UART GPIO 复用配置表
 * ============================================================ */

/**
 * @brief UART GPIO 配置
 */
typedef struct {
    GPIO_TypeDef  *tx_port;      /* TX 端口 */
    uint16_t      tx_pin;         /* TX 引脚 */
    uint8_t       tx_af;          /* TX 复用功能 */
    GPIO_TypeDef  *rx_port;      /* RX 端口 */
    uint16_t      rx_pin;         /* RX 引脚 */
    uint8_t       rx_af;          /* RX 复用功能 */
} uart_gpio_config_t;

/**
 * @brief 获取 UART GPIO 配置
 */
static const uart_gpio_config_t *bsp_uart_get_gpio_config(USART_TypeDef *instance)
{
    static const uart_gpio_config_t configs[] = {
        /* UART1: PA9=TX, PA10=RX */
        {GPIOA, GPIO_PIN_9, GPIO_AF7_USART1, GPIOA, GPIO_PIN_10, GPIO_AF7_USART1},
        /* UART2: PA2=TX, PA3=RX */
        {GPIOA, GPIO_PIN_2, GPIO_AF7_USART2, GPIOA, GPIO_PIN_3, GPIO_AF7_USART2},
        /* UART3: PB10=TX, PB11=RX */
        {GPIOB, GPIO_PIN_10, GPIO_AF7_USART3, GPIOB, GPIO_PIN_11, GPIO_AF7_USART3},
        /* UART4: PC10=TX, PC11=RX */
        {GPIOC, GPIO_PIN_10, GPIO_AF8_UART4, GPIOC, GPIO_PIN_11, GPIO_AF8_UART4},
        /* UART5: PC12=TX, PD2=RX */
        {GPIOC, GPIO_PIN_12, GPIO_AF8_UART5, GPIOD, GPIO_PIN_2, GPIO_AF8_UART5},
        /* USART6: PC6=TX, PC7=RX */
        {GPIOC, GPIO_PIN_6, GPIO_AF8_USART6, GPIOC, GPIO_PIN_7, GPIO_AF8_USART6},
    };

    if (instance == USART1) return &configs[0];
    if (instance == USART2) return &configs[1];
    if (instance == USART3) return &configs[2];
    if (instance == UART4)  return &configs[3];
    if (instance == UART5)  return &configs[4];
    if (instance == USART6) return &configs[5];
    return NULL;
}

/**
 * @brief 配置 UART GPIO 引脚
 */
static void bsp_uart_config_gpio(USART_TypeDef *instance)
{
    const uart_gpio_config_t *gpio_config = bsp_uart_get_gpio_config(instance);
    if (gpio_config == NULL) {
        return;
    }

    GPIO_InitTypeDef gpio_init = {0};

    /* 使能 GPIO 时钟 */
    BSP_GPIO_CLK_ENABLE(gpio_config->tx_port);
    BSP_GPIO_CLK_ENABLE(gpio_config->rx_port);

    /* 配置 TX 引脚 */
    gpio_init.Pin       = gpio_config->tx_pin;
    gpio_init.Mode      = GPIO_MODE_AF_PP;
    gpio_init.Pull      = GPIO_NOPULL;
    gpio_init.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio_init.Alternate = gpio_config->tx_af;
    HAL_GPIO_Init(gpio_config->tx_port, &gpio_init);

    /* 配置 RX 引脚 */
    gpio_init.Pin       = gpio_config->rx_pin;
    gpio_init.Mode      = GPIO_MODE_AF_PP;  /* STM32 UART RX 复用推挽亦可 */
    gpio_init.Pull      = GPIO_PULLUP;      /* RX 上拉 */
    gpio_init.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio_init.Alternate = gpio_config->rx_af;
    HAL_GPIO_Init(gpio_config->rx_port, &gpio_init);
}

/* ============================================================
 * 内部类型定义
 * ============================================================ */

/**
 * @brief UART 内部状态
 */
struct bsp_uart_dev_s {
    USART_TypeDef        *instance;      ///< UART 外设基地址
    UART_HandleTypeDef    handle;         ///< HAL UART 句柄
    bsp_uart_mode_t       tx_mode;        ///< TX 传输模式
    bsp_uart_mode_t       rx_mode;        ///< RX 传输模式
    bsp_uart_callback_t   callback;       ///< 事件回调
    void                 *callback_arg;   ///< 回调参数
    volatile uint8_t      tx_busy;       ///< TX 忙标志
    volatile uint8_t      rx_busy;       ///< RX 忙标志
    uint8_t              *rx_buf;        ///< RX 缓冲区指针
    size_t                rx_len;        ///< RX 期望长度
    size_t                rx_count;      ///< RX 已接收长度
};

/* ============================================================
 * 静态配置区域
 * ============================================================ */

#define BSP_UART_MAX_DEVICES  4

static struct bsp_uart_dev_s uart_devices[BSP_UART_MAX_DEVICES];
static uint8_t uart_device_count = 0;

/* DMA 缓冲区对齐 */
static uint8_t uart_tx_dma_buf[BSP_UART_MAX_DEVICES][256] __attribute__((aligned(4)));
static uint8_t uart_rx_dma_buf[BSP_UART_MAX_DEVICES][256] __attribute__((aligned(4)));

/* ============================================================
 * 内部函数
 * ============================================================ */

/**
 * @brief 查找 UART 设备
 */
static struct bsp_uart_dev_s *bsp_uart_find_by_instance(USART_TypeDef *instance)
{
    for (uint8_t i = 0; i < uart_device_count; i++) {
        if (uart_devices[i].instance == instance) {
            return &uart_devices[i];
        }
    }
    return NULL;
}

/**
 * @brief 转换数据位长度
 */
static uint32_t bsp_uart_convert_wordlen(bsp_uart_word_length_t word_len)
{
    return (word_len == BSP_UART_WORDLENGTH_9B) ? UART_WORDLENGTH_9B : UART_WORDLENGTH_8B;
}

/**
 * @brief 转换停止位
 */
static uint32_t bsp_uart_convert_stopbits(bsp_uart_stopbits_t stop_bits)
{
    return (stop_bits == BSP_UART_STOPBITS_2) ? UART_STOPBITS_2 : UART_STOPBITS_1;
}

/**
 * @brief 转换校验位
 */
static uint32_t bsp_uart_convert_parity(bsp_uart_parity_t parity)
{
    switch (parity) {
        case BSP_UART_PARITY_EVEN:
            return UART_PARITY_EVEN;
        case BSP_UART_PARITY_ODD:
            return UART_PARITY_ODD;
        default:
            return UART_PARITY_NONE;
    }
}

/**
 * @brief 获取 UART 中断号
 */
static IRQn_Type bsp_uart_get_irqn(USART_TypeDef *instance)
{
    if (instance == USART1) return USART1_IRQn;
    if (instance == USART2) return USART2_IRQn;
    if (instance == USART3) return USART3_IRQn;
    if (instance == UART4)  return UART4_IRQn;
    if (instance == UART5)  return UART5_IRQn;
    if (instance == USART6) return USART6_IRQn;
    return USART1_IRQn;
}

/**
 * @brief 触发 TX 完成回调
 */
static void bsp_uart_tx_complete(struct bsp_uart_dev_s *dev)
{
    if (dev->callback) {
        dev->callback(BSP_UART_EVENT_TX_COMPLETE, NULL, 0, dev->callback_arg);
    }
    dev->tx_busy = 0;
}

/**
 * @brief 触发 RX 完成回调
 */
static void bsp_uart_rx_complete(struct bsp_uart_dev_s *dev)
{
    if (dev->callback && dev->rx_buf) {
        dev->callback(BSP_UART_EVENT_RX_COMPLETE, dev->rx_buf, dev->rx_count, dev->callback_arg);
    }
    dev->rx_busy = 0;
    dev->rx_buf = NULL;
}

/* ============================================================
 * HAL 回调处理
 * ============================================================ */

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    struct bsp_uart_dev_s *dev = bsp_uart_find_by_instance(huart->Instance);
    if (dev) {
        bsp_uart_tx_complete(dev);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    struct bsp_uart_dev_s *dev = bsp_uart_find_by_instance(huart->Instance);
    if (dev) {
        dev->rx_count = dev->rx_len;
        bsp_uart_rx_complete(dev);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    struct bsp_uart_dev_s *dev = bsp_uart_find_by_instance(huart->Instance);
    if (dev) {
        dev->tx_busy = 0;
        dev->rx_busy = 0;
        if (dev->callback) {
            dev->callback(BSP_UART_EVENT_ERROR, NULL, 0, dev->callback_arg);
        }
    }
}

/* ============================================================
 * 公共 API 实现
 * ============================================================ */

bsp_uart_dev bsp_uart_init(const bsp_uart_config_t *config)
{
    if (config == NULL || config->instance == NULL) {
        return NULL;
    }

    if (uart_device_count >= BSP_UART_MAX_DEVICES) {
        return NULL;
    }

    /* 分配设备 */
    struct bsp_uart_dev_s *dev = &uart_devices[uart_device_count++];
    memset(dev, 0, sizeof(*dev));

    /* 保存配置 */
    dev->instance = config->instance;
    dev->tx_mode  = config->tx_mode;
    dev->rx_mode  = config->rx_mode;
    dev->tx_busy  = 0;
    dev->rx_busy  = 0;

    /* 使能时钟 */
    BSP_UART_CLK_ENABLE(config->instance);

    /* 配置 GPIO 复用功能 */
    bsp_uart_config_gpio(config->instance);

    /* 配置 UART 参数 */
    dev->handle.Instance        = config->instance;
    dev->handle.Init.BaudRate   = config->baudrate;
    dev->handle.Init.WordLength = bsp_uart_convert_wordlen(config->word_length);
    dev->handle.Init.StopBits   = bsp_uart_convert_stopbits(config->stop_bits);
    dev->handle.Init.Parity     = bsp_uart_convert_parity(config->parity);
    dev->handle.Init.Mode       = UART_MODE_TX_RX;
    dev->handle.Init.HwFlowCtl  = UART_HWCONTROL_NONE;
    dev->handle.Init.OverSampling = UART_OVERSAMPLING_16;

    /* 初始化 UART */
    if (HAL_UART_Init(&dev->handle) != HAL_OK) {
        uart_device_count--;
        return NULL;
    }

    /* 配置 DMA（如果使用） */
    if (config->tx_mode == BSP_UART_MODE_DMA && config->tx_dma_stream != NULL) {
        DMA_TypeDef *dma_base = (DMA_TypeDef *)((uint32_t)config->tx_dma_stream & ~0x3FFUL);
        BSP_DMA_CLK_ENABLE(dma_base);
    }

    if (config->rx_mode == BSP_UART_MODE_DMA && config->rx_dma_stream != NULL) {
        DMA_TypeDef *dma_base = (DMA_TypeDef *)((uint32_t)config->rx_dma_stream & ~0x3FFUL);
        BSP_DMA_CLK_ENABLE(dma_base);
    }

    /* 使能中断 */
    IRQn_Type irqn = bsp_uart_get_irqn(config->instance);
    HAL_NVIC_EnableIRQ(irqn);
    HAL_NVIC_SetPriority(irqn, BSP_NVIC_PRIORITY_UART_RX, 0);

    return dev;
}

bsp_ret_t bsp_uart_deinit(bsp_uart_dev dev)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    /* 禁用中断 */
    IRQn_Type irqn = bsp_uart_get_irqn(dev->instance);
    HAL_NVIC_DisableIRQ(irqn);

    /* 复位 UART */
    HAL_UART_DeInit(&dev->handle);

    dev->tx_busy = 0;
    dev->rx_busy = 0;
    dev->callback = NULL;

    return BSP_OK;
}

bsp_ret_t bsp_uart_send(bsp_uart_dev dev, const uint8_t *data, size_t len, uint32_t timeout)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }

    HAL_StatusTypeDef status = HAL_UART_Transmit(&dev->handle, (uint8_t *)data, len, timeout);
    switch (status) {
        case HAL_OK:
            return BSP_OK;
        case HAL_TIMEOUT:
            return BSP_TIMEOUT;
        default:
            return BSP_ERR;
    }
}

bsp_ret_t bsp_uart_receive(bsp_uart_dev dev, uint8_t *data, size_t len, uint32_t timeout)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }

    HAL_StatusTypeDef status = HAL_UART_Receive(&dev->handle, data, len, timeout);
    switch (status) {
        case HAL_OK:
            return BSP_OK;
        case HAL_TIMEOUT:
            return BSP_TIMEOUT;
        default:
            return BSP_ERR;
    }
}

bsp_ret_t bsp_uart_send_it(bsp_uart_dev dev, const uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }

    if (dev->tx_busy) {
        return BSP_BUSY;
    }

    /* 复制数据到 DMA 缓冲区 */
    size_t copy_len = (len > 256) ? 256 : len;
    memcpy(uart_tx_dma_buf[0], data, copy_len);

    HAL_StatusTypeDef status = HAL_UART_Transmit_IT(&dev->handle, uart_tx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->tx_busy = 1;
        return BSP_OK;
    }
    return BSP_ERR;
}

bsp_ret_t bsp_uart_receive_it(bsp_uart_dev dev, uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }

    if (dev->rx_busy) {
        return BSP_BUSY;
    }

    dev->rx_buf   = data;
    dev->rx_len   = len;
    dev->rx_count = 0;

    /* 复制到 DMA 缓冲区 */
    size_t copy_len = (len > 256) ? 256 : len;
    memcpy(uart_rx_dma_buf[0], data, copy_len);

    HAL_StatusTypeDef status = HAL_UART_Receive_IT(&dev->handle, uart_rx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->rx_busy = 1;
        return BSP_OK;
    }
    return BSP_ERR;
}

bsp_ret_t bsp_uart_send_dma(bsp_uart_dev dev, const uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }

    if (dev->tx_busy) {
        return BSP_BUSY;
    }

    /* 复制数据到 DMA 缓冲区 */
    size_t copy_len = (len > 256) ? 256 : len;
    memcpy(uart_tx_dma_buf[0], data, copy_len);

    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(&dev->handle, uart_tx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->tx_busy = 1;
        return BSP_OK;
    }
    return BSP_ERR;
}

bsp_ret_t bsp_uart_receive_dma(bsp_uart_dev dev, uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }

    if (dev->rx_busy) {
        return BSP_BUSY;
    }

    dev->rx_buf   = data;
    dev->rx_len   = len;
    dev->rx_count = 0;

    /* 复制到 DMA 缓冲区 */
    size_t copy_len = (len > 256) ? 256 : len;
    memcpy(uart_rx_dma_buf[0], data, copy_len);

    HAL_StatusTypeDef status = HAL_UART_Receive_DMA(&dev->handle, uart_rx_dma_buf[0], copy_len);
    if (status == HAL_OK) {
        dev->rx_busy = 1;
        return BSP_OK;
    }
    return BSP_ERR;
}

bsp_ret_t bsp_uart_register_callback(bsp_uart_dev dev, bsp_uart_callback_t callback, void *arg)
{
    if (dev == NULL) {
        return BSP_ERR;
    }

    dev->callback = callback;
    dev->callback_arg = arg;
    return BSP_OK;
}

void bsp_uart_poll(bsp_uart_dev dev)
{
    if (dev == NULL) {
        return;
    }

    /* IT 和 DMA 模式需要调用 HAL_UART_IRQHandler */
    HAL_UART_IRQHandler(&dev->handle);
}

USART_TypeDef *bsp_uart_get_instance(bsp_uart_dev dev)
{
    if (dev == NULL) {
        return NULL;
    }
    return dev->instance;
}
