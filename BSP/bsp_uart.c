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

#define BSP_UART_MAX_DEVICES     8U
#define BSP_UART_ASYNC_BUF_SIZE  256U
#define BSP_UART_RX_FIFO_SIZE    512U

static struct bsp_uart_dev_s uart_devices[BSP_UART_MAX_DEVICES];
static uint8_t uart_device_count = 0;

/* 异步发送需要在 HAL 完成前保持数据有效，因此为每个 UART 保留独立的发送暂存区。 */
static uint8_t uart_tx_dma_buf[BSP_UART_MAX_DEVICES][BSP_UART_ASYNC_BUF_SIZE] __attribute__((aligned(4)));
static uint8_t uart_rx_fifo[BSP_UART_MAX_DEVICES][BSP_UART_RX_FIFO_SIZE];
static volatile uint16_t uart_rx_fifo_head[BSP_UART_MAX_DEVICES];
static volatile uint16_t uart_rx_fifo_tail[BSP_UART_MAX_DEVICES];
static volatile uint32_t uart_rx_fifo_overflow[BSP_UART_MAX_DEVICES];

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

static uint8_t bsp_uart_get_index(const struct bsp_uart_dev_s *dev)
{
    /* dev 均来自 uart_devices 静态池，指针差值就是对应 FIFO 下标。 */
    return (uint8_t)(dev - uart_devices);
}

static void bsp_uart_rx_fifo_reset(struct bsp_uart_dev_s *dev)
{
    uint8_t index = bsp_uart_get_index(dev);
    uart_rx_fifo_head[index] = 0U;
    uart_rx_fifo_tail[index] = 0U;
    uart_rx_fifo_overflow[index] = 0U;
}

static void bsp_uart_rx_fifo_push(struct bsp_uart_dev_s *dev, uint8_t byte)
{
    uint8_t index = bsp_uart_get_index(dev);
    uint16_t head = uart_rx_fifo_head[index];
    uint16_t next = (uint16_t)((head + 1U) % BSP_UART_RX_FIFO_SIZE);

    if (next == uart_rx_fifo_tail[index]) {
        /* FIFO 满时丢弃最旧字节，优先保留最新串口流，便于 CRSF 重新同步帧头。 */
        uart_rx_fifo_tail[index] = (uint16_t)((uart_rx_fifo_tail[index] + 1U) % BSP_UART_RX_FIFO_SIZE);
        uart_rx_fifo_overflow[index]++;
    }

    uart_rx_fifo[index][head] = byte;
    uart_rx_fifo_head[index] = next;
}

static size_t bsp_uart_rx_fifo_read(struct bsp_uart_dev_s *dev, uint8_t *data, size_t len)
{
    size_t count = 0U;
    uint8_t index = bsp_uart_get_index(dev);

    while (count < len) {
        /* head/tail 会在中断和任务上下文同时访问，这里只保护一次出队操作。 */
        __disable_irq();
        if (uart_rx_fifo_tail[index] == uart_rx_fifo_head[index]) {
            __enable_irq();
            break;
        }

        data[count++] = uart_rx_fifo[index][uart_rx_fifo_tail[index]];
        uart_rx_fifo_tail[index] = (uint16_t)((uart_rx_fifo_tail[index] + 1U) % BSP_UART_RX_FIFO_SIZE);
        __enable_irq();
    }

    return count;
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
    bsp_uart_rx_fifo_reset(dev);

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
    __HAL_UART_ENABLE_IT(&dev->handle, UART_IT_RXNE);
    __HAL_UART_ENABLE_IT(&dev->handle, UART_IT_ERR);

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

    /* 接收统一走中断 FIFO。
     * 这样高速 CRSF/ELRS 字节流不会依赖上层轮询频率，也避免 HAL_UART_Receive
     * 在 timeout=0 时只能碰巧拿到当前字节的问题。
     */
    size_t received = 0U;
    uint32_t start_ms = HAL_GetTick();

    while (received < len) {
        received += bsp_uart_rx_fifo_read(dev, &data[received], len - received);
        if (received == len) {
            return BSP_OK;
        }

        if (timeout == 0U || (HAL_GetTick() - start_ms) >= timeout) {
            return BSP_TIMEOUT;
        }
    }

    return BSP_OK;
}

bsp_ret_t bsp_uart_send_it(bsp_uart_dev dev, const uint8_t *data, size_t len)
{
    if (dev == NULL || data == NULL || len == 0) {
        return BSP_ERR;
    }

    if (dev->tx_busy) {
        return BSP_BUSY;
    }

    /*
     * IT 发送返回后 HAL 仍可能继续访问发送缓冲区，不能直接引用调用方临时内存。
     * 按 UART 设备下标选择独立暂存区，避免多串口异步发送互相覆盖。
     */
    uint8_t index = bsp_uart_get_index(dev);
    size_t copy_len = (len > BSP_UART_ASYNC_BUF_SIZE) ? BSP_UART_ASYNC_BUF_SIZE : len;
    memcpy(uart_tx_dma_buf[index], data, copy_len);

    HAL_StatusTypeDef status = HAL_UART_Transmit_IT(&dev->handle, uart_tx_dma_buf[index], copy_len);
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
    if (len > 0xFFFFU) {
        return BSP_ERR;
    }

    if (dev->rx_busy) {
        return BSP_BUSY;
    }

    dev->rx_buf   = data;
    dev->rx_len   = len;
    dev->rx_count = 0;

    /*
     * 接收缓冲区由调用方提供并保持到 RX_COMPLETE 回调结束。
     * 直接让 HAL 写入该缓冲区，避免先前使用内部暂存区时回调拿不到实际数据。
     */
    HAL_StatusTypeDef status = HAL_UART_Receive_IT(&dev->handle, data, (uint16_t)len);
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

    /*
     * DMA 发送同样要求源缓冲区在传输完成前保持有效。
     * 每个 UART 使用独立暂存区，避免 UART5/UART6 等并发发送时覆盖。
     */
    uint8_t index = bsp_uart_get_index(dev);
    size_t copy_len = (len > BSP_UART_ASYNC_BUF_SIZE) ? BSP_UART_ASYNC_BUF_SIZE : len;
    memcpy(uart_tx_dma_buf[index], data, copy_len);

    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(&dev->handle, uart_tx_dma_buf[index], copy_len);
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
    if (len > 0xFFFFU) {
        return BSP_ERR;
    }

    if (dev->rx_busy) {
        return BSP_BUSY;
    }

    dev->rx_buf   = data;
    dev->rx_len   = len;
    dev->rx_count = 0;

    /*
     * DMA 接收直接写入调用方缓冲区；调用方必须保证缓冲区生命周期覆盖整个传输。
     * STM32F4 无数据 Cache，一般不需要额外做 Cache clean/invalidate。
     */
    HAL_StatusTypeDef status = HAL_UART_Receive_DMA(&dev->handle, data, (uint16_t)len);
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

void bsp_uart_irq_handler(USART_TypeDef *instance)
{
    struct bsp_uart_dev_s *dev = bsp_uart_find_by_instance(instance);
    if (dev == NULL) {
        return;
    }

    if ((dev->tx_busy && dev->tx_mode == BSP_UART_MODE_IT) ||
        (dev->rx_busy && dev->rx_mode == BSP_UART_MODE_IT)) {
        /*
         * 用户显式启动 HAL IT 发送/接收时，中断必须交给 HAL 状态机处理。
         * 否则 BSP FIFO 会先读取 DR 清掉 RXNE，导致 HAL 接收不到数据，
         * RX_COMPLETE 回调也就不会按预期触发。
         */
        HAL_UART_IRQHandler(&dev->handle);
        return;
    }

    uint32_t sr = instance->SR;

    if ((sr & USART_SR_RXNE) != 0U) {
        /* 读 SR 后读 DR 会清除 RXNE；若同时存在 ORE，也会释放接收状态。 */
        uint8_t byte = (uint8_t)(instance->DR & 0xFFU);
        bsp_uart_rx_fifo_push(dev, byte);
    } else if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0U) {
        /* 没有有效字节时仍需读 DR 清错误，避免后续 RXNE 不再触发。 */
        volatile uint32_t dummy = instance->DR;
        (void)dummy;
    }
}

USART_TypeDef *bsp_uart_get_instance(bsp_uart_dev dev)
{
    if (dev == NULL) {
        return NULL;
    }
    return dev->instance;
}
