/**
 * @file serial_manager.h
 * @brief 串口协议管理器
 * @details 设计思路参考 ArduPilot SerialManager：板级代码声明每个 UART
 *          承载的协议，上层业务只按协议查找串口，避免硬编码 USARTx。
 */
#ifndef SERIAL_MANAGER_H
#define SERIAL_MANAGER_H

#include "app.h"
#include "bsp_uart.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef SERIAL_MANAGER_MAX_PORTS
#define SERIAL_MANAGER_MAX_PORTS  8U
#endif

typedef enum {
    SERIAL_PROTOCOL_NONE    = -1,
    SERIAL_PROTOCOL_CONSOLE = 0,
    SERIAL_PROTOCOL_MAVLINK = 1,
    SERIAL_PROTOCOL_GPS     = 5,
    SERIAL_PROTOCOL_RCIN    = 23,
    SERIAL_PROTOCOL_CRSF    = 29,
    /* ELRS 接收机在线路上使用 CRSF 协议。保留 ELRS 别名，让业务代码能表达
     * “这是 ELRS 接收机”的意图，同时复用 CRSF 后端解析。
     */
    SERIAL_PROTOCOL_ELRS    = SERIAL_PROTOCOL_CRSF,
} serial_protocol_t;

typedef enum {
    SERIAL_OPTION_NONE        = 0,
    SERIAL_OPTION_INVERT_RX   = (1U << 0),
    SERIAL_OPTION_INVERT_TX   = (1U << 1),
    SERIAL_OPTION_HALF_DUPLEX = (1U << 2),
} serial_option_t;

/**
 * @brief 板级提供的静态串口配置
 *
 * BSP 负责物理 UART 初始化；SerialManager 保存相同的元数据，便于上层按
 * “第 1 个 ELRS 口”或“第 2 个 GPS 口”查找，而不需要知道板级引脚。
 */
typedef struct {
    uint8_t id;
    USART_TypeDef *instance;
    serial_protocol_t protocol;
    uint32_t baudrate;
    bsp_uart_word_length_t word_length;
    bsp_uart_stopbits_t stop_bits;
    bsp_uart_parity_t parity;
    bsp_uart_mode_t tx_mode;
    bsp_uart_mode_t rx_mode;
    uint32_t options;
} serial_port_config_t;

/**
 * @brief 运行期串口条目
 */
typedef struct {
    serial_port_config_t config;
    bsp_uart_dev uart;
} serial_port_t;

/**
 * @brief 清空已注册串口。板级重新注册 UART 前调用。
 */
void serial_manager_init(void);

/**
 * @brief 注册一个已经初始化完成的 UART 及其协议元数据。
 */
app_ret_t serial_manager_register_port(const serial_port_config_t *config,
                                       bsp_uart_dev uart);

/**
 * @brief 按板级 SERIALn 风格的 id 精确查找端口。
 */
const serial_port_t *serial_manager_get_port_by_id(uint8_t id);

/**
 * @brief 查找配置为指定协议的第 instance 个串口。
 * @param instance 0 表示第一个匹配项，1 表示第二个匹配项，依此类推。
 */
const serial_port_t *serial_manager_find_protocol(serial_protocol_t protocol,
                                                  uint8_t instance);
bsp_uart_dev serial_manager_get_uart_by_id(uint8_t id);
bsp_uart_dev serial_manager_find_uart(serial_protocol_t protocol,
                                      uint8_t instance);
uint32_t serial_manager_find_baudrate(serial_protocol_t protocol,
                                      uint8_t instance);
bool serial_manager_have_protocol(serial_protocol_t protocol,
                                  uint8_t instance);
bool serial_manager_protocol_match(serial_protocol_t wanted,
                                   serial_protocol_t configured);
const char *serial_manager_protocol_name(serial_protocol_t protocol);

#ifdef __cplusplus
}
#endif

#endif /* SERIAL_MANAGER_H */
