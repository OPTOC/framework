/**
 * @file serial_manager.c
 * @brief 串口协议管理器
 */
#include "serial_manager.h"

#include <string.h>

static serial_port_t s_ports[SERIAL_MANAGER_MAX_PORTS];
static uint8_t s_port_count;

void serial_manager_init(void)
{
    memset(s_ports, 0, sizeof(s_ports));
    s_port_count = 0;
}

app_ret_t serial_manager_register_port(const serial_port_config_t *config,
                                       bsp_uart_dev uart)
{
    if (config == NULL || uart == NULL) {
        return APP_NULL;
    }
    if (s_port_count >= SERIAL_MANAGER_MAX_PORTS) {
        return APP_ERR;
    }

    /* 只保存 UART 句柄和协议元数据，不接管 UART 生命周期。
     * 这样 BSP 仍负责硬件初始化/反初始化，业务层只按协议查询端口。
     */
    s_ports[s_port_count].config = *config;
    s_ports[s_port_count].uart = uart;
    s_port_count++;
    return APP_OK;
}

const serial_port_t *serial_manager_get_port_by_id(uint8_t id)
{
    for (uint8_t i = 0; i < s_port_count; i++) {
        if (s_ports[i].config.id == id) {
            return &s_ports[i];
        }
    }
    return NULL;
}

bool serial_manager_protocol_match(serial_protocol_t wanted,
                                   serial_protocol_t configured)
{
    if (wanted == configured) {
        return true;
    }

    /* ELRS 在板级/业务层可以单独命名，但 UART 线上协议就是 CRSF。
     * 因此查找时把 ELRS 和 CRSF 视为同一种协议。
     */
    if ((wanted == SERIAL_PROTOCOL_ELRS || wanted == SERIAL_PROTOCOL_CRSF) &&
        (configured == SERIAL_PROTOCOL_ELRS || configured == SERIAL_PROTOCOL_CRSF)) {
        return true;
    }

    return false;
}

const serial_port_t *serial_manager_find_protocol(serial_protocol_t protocol,
                                                  uint8_t instance)
{
    uint8_t match_count = 0;

    /* 匹配顺序就是板级注册顺序。这里沿用 APM 的 instance 概念：
     * instance 0 表示该协议的第一个串口，instance 1 表示第二个。
     */
    for (uint8_t i = 0; i < s_port_count; i++) {
        if (!serial_manager_protocol_match(protocol, s_ports[i].config.protocol)) {
            continue;
        }

        /* instance 是“第几个匹配该协议的串口”，不是 SERIALn id。
         * 例如板上同时有两个 GPS 口，instance=1 表示第二个 GPS 口。
         */
        if (match_count == instance) {
            return &s_ports[i];
        }
        match_count++;
    }

    return NULL;
}

bsp_uart_dev serial_manager_get_uart_by_id(uint8_t id)
{
    const serial_port_t *port = serial_manager_get_port_by_id(id);
    return (port != NULL) ? port->uart : NULL;
}

bsp_uart_dev serial_manager_find_uart(serial_protocol_t protocol,
                                      uint8_t instance)
{
    const serial_port_t *port = serial_manager_find_protocol(protocol, instance);
    return (port != NULL) ? port->uart : NULL;
}

uint32_t serial_manager_find_baudrate(serial_protocol_t protocol,
                                      uint8_t instance)
{
    const serial_port_t *port = serial_manager_find_protocol(protocol, instance);
    return (port != NULL) ? port->config.baudrate : 0U;
}

bool serial_manager_have_protocol(serial_protocol_t protocol,
                                  uint8_t instance)
{
    return serial_manager_find_protocol(protocol, instance) != NULL;
}

const char *serial_manager_protocol_name(serial_protocol_t protocol)
{
    switch (protocol) {
    case SERIAL_PROTOCOL_NONE:
        return "None";
    case SERIAL_PROTOCOL_CONSOLE:
        return "Console";
    case SERIAL_PROTOCOL_MAVLINK:
        return "MAVLink";
    case SERIAL_PROTOCOL_GPS:
        return "GPS";
    case SERIAL_PROTOCOL_RCIN:
        return "RCIN";
    case SERIAL_PROTOCOL_CRSF:
        return "CRSF/ELRS";
    default:
        return "Unknown";
    }
}
