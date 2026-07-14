/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_led.h"
#include "app_uart.h"
#include "app_pwm.h"
#include "app_adc.h"
#include "app_imu.h"
#include "app_key.h"
#include "app_mag_cal.h"
#include "app_mag_monitor.h"
#include "app_baro_monitor.h"
#include "app_mavlink_monitor.h"
#include "app_gps_monitor.h"
#include "mw_log_port.h"   /* 非阻塞日志 drain 任务入口 */
/* app_param_test 暂不使用（IMU 校准已接管按键事件）：
 *   - 短按 -> IMU accel 校准 "确认面"
 *   - 长按 3 秒 -> 启动 IMU 完整校准
 * #include "app_param_test.h"  */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static app_led_t led_ctrl;
static app_uart_t uart_ctrl;
static app_pwm_sweep_t pwm_ctrl;
static app_adc_t adc_ctrl;
static app_key_t key_ctrl;
static app_mag_cal_t mag_cal;
static app_mag_monitor_t mag_monitor;
static app_baro_monitor_t baro_monitor;
static app_mavlink_monitor_t mavlink_monitor;
static app_gps_monitor_t gps_monitor;
/* app_imu 已迁移到独立线程 imuThread，自带 app_imu_t 上下文（线程私有） */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 512 * 4,  /* 2048 bytes: vsnprintf + 5 个 app + FreeRTOS 开销 */
  .priority = (osPriority_t) osPriorityNormal,
};

/* Definitions for imuThread (250Hz 姿态解算) - 高优先级独立线程 */
osThreadId_t imuThreadHandle;
const osThreadAttr_t imuThread_attributes = {
  .name = "imuThread",
  .stack_size = 1024 * 4,  /* 4096 bytes: Mahony + vsnprintf + FreeRTOS 开销 */
  .priority = (osPriority_t) osPriorityAboveNormal,  /* 高优先级（仅次于 PID 控制） */
};

/* Definitions for logTask (非阻塞日志 drain，最低优先级) */
osThreadId_t logTaskHandle;
const osThreadAttr_t logTask_attributes = {
  .name = "logTask",
  .stack_size = 256 * 4,  /* 1024 bytes: 128B chunk + HAL 发送 + FreeRTOS 开销 */
  .priority = (osPriority_t) osPriorityLow,  /* 最低优先级：永不阻塞采集/控制线程 */
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
extern void app_imu_thread_entry(void *argument);
extern void early_heartbeat_toggle(void);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* 250Hz IMU 姿态解算线程（高优先级、独立上下文） */
  imuThreadHandle = osThreadNew(app_imu_thread_entry, NULL, &imuThread_attributes);
  /* 非阻塞日志 drain 任务（最低优先级，drain 环形缓冲到串口） */
  logTaskHandle = osThreadNew(mw_log_port_task, NULL, &logTask_attributes);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();

  /* USER CODE BEGIN StartDefaultTask */
  early_heartbeat_toggle();  /* 阶段 5: 任务入口 */

  /* 初始化 LED 应用 */
  app_led_init(&led_ctrl);
  early_heartbeat_toggle();  /* 阶段 6: app_led_init 完成 */

  /* 初始化 UART 应用 - 1Hz 发送 Hello World! */
  app_uart_init(&uart_ctrl, "Hello World!\r\n");
  early_heartbeat_toggle();  /* 阶段 7: app_uart_init 完成 */

  /* 初始化 PWM Sweep - 0→100→0% 循环，步进2%，50ms间隔 */
  app_pwm_sweep_init(&pwm_ctrl, 2, 50);

  /* 初始化 ADC 采样 - 10Hz 打印 3 通道 */
  app_adc_init(&adc_ctrl, 100);

  /* IMU 任务已迁移到 imuThread 独立线程（250Hz 姿态解算），
   * 此处不再调用 app_imu_init / app_imu_update。 */
  early_heartbeat_toggle();  /* 阶段 8: 初始化完成 */

  /* 初始化磁力计校准应用：由按键“单击后长按”触发，成功后保存到 Flash。 */
  app_mag_cal_init(&mag_cal);

  /* 初始化按键应用（GPIOB10：单击/双击/长按）
   *   - 短按 -> IMU accel 校准 "确认面"
   *   - 长按 3 秒 -> 启动 IMU 完整校准（先 gyro 静置，再 accel 六面）
   *   - 单击后长按 -> 启动磁力计校准 */
  app_key_init(&key_ctrl);

  /* 初始化 MAVLink 接收验证应用：默认读取 UART6(Serial2, MAVLink, 460800)。 */
  app_mavlink_monitor_init(&mavlink_monitor);

  /* 初始化 GPS 接收验证应用：默认读取 UART5(Serial3, GPS, 115200)，协议支持 AUTO/NMEA/UBLOX。 */
  app_gps_monitor_init(&gps_monitor);

  /* 初始化磁力计验证应用：默认读取 I2C1 上的 QMC5883，并 1Hz 打印。 */
  app_mag_monitor_init(&mag_monitor);

  /* 初始化气压计验证应用：默认读取 I2C1 上的 SPL06(0x76)，并 1Hz 打印气压/温度/海拔。 */
  app_baro_monitor_init(&baro_monitor);

  /* app_param_test 已关闭（IMU 校准接管按键事件）*/
  /* app_param_test_print_all(); */
  /* app_param_test_install_key_cb(&key_ctrl); */

  /* Infinite loop */
  for(;;)
  {
    /* 心跳 toggle（约 50Hz 用 PA0） */
    static uint32_t tick = 0;
    if ((++tick & 0x1F) == 0) early_heartbeat_toggle();

    /* 更新 LED 状态（1Hz 翻转） */
    app_led_update(&led_ctrl);

    /* 更新 UART 发送（1Hz 发送） */
    // app_uart_update(&uart_ctrl);

    /* 更新 PWM Sweep（0→100→0% 循环） */
    // app_pwm_sweep_update(&pwm_ctrl);

    /* 更新 ADC 采样（10Hz 打印） */
    // app_adc_update(&adc_ctrl);

    /* 推进按键状态机（10ms tick） */
    app_key_update(&key_ctrl);

    /* 轮询 MAVLink 字节流并 1Hz 打印解析结果。 */
    app_mavlink_monitor_update(&mavlink_monitor);

    /* 轮询 GPS 字节流并 1Hz 打印 NMEA/UBLOX 解析状态。 */
    app_gps_monitor_update(&gps_monitor);

    /* 磁力计校准运行期间独占读取磁力计，避免监控 APP 抢读同一帧数据。 */
    app_mag_cal_update(&mag_cal);
    if (!app_mag_cal_is_running(&mag_cal)) {
      /* 读取磁力计并 1Hz 打印原始值、校准后 uT 数据。 */
      app_mag_monitor_update(&mag_monitor);
    }

    /* 读取气压计(SPL06)并 1Hz 打印气压/温度/海拔；与磁力计不同地址，同任务顺序访问 I2C。 */
    app_baro_monitor_update(&baro_monitor);

    osDelay(10);  /* 10ms 周期 */
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

