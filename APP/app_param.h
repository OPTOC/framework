/**
 * @file app_param.h
 * @brief APP - 集中注册并加载所有持久化参数 group
 *
 * @par 用途
 *  把所有 app_xxx_param_register() 集中在一处调用，避免散落各处。
 *  也是"启动顺序"的明显锚点：在 mw_init() 之后、各 app 模块初始化之前调一次。
 *
 * @par 启动顺序
 * @code
 *   main()
 *     ├─ bsp_board_init()
 *     ├─ mw_init()
 *     ├─ app_param_init_and_load()    ← 本函数
 *     ├─ osKernelInitialize()
 *     └─ osKernelStart()
 * @endcode
 *
 * @par 添加新参数 group 的流程
 *  1. 实现 app_xxx_param.c/h（参考 app_imu_param 或 app_pid_param 示例）
 *  2. 在 param.h 的 mw_param_group_id_t 里新增一个 ID
 *  3. 在 app_param.c 的 app_param_init_and_load() 里加一行
 *     `app_xxx_param_register();`
 *  4. 不需要修改 mw_param_load_all() —— 注册谁就 load 谁。
 */
#ifndef APP_PARAM_H
#define APP_PARAM_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 注册所有参数 group 并从 Flash 加载
 * @details
 *  - 顺序：先全部 mw_param_register()，再 mw_param_load_all()。
 *  - load 失败（首次烧录 / Flash 损坏）时所有 group 自动使用默认值；
 *    主循环不阻塞，业务可以正常继续。
 *  - 在 mw_init() 完成之后、RTOS 启动之前调用一次。
 */
void app_param_init_and_load(void);

/**
 * @brief 保存所有参数 group 到 Flash
 * @details 简单包装 mw_param_save_all()。erase 会阻塞 1~4s，不要在中断或
 *          高优先级线程里调；建议在 defaultTask 这种低优先级线程触发。
 */
int app_param_save(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_PARAM_H */
