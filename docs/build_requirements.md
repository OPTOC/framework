# 构建需求规范

## 一、构建工具

使用 **CMake** 作为主构建系统，配合 STM32CubeMX 生成的 Makefile 片段（可选）。

## 二、CMake 层级结构

```cmake
framework/
├── CMakeLists.txt              # 根构建文件
├── BSP/
│   └── CMakeLists.txt          # BSP 层编译单元
├── Middleware/
│   └── CMakeLists.txt          # Middleware 层编译单元
├── APP/
│   └── CMakeLists.txt          # APP 层编译单元
└── OS/
    └── CMakeLists.txt          # OS 层编译单元
```

## 三、编译顺序

```
bsp (静态库) → middleware (静态库) → app (静态库) → firmware (可执行文件)
```

## 四、依赖关系

```cmake
# 伪依赖定义
bsp       → Core（STM32 HAL） + OS/FreeRTOS
middleware → bsp
app       → middleware
firmware  → app + middleware + bsp + Core + OS
```

## 五、头文件路径

| 层 | 公开给上层的 include 目录 |
|----|----------------------|
| BSP | `BSP/` |
| Middleware | `Middleware/` |
| APP | `APP/` |
| OS | `OS/` |

## 六、禁止事项

- 不得在 CMakeLists 中出现硬编码的绝对路径
- 不得在编译目标中出现跨层直接依赖（如 APP 直接链接 Core）
