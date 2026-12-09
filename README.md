# 小车

双轮平衡循迹小车的完整工程：硬件 PCB + 控制代码。

## 目录结构

```
小车/
├── pcb/小车底板/          立创EDA专业版工程（原理图 + PCB）
└── MPU6050/               STM32F407 + MPU6050 姿态解算与电机 PID 控制
    ├── Core/              应用代码
    ├── Drivers/           CMSIS + HAL（已剔除 DSP/NN 等未使用组件）
    ├── cmake/             GCC 交叉编译工具链配置
    ├── MPU6050.ioc        STM32CubeMX 工程文件
    └── CMakeLists.txt
```

## 编译

```bash
cd MPU6050
cmake --preset Debug
cmake --build build/Debug
```

需要 `arm-none-eabi-gcc` 与 CMake。也可以用 STM32CubeMX 打开 `MPU6050.ioc` 重新生成代码。

## 硬件

PCB 源文件用立创EDA专业版打开 `pcb/小车底板/小车底板.epru`。
