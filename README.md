# 机械小桌宠（STM32F103 + 4 舵机）

基于 **STM32F103C8T6** 的四足桌面宠物：4 个 SG90 舵机驱动猫式四拍步态前进、打招呼、伸懒腰，
0.96 寸 OLED 显示 6 幅状态表情，仅用 3 个按键完成全部交互，并带心情值 / 体力值状态系统。

## 硬件组成

| 模块 | 型号 / 引脚 |
|---|---|
| 主控 | STM32F103C8T6，HSE 8MHz × 9 = 72MHz |
| 舵机 ×4 | SG90：servo_1 PA9(TIM1_CH2)、servo_2 PA11(TIM1_CH4)、servo_3 PB0(TIM3_CH3)、servo_4 PB11(TIM2_CH4) |
| 显示 | 0.96" SSD1306 OLED 128×64，硬件 I2C1（PB8/PB9，地址 0x78） |
| 按键 ×3 | key_1 PA1、key_2 PA3、key_3 PA5（上拉输入 + 3ms 采样消抖） |
| 指示灯 | LED PC13（低电平点亮） |

## 功能

- **开机**：4 个舵机两两分批归位（防欠压复位）→ OLED 显示待机画面 → LED 闪 3 次
- **三种动作**：猫式四拍步态前进、打招呼、伸懒腰；动作由「分段动作表 + 20ms 线性插值」驱动，换动作只改数据不改逻辑
- **15 步自动表演序列**
- **心情值 / 体力值（0~100）**：待机每 10s 结算、动作完成结算、不足 10s 不计；体力归零进入疲累、心情归零进入伤心，两者同时归零时体力优先
- **状态反馈**：动作执行中 LED 以 5Hz 闪烁

## 目录结构

```
Core/          CubeMX 生成的外设初始化 + 业务主程序（main.c 为核心）
  Src/main.c      主程序：状态机、动作执行器、表情与状态值系统
  Src/tim.c       4 路 50Hz 舵机 PWM（TIM1 / TIM2 / TIM3）
  Src/i2c.c       硬件 I2C1（OLED）
  Src/gpio.c      按键、LED
hareware/      自写外设驱动：OLED 驱动与取模字库
Drivers/       STM32F1xx HAL 与 CMSIS（CubeMX 生成）
MDK-ARM/       Keil 工程：test2.uvprojx（打开这个）
test2.ioc      CubeMX 工程文件
```

## 编译与烧录

1. 用 **Keil MDK** 打开 `MDK-ARM/test2.uvprojx`
2. `Project → Rebuild all target files`（F7），确认 `0 Error(s)`
3. `Flash → Download`（F8）烧录

> `MDK-ARM/test2/test2.hex` 是已编译好的固件，也可以直接用 ST-Link / 串口工具烧录。

## 关键参数

| 项目 | 值 |
|---|---|
| 舵机 PWM | 50Hz：PSC=71、ARR=19999（72MHz/72 = 1MHz → 1 计数 = 1µs） |
| 角度换算 | `us = 500 + deg × 2000 / 180` |
| 归位角度 | HOME_S1=90°、S2=60°、S3=90°、S4=45° |
| 动作插值周期 | 20ms |
| 步态节拍 | WALK_MS=300ms、WALK_GAP=70ms（每段只动一条腿，三条腿撑地） |
| OLED 整屏刷新 | 1024 字节 ≈ 0.4s（局部刷新状态值约 20ms） |