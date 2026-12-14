# CIC 测试仪固件说明（V1.0）

本工程基于 CubeMX 生成的 STM32G474CBT6 工程（IAR EWARM + Keil MDK），新增 CIC 测量核心代码。

## 已实现

- DAC1 CH1 刺激设定，DAC1 CH2 固定 1.65 V 中点
- `I = (Vdac - Vref) / 2000 Ω`。按 DAC 输出缓冲的 0.2 V 下限和 1.639 V 校准中点计算，软件将双相脉冲幅值限制在 719 µA。
- 1 µs 软件相位序列（DWT）：阴极 → 相间 → 阳极 → 回零
- TIM3 1 MHz 触发 ADC1_IN4，DMA1_Channel1 采 6144 点（6.144 ms）
- 支持自动搜索和手动单点测试，按 E_mc/E_ma 限值判定
- ADC 预触发按 DMA 样本计数
- 结果取安全电流点的 E_mc/E_ma，ADC 超时或基线贴轨时显示错误页
- SSD1306 128×64 OLED（I2C2，0x3C）
- 3 按键 / 4 LED
- SPI2 microSD + FatFS，按 trial 写 `/CIC/CICxxxx.BIN`
- 参数 Flash 保存（0x0800F000，CRC16）。Keil 和 IAR 将程序区限制为前 60 KiB。新记录无效时尝试读取旧地址 0x0801F800，保存只写新页。写入前检查 64 字节是否全部擦空。
- USART1（PA10 RX、PB6 TX）460800 8N1，支持 Windows 上位机的参数控制、测试进度和 BIN 回传。见 [上位机说明](../Host/README.md)。
- OLED 主页/菜单/参数列表/参数编辑/运行/结果/错误页
- 主页长按 BTN3 进入菜单；菜单里可启动、参数设置、保存参数

## 文件

| 文件 | 作用 |
|---|---|
| `Core/Src/app.c` | 参数、CIC 搜索、存储、UI、UART |
| `Core/Src/bsp.c` | DAC/ADC/DMA/TIM2/TIM3/按键/LED |
| `Core/Src/oled.c` | SSD1306 驱动与 5×7 字体 |
| `FATFS/Target/user_diskio.c` | SPI SD 卡底层 |
| `Core/Src/main.c` | 时钟/外设初始化、调用 App |


## 打开与编译

- IAR EWARM：打开 `EWARM/Project.eww`，选中 `CIC`，Project → Rebuild All。
- Keil MDK：打开 `MDK-ARM/CIC.uvprojx`，Project → Build Target（F7）。
  - 若提示缺少 `Keil.STM32G4xx_DFP`，在 Pack Installer 安装 STM32G4xx Device Family Pack。
  - 若提示缺少 ARM Compiler 5，在 Options for Target → Target 中切换到 ARM Compiler 6（或安装 AC5）。
  - 输出在 `MDK-ARM/Objects/CIC.axf`，并生成 `.hex`。

> `MDK-ARM/CIC.uvprojx` 是从 STM32G4 Keil 模板生成的；如果 Keil 提示器件包/编译器版本，按上述两项处理。
## 使用

1. 用 IAR 打开 `EWARM/Project.eww`，或用 Keil 打开 `MDK-ARM/CIC.uvprojx`；确认 `app.c / bsp.c / oled.c` 已在 Core 组中。
2. 编译下载。
3. 上电后 OLED 显示 `CIC TESTER`；短按 BTN3 启动，长按 BTN3 进入菜单；运行中按 BTN3 停止。
4. 双击 `../Host/Start_CIC.bat` 并连接 CH340 对应的 COM 口。通过串口终端也可发送 `START`、`STOP`、`GET`、`SET IMAX=300`、`SET TP=500`、`SET AREA=0.09`（AREA 单位 mm²）、`SAVE`，每条命令用换行结束。

## 已知限制

- 每个电流点生成一份 BIN。`save_raw=0` 时 BIN 只包含 DAC 事件。上位机另外保存测试摘要 `summary.json`。
- 未做电流采样 ADC，电荷平衡仍是开环。
- 未在本机用 IAR 编译验证；需在 IAR 中编译后按实际板子校准 ADC/DAC 极性。
- 重新用 CubeMX 生成代码时，`main.c` 中 ADC/SPI 的修改在 USER CODE 之外，会被覆盖；新增文件需重新加入 IAR 工程。

## 关键参数

- `CIC_ADC_N = 6144`
- `CIC_ADC_PRETRIG = 1000`
- `CIC_I_MAX_UA = 719`
- `TP = 50–2000 µs`（`TA` 跟随 `TP`，`TD` 0–1000 µs）
- ADC 1 MSPS，12-bit
- SD SPI：初始化 187.5 kHz，识别后 24 MHz





