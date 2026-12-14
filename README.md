# CIC-v2 测试仪

| 目录 | 内容 | 入口 |
| --- | --- | --- |
| [Host](Host/) | Windows 上位机和离线波形分析工具 | [使用说明](Host/README.md) |
| [Hardware](Hardware/) | 电路原理图工程 | [原理图工程文件](Hardware/ProPrj_CIC_2026-12-14.epro2) |
| [Firmware](Firmware/) | STM32G474CBT6 固件和 CubeMX、Keil、IAR 工程 | [编译说明](Firmware/README.md) |

只看已有波形的同学下载 `Host` 整个文件夹即可，无需连接仪器或安装 Keil。

## 首次运行

1. 安装 Python 3.10 或更高版本，包含 pip 和 Tcl/Tk。下载 ZIP 后先完整解压。
2. 在 `Host` 文件夹中打开 PowerShell，执行 `py -3 -m pip install -r requirements.txt`。如果系统没有 `py`，改用 `python -m pip install -r requirements.txt`。
3. 双击 `Host/Start_CIC.bat`。以后直接双击启动即可。

## 离线看波形

进入「波形分析」→「打开 BIN…」，选择一个或多个 `CICxxxx.BIN`。单个含原始 ADC 的文件可以查看单脉冲、末尾多个脉冲的统计并导出 CSV。多选文件可比较均值。只有 DAC 事件的文件无法恢复实测电压。

## 第一次联机测试

1. 确认仪器已刷入配套固件。断电插入 microSD 卡。
2. 点击「刷新」，选中设备管理器中对应的 COM 口，点击「连接」。确认 SD 卡状态和保存目录。
3. 在「测试控制」选「手动单点」，按实验方案核对电流、脉宽、频率、脉冲数和电压限值。「保存原始 ADC」选「是」才能查看电压波形。
4. 点「开始测试」。需要提前结束时点「停止测试」，串口断开时用仪器 BTN3 停止。
5. 等待文件接收完成，双击测试记录查看波形。「打开目录」可找到结果摘要 `summary.json` 和已接收的 BIN。默认目录为 `Documents\CIC 数据`。中断后可用「按编号接收 SD 文件…」补传。

| 按钮 | 作用 |
| --- | --- |
| 读取参数 | 用仪器当前值刷新界面 |
| 应用参数 | 更新本次上电期间的参数 |
| 保存到仪器 | 将当前参数写入 Flash，重启后保留 |
| 开始测试 | 直接使用界面参数运行，无需先写 Flash |

## 校准和开发

- [上位机详细说明](Host/README.md) 包含电压调零、双向 13 点电流拟合和串口协议。**保存电压零点会清除电流拟合系数**，共用仪器请先确认是否需要重校。
- 固件源码位于 `Firmware/Core`，CubeMX 配置为 `Firmware/CIC.ioc`。HEX 由本地编译生成。
- 在仓库根目录执行 `py -3 -B -m unittest discover -s Host` 运行上位机测试。
