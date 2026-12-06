# 手语翻译手套 SignGlove

《传感原理》课程项目，基于 STM32F767IGTx、5 通道柔性弯曲传感器和 MPU6050，探索手型与姿态变化联合识别。

## 工程内容

- `SignGlove/Core`：主程序、ADC、DMA、串口和外设初始化。
- `SignGlove/Hardware`：MPU6050/DMP、LCD、SDRAM 和按键驱动。
- `SignGlove/Drivers`：STM32 HAL 与 CMSIS。
- `SignGlove/MDK-ARM/SignGlove.uvprojx`：Keil 工程入口。
- `SignGlove/SignGlove.ioc`：STM32CubeMX 配置。
- `XCOM（ALIENTEK官方推荐）`：随项目保存的串口助手及运行环境安装包。

## 功能与当前状态

- 5 通道 ADC + DMA 采集，10 点滑动平均滤波。
- 握拳、张开、数字 1 至 4、竖拇指及 OK 等基础手型判定。
- MPU6050 DMP 姿态读取，开机及识别前姿态零点采样。
- 5 秒窗口内记录手型序列，以欧拉角极差和起止变化辅助动态识别。
- LCD 英文显示与 USART1 中文日志、句子拼接。

动态动作判据仍需结合传感器安装方向和实测数据调整。欧拉角减零点仅消除数值偏置，不能替代完整的安装坐标变换；本仓库上传操作不代表固件已通过实机验证。

## 编译与运行

1. 安装 Keil MDK，原工程使用 ARMCC V5.06 update 3（build 300）。
2. 安装工程要求的 STM32F7xx 设备包，工程记录版本为 `Keil.STM32F7xx_DFP.2.7.0`。
3. 打开 `SignGlove/MDK-ARM/SignGlove.uvprojx`，选择 `SignGlove` 目标后 Rebuild。
4. 按开发板和下载器的实际配置烧录固件。
5. 串口设置为 115200、8 数据位、无校验、1 停止位；中文日志使用 GBK/ANSI 解码。
6. 开机及按 KEY0 开始识别前保持手套静止，观察串口初始化信息。

源码包含 GBK 中文文件，请按文件实际编码打开并保存。`.gitattributes` 禁用自动文本换行转换，保留文件字节。

## 文件与许可

编译产物可通过 Keil 重新生成，未纳入版本控制。随附的第三方驱动和工具保留各自许可；请查看相应源文件头及 LICENSE 文件。
