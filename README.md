# SignGlove · 手语翻译手套 / Sign Language Translation Glove

《传感原理》课程项目，基于 STM32F767IGTx、5 通道柔性弯曲传感器和 MPU6050，探索手型与姿态变化联合识别。

A course project for *Principles of Sensors*, built with an STM32F767IGTx, five flex-sensor channels, and an MPU6050 to explore gesture recognition using both finger shape and hand orientation changes.

## 工程内容 / Repository Contents

| 路径 / Path | 中文说明 | English Description |
| --- | --- | --- |
| `SignGlove/Core` | 主程序、ADC、DMA、串口和外设初始化 | Main application, ADC, DMA, UART, and peripheral initialization |
| `SignGlove/Hardware` | MPU6050/DMP、LCD、SDRAM 和按键驱动 | MPU6050/DMP, LCD, SDRAM, and button drivers |
| `SignGlove/Drivers` | STM32 HAL 与 CMSIS | STM32 HAL and CMSIS |
| `SignGlove/MDK-ARM/SignGlove.uvprojx` | Keil 工程入口 | Keil project file |
| `SignGlove/SignGlove.ioc` | STM32CubeMX 配置 | STM32CubeMX configuration |
| `XCOM（ALIENTEK官方推荐）` | 串口助手及运行环境安装包 | Serial terminal utility and runtime installer |

## 功能与当前状态 / Features and Current Status

| 中文说明 | English Description |
| --- | --- |
| 5 通道 ADC + DMA 采集，10 点滑动平均滤波 | Five-channel ADC acquisition with DMA and a 10-point moving average filter |
| 握拳、张开、数字 1 至 4、竖拇指及 OK 等基础手型判定 | Basic hand-shape classification: fist, open hand, numbers 1–4, thumbs-up, and OK |
| MPU6050 DMP 姿态读取，开机及识别前姿态零点采样 | MPU6050 DMP orientation readings with reference-angle sampling at startup and before recognition |
| 5 秒窗口内记录手型序列，以欧拉角极差和起止变化辅助动态识别 | Hand-shape sequences recorded over a five-second window, with Euler-angle ranges and start-to-end changes used as dynamic features |
| LCD 英文显示与 USART1 中文日志、句子拼接 | English LCD output, Chinese logs over USART1, and sentence concatenation |

动态动作判据仍需结合传感器安装方向和实测数据调整。欧拉角减零点仅消除数值偏置，不能替代完整的安装坐标变换；当前固件仍需实机验证。

Dynamic gesture criteria still need tuning against the sensor mounting direction and measured data. Subtracting reference Euler angles removes numerical offsets but does not replace a full mounting-coordinate transformation. The current firmware still requires hardware validation.

## 编译与运行 / Build and Run

1. 安装 Keil MDK，原工程使用 ARMCC V5.06 update 3（build 300）。<br>
   Install Keil MDK. The original project uses ARMCC V5.06 update 3 (build 300).
2. 安装工程要求的 STM32F7xx 设备包，工程记录版本为 `Keil.STM32F7xx_DFP.2.7.0`。<br>
   Install the STM32F7xx device pack. The version recorded in the project is `Keil.STM32F7xx_DFP.2.7.0`.
3. 打开 `SignGlove/MDK-ARM/SignGlove.uvprojx`，选择 `SignGlove` 目标后 Rebuild。<br>
   Open `SignGlove/MDK-ARM/SignGlove.uvprojx`, select the `SignGlove` target, and rebuild.
4. 按开发板和下载器的实际配置烧录固件。<br>
   Flash the firmware using the settings appropriate for your board and debug probe.
5. 串口设置为 115200、8 数据位、无校验、1 停止位；中文日志使用 GBK/ANSI 解码。<br>
   Configure the serial terminal for 115200 baud, 8 data bits, no parity, and 1 stop bit. Decode Chinese logs as GBK (Windows code page 936).
6. 开机及按 KEY0 开始识别前保持手套静止，观察串口初始化信息。<br>
   Keep the glove still during startup and reference sampling after pressing KEY0. Check the initialization messages in the serial terminal.

源码包含 GBK 中文文件，请按文件实际编码打开并保存。`.gitattributes` 禁用自动文本换行转换，保留文件字节。

Some source files contain Chinese text encoded in GBK. Open and save each file using its actual encoding. `.gitattributes` disables automatic line-ending conversion to preserve file bytes.

## 文件与许可 / Files and Licensing

编译产物可通过 Keil 重新生成，未纳入版本控制。随附的第三方驱动和工具保留各自许可；请查看相应源文件头及 LICENSE 文件。

Build outputs are excluded from version control and can be regenerated in Keil. Included third-party drivers and tools retain their respective licenses; see their source headers and LICENSE files.
