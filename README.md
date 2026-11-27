# Temperature-Controlled-Blender
STM32 温控搅拌机，分下位机C项目，上位机android, 由AI辅助编程

## 项目结构

```text
Temperature-Controlled-Blender/
├── TempStir/            # 下位机：STM32F103RCT6 固件工程（CubeMX + Keil MDK）
└── Android-Control/     # 上位机：Android BLE 控制 App（Java + Gradle）
```

## 下位机项目（`TempStir/`）

- **工程定位**：STM32F103RCT6 嵌入式固件，基于 STM32CubeMX 生成 HAL 初始化代码，使用 Keil MDK-ARM V5（ARMCC V5）构建，集成 FreeRTOS 与 FreeModbus。
- **关键目录**：
  - `TempStirV1.0.ioc`：CubeMX 配置（芯片、时钟、外设、引脚）。
  - `Core/Src`、`Core/Inc`：外设初始化与中断入口。
  - `MDK-ARM/`：Keil 工程主体；`MDK-ARM/User/App` 为业务应用，`MDK-ARM/User/Dri` 为芯片驱动，`MDK-ARM/User/Menu` 为 OLED 菜单/UI，`MDK-ARM/User/Int` 为 BSP 封装。
  - `MDK-ARM/freertos/`、`MDK-ARM/free_modbus/`：RTOS 与 Modbus 协议栈。
  - `MDK-ARM/Doc/`：使用文档、整体规划、通信协议、六轴传感器方案及 RS485 网页控制台原型。
- **主要模块**：双路 NTC 测温（液体 + 铝板）、PID 闭环加热、编码器测速 + PWM 电机调速、OLED + 4 按键多级菜单、M24C02 参数存储、DS3231 RTC、蜂鸣器与风扇、故障锁存与保护、LSM6DSM 六轴传感器。
- **入口与构建**：从 `Core/Src/main.c` 初始化后进入 `MDK-ARM/User/App/app_main.c` 的 `App_Main_Init()`；用 Keil MDK-ARM V5 打开 `MDK-ARM/TempStirV1.0.uvprojx` 编译下载。
- **串口分工**：USART1 调试 115200，USART2 蓝牙 ECB01C 9600 8N1，UART4 RS485 Modbus 9600 8N1；CAN 本期未启用。
- **使用说明**：详见 `TempStir/MDK-ARM/Doc/使用文档.md` 与 `TempStir/MDK-ARM/Doc/整体规划.md`。

## 上位机项目（`Android-Control/`）

- **工程定位**：Android BLE 控制 App，包名 `com.tempstir.blecontrol`，应用名 `TempStir-BLE-Control`，采用 Java + Gradle Kotlin DSL + MVVM 架构。
- **构建配置**：`compileSdk 36.1`、`minSdk 26`、`targetSdk 33`、Java 21；依赖 AndroidX AppCompat、RecyclerView、Lifecycle（ViewModel + LiveData）、ViewBinding；使用 Gradle Wrapper 与 AGP 9.3.0。
- **关键目录与文件**：
  - `app/src/main/java/com/tempstir/blecontrol/ui/MainActivity.java`：界面入口，提供状态卡、焦点大数字、2×2 软按键与 HEX 通信日志。
  - `app/src/main/java/com/tempstir/blecontrol/viewmodel/MainViewModel.java`：焦点轮转、参数步进、运行联锁与 LiveData 状态。
  - `app/src/main/java/com/tempstir/blecontrol/data/BleManager.java`：BLE GATT 扫描、连接、MTU 协商、订阅、单帧串行发送、心跳与分片重组。
  - `app/src/main/java/com/tempstir/blecontrol/data/ModbusProtocol.java`：Modbus 组帧、CRC16 与寄存器常量。
  - `app/src/main/java/com/tempstir/blecontrol/data/DeviceState.java`：寄存器快照与状态解码。
  - `Doc/下位机协议笔记.md`：上位机开发依据，含帧样例、寄存器表与按键映射。
- **主要功能**：BLE 扫描连接设备，读写 Modbus 寄存器设置目标温度/转速/定时，启停控制，软按键长按连发，实时状态/故障/六轴数据显示，HEX 通信日志。
- **构建方式**：用 Android Studio 打开工程，或使用工程内 Gradle Wrapper 执行 `./gradlew assembleDebug`（Windows 下为 `gradlew.bat assembleDebug`）。

## 上下位机通信

- **主通道**：BLE 透传 Modbus RTU 帧。Service `FFF0`、Notify `FFF1`（须先写 CCCD 订阅）、Write `FFF2`（Write Without Response）；默认 MTU 23 时净荷 ≤20 字节，请求 247 后可达 244 字节。
- **协议参数**：从机地址 1，功能码 03/06/10，CRC16/MODBUS（初值 `0xFFFF`、多项式 `0xA001`、低字节在前），寄存器 16 位大端。
- **交互约束**：面板按键后 8 秒内所有通信写入返回异常码 `06`；状态字 `0x0005` bit8 表示蓝牙在线；App 每 1 秒轮询作心跳，两次发送间隔不小于 120 ms。
- **其他通道**：RS485/Modbus RTU 走 UART4（9600 8N1），网页控制台原型见 `TempStir/MDK-ARM/Doc/web/tempstir_rs485.html`；CAN 本期未实现。
- **协议文档**：下位机见 `TempStir/MDK-ARM/Doc/通信协议.md`，上位机开发笔记见 `Android-Control/Doc/下位机协议笔记.md`。

下位机

TempStir

产品与功能目标

智能温控搅拌机，核心功能：

1. **温度采集与闭环加热**：板载 NTC + 液体 NTC 双路测温，PWM 驱动加热组件，PID 控温，过温/断线/过流保护。
2. **搅拌电机调速**：编码器测速 + PWM 调速闭环，软启动、限幅、堵转保护。
3. **人机界面**：0.96" OLED（SSD1315，128×64）+ 4 按键，多级菜单设置目标温度/转速/时间。
4. **参数与时间**：M24C02 EEPROM 保存参数；DS3231 RTC 提供实时时间与秒中断。
5. **提示与散热**：蜂鸣器（PWM 4kHz，短鸣/长鸣/告警音）；风扇按温度阈值启停。
6. **通信**：蓝牙（UART4）通信
7. **故障与保护**：硬件故障锁存（74LVC1G74）读取与复位、故障停机与告警。

<img width="1280" height="2837" alt="60d6cbfce376dead50d187aa65770320" src="https://github.com/user-attachments/assets/741d17aa-c808-419e-a0c9-987517cf5896" />


下位机 
Temperature-Controlled-Blender
<img width="1190" height="620" alt="5c0878e454f9890c70e8adebddd8f827" src="https://github.com/user-attachments/assets/309e9157-f4e2-4baa-848c-d3df31182d01" />


1. 产品与硬件要点

- 智能温控搅拌机，MCU = STM32F103RCT6，FreeRTOS + HAL + Keil MDK-ARM。
- 人机界面：0.96" SSD1315 OLED + **4 个物理按键**（PC6/PC7/PC8/PC9，内部上拉、按下为低）。
- 三通道并存：蓝牙 BLE 
- 蓝牙芯片 **ECB01CV2-SOP8**，接 **USART2：PA2(TX→BL-RXD) / PA3(RX←BL-TXD)**，实测波特率 **9600 8N1**（上电 AT 自动识别，非手册默认的 115200）。
- 蓝牙模块出厂名 `BT_ECB1A6B01BA2`，MAC `ECB1A6B01BA2`；不要用系统蓝牙"配对"。

<img width="1260" height="3606" alt="7471e8e7c87160ca152dacf2247e7099" src="https://github.com/user-attachments/assets/30480b59-07d6-4568-a917-ac315c9649a1" />
