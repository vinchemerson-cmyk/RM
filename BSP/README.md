# BSP 层文档

BSP (Board Support Package) 层把 STM32H723 的外设封装成与业务无关的 C++ 接口: 注册、收发、回调分发。向上只依赖 `Core/` 里
CubeMX 生成的 HAL 句柄 (`hfdcanX`/`huartX`/`htimX`/`hspi2`), 向下被 `Modules/` 与 `Application/` 使用。 **BSP
不含任何机器人逻辑。**

## 组件一览

| 目录      | 组件                                    | 硬件             | 说明                                         |
|-----------|-----------------------------------------|------------------|----------------------------------------------|
| `can/`    | `CAN_<classicCan>` / `CAN_<Fdcan>` 模板 | FDCAN1/2/3       | 电机、板间链路与常规 CAN 设备收发                      |
| `usart/`  | `usart` 类                              | UART1/5/7/8/9/10 | DMA+Idle 不定长接收, 三种发送模式            |
| `usb/`    | 规划说明                                | USB HS (CDC)     | 实际设备栈在 CubeMX 生成的 `USB_DEVICE/`     |
| `pwm/`    | `pwm` 类                                | TIM 通道         | PWM 注册与占空比控制                         |
| `BUZZER/` | Buzzer 接口                             | TIM12 CH2        | 蜂鸣器 (基于 pwm 思路的独立实现)             |
| `log/`    | `BSPLogInit/LOGI/...`                   | SEGGER RTT       | 调试日志 (详见 [bsp_log.md](log/bsp_log.md)) |

## can/ — FDCAN 封装

电机、板间链路和其他 CAN 设备都通过同一套 `CAN_<canType>::Register()` 注册，代码中已不存在整路独占接收的接口。
每个物理控制器只能注册与它的工作模式匹配的一种后端：

| 控制器模式 (`Core/Inc/board_can_config.h`) | 可注册的后端                  | 收发帧格式                          |
|--------------------------------------------|-------------------------------|-------------------------------------|
| `BOARD_CAN_CLASSIC`                        | 仅 `CAN_<classicCan>`         | 经典帧，最多 8 字节                 |
| `BOARD_CAN_FD` / `BOARD_CAN_FD_BRS`        | 仅 `CAN_<Fdcan>`              | FD 帧，最多 64 字节 (`FD_BRS` 启用速率切换) |

### 接收路径

- 每个实例注册时占用一个标准帧硬件过滤器 (ID 精确匹配), `FilterIndex` 与该控制器的静态实例表下标 **一一对应**。
- HAL 回调 `HAL_FDCAN_RxFifo0/1Callback` 先按控制器的 `Init.FrameFormat` 分流到经典或 FD 实例表, 再按 `FilterIndex`
  直接找到实例, 无遍历、无映射表。
- 实例可通过 `use_fifo` 选择 FIFO0 或 FIFO1 (默认 FIFO0)。

### 关键设计

- **注册时机**: 只允许在调度器启动前调用。模式不匹配、句柄或参数非法时返回 `nullptr`, 不修改任何状态, 也不调用
  `Error_Handler()`。
- **过滤器上限**: 同时受模板容量 (经典 16、FD 12) 和该控制器的 `standard_filters` 限制, 取两者的较小值。
- **控制器配置**: 各板每路控制器的模式、过滤器数量和位时序集中在 `Core/Inc/board_can_config.h`, 由 `Core/Src/fdcan.c`
  在 `HAL_FDCAN_Init()` 之前写入句柄; 三路控制器的 Message RAM 按实际用量连续分配。当前标称位速率均为 1 Mbit/s
  (FD 数据段 5 Mbit/s, 未启用 BRS), 三路均关闭自动重发。
- **启动管理**: 某控制器的首个实例注册时设置 `FDCAN_REJECT` 全局过滤并执行 `HAL_FDCAN_Start()`, 后续实例只追加过滤器。
- **未命中即丢弃**: 总线上与已注册 ID 无关的帧不进 FIFO、不产生中断。
- **DLC 处理**: 经典 CAN 0-8 字节直通; FD 帧按 HAL 的非线性 DLC 编码换算 (`canFrame::DlcForLength` /
  `PaddedLength`), 收发两侧都有越界防护。
- **发送**: 帧的 CAN ID 取自实例的 `master_id` (即注册时的 `master_id`, 上层可在发送前改写)。发送前检查 TX FIFO
  剩余空位, 不大于本实例的 `tx_reserved_slots` 时返回 `HAL_ERROR`, 不阻塞。`tx_reserved_slots` 表示发本实例时要给同一
  控制器上其他模块保留的 FIFO 余量: 电机默认 0, 板间链路为 4。
- **traits**: `classicCan` (8 字节) / `Fdcan` (64 字节) 决定缓冲区大小与帧格式, 显式实例化在 can.cpp。
- **回调顺序**: 先把数据写入实例的 `Output`, 再执行上层回调。

## usart/ — UART DMA 封装

- **接收模型**: `HAL_UARTEx_ReceiveToIdle_DMA` + 关闭 DMA 半传输中断 (HAL 的设计缺陷会导致半传输/全传输/IDLE
  三种事件都触发同一回调, 这里只要后两种)。回调链: HAL → `usart::isrHandler` → 按句柄查注册表 → 更新 `rx_size` →
  上层回调 → 自动重启接收。
- **发送模式** (`TX_MODE`): `NO_TRANSFER` (只收, 遥控器用)、`TRANSFER_BLOCKING` (阻塞)、`TRANSFER_IT`、`TRANSFER_DMA` (异步,
  数据复制到实例长期缓冲)。
- **恢复路径**: `restartRx()` 供上层在协议失步时主动重启接收; `errorHandler()`
  在校验错/溢出/帧错后自动清标志并重启接收。三处都遵循同一套"清标志 → 清 RDR → 重启 DMA → 关 HT 中断"流程。
- **实例约束**: 同一上层模块指针只能注册一个实例; 缓冲区 256 字节; 注册表位于 `.axi_bss` (见内存布局)。

## USB CDC 设备

`Core/Src/freertos.c` 中的 defaultTask 调用 CubeMX 的 `MX_USB_DEVICE_Init()`。CDC 发送任务使用 `CDC_Transmit_HS()`
，并等待上一包发送完成；接收回调位于 `USB_DEVICE/App/usbd_cdc_if.c`。原 `BSP/usb` 设备注册封装没有进入构建，也没有调用方，已移除，目录中只保留说明。

## pwm/ 与 BUZZER/ — PWM 输出

- `pwm` 类: `Register` (校验通道/去重, 比较值清零保安全电平) → `Start/Stop` → `setCompare` (0..ARR+1) / `setDutyCycle`
  (0.0..1.0, 四舍五入)。重复 Start/Stop 幂等。
- BUZZER 是一个更简单的特化: TIM12 CH2, 以"占空比百分数"为接口 (`BuzzerOn/Off/SetDuty/IsOn`), 初始化即启动 PWM、比较值 0
  表示静音。

## 时间基准

当前任务周期、掉线判断和控制周期统一使用 `osKernelGetTickCount()`，单位由 `osKernelGetTickFreq()` 换算。未使用的 DWT 和
TIM6 计时封装已移除；需要微秒计时时，再按具体调用场景增加一个统一接口。

## log/ — SEGGER RTT 日志 (详见 [bsp_log.md](log/bsp_log.md))

`BSPLogInit()` 初始化; `LOGINFO/LOGWARNING/LOGERROR` 带颜色分级别; 通过调试器在上位机 (J-Link RTT Viewer 或支持 RTT 的
DAPLink 工具) 读取, 不占用 UART。 **不支持浮点格式化**, 需先用 `Float2Str()` 转字符串。Release 可用 `DISABLE_LOG_SYSTEM`
宏整体关闭。

## 内存布局约束 (重要)

STM32H7 的 DTCM (默认栈/堆所在) **对 DMA1/DMA2 不可见**。所有被 DMA 或外设直接访问的缓冲区必须放入 AXI SRAM,
本工程的约定:

- 走 `__attribute__((section(".axi_bss")))` 显式放置: UART 实例表 (`usart.cpp`)、Bmi088 SPI DMA 缓冲 (`Bmi088.cpp`);
- DMA 描述符类对象 (如 `SpiDmaBuffers`) 需 32 字节对齐以配合 cache line;
- 链接脚本为 `STM32H723xG_flash.ld` (CubeMX 生成), 新增 DMA 缓冲区时检查它是否落在 AXI SRAM 区段。

## 通用约定

1. 注册型接口 (`CAN_/usart/pwm::Register`) 只允许在启动阶段调用; 注册表为静态存储, 中断随时可能按已注册内容分发。
2. BSP 内的 `Error_Handler()` 表示 **程序性错误** (重复注册、参数非法、表满), 属于开发期错误, 直接停机暴露问题; 运行期可恢复的异常
   (总线超时、掉线) 由上层处理, 不停机。
3. 回调内 (BSP 调进上层的函数) 禁止阻塞; 需要异步处理时入队转任务 (见各通信模块)。
