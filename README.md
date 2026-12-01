# Balance Car

Powered by JZWSBDEM [Narcissus-Technology]

基于 **STM32F407ZGTx**（STM32CubeMX + HAL 库 + Keil MDK-ARM V5，168 MHz）的两轮平衡小车嵌入式固件工程。

## 目录结构与分层

```text
SmartCarCode/
├── Core/               # CubeMX 生成的外设初始化与主入口 (main.c)
├── Drivers/            # CMSIS 与 STM32F4xx HAL 驱动库
├── MDK-ARM/            # Keil MDK-ARM 工程文件
└── Source/             # 用户应用与驱动代码（自底向上分层）
    ├── System/         # 1. 系统基础层：临界区、时基、延时、调度器、I2C/PWM/串口封装
    ├── Device/         # 2. 外设驱动层：数字输出、LED、按键、电机、编码器、OLED、MPU6050
    ├── Board/          # 3. 板级支持层：硬件对象实例化、统一初始化与中断回调路由
    ├── Algorithm/      # 4. 算法层：PID、互补滤波、姿态解算
    ├── Menu/           # 5. 菜单交互层：OLED 多页菜单、列表/状态渲染与滑动动画
    └── Control/        # 6. 顶层控制层：整车初始化与主循环编排
```

## 模块关系总览

```mermaid
flowchart TD
    Main["Core/Src/main.c (外设初始化与主循环)"]

    subgraph UserCode["Source/ 用户代码"]
        Control["6. Control 顶层控制层\nCar"]
        Menu["5. Menu 菜单交互层\nMenuCore / MenuPage / MenuView / MenuAnim"]
        Algorithm["4. Algorithm 算法层 (硬件无关)\nPID / (Filter)Complementary / Attitude"]
        Board["3. Board 板级支持层\nBoard / BoardIRQ"]
        Device["2. Device 外设驱动层\nDigitalOut / LED / Key / Motor / Encoder / OLED / MPU6050"]
        System["1. System 系统基础层\nCritical / Timer / Delay / Scheduler / I2CBus / PWM / Serial"]
    end

    HAL["Drivers/ STM32F4 HAL & CMSIS"]

    Main --> Control
    Control --> Board
    Control --> Algorithm
    Control --> Menu
    Control --> System

    Menu --> Board
    Menu --> Device
    Menu --> System

    Board --> Device
    Board --> System

    Device --> System
    Device --> HAL
    System --> HAL
```

---

## 1. System（系统基础层）

位置：`Source/System/`

提供与具体业务无关的底层基础设施，包括临界区保护、系统时基、高精度延时、协作式任务调度器以及硬件/软件外设总线封装（`I2CBus`、`PWM`、`Serial`）。上层模块统一通过这一层访问底层资源，降低对 HAL 细节的直接耦合。

### 1.1 Critical（临界区保护）

文件：`Source/System/Critical.h`

基于 Cortex-M4 的 `PRIMASK` 寄存器与内存屏障（`__DMB()`）实现可嵌套的关中断临界区保护，用于主循环与中断上下文共享数据（如串口环形缓冲区）时的原子访问。

| 接口 | 说明 |
| --- | --- |
| `CriticalEnter()` | 保存当前 `PRIMASK` 状态、关闭全局中断并插入内存屏障，返回进入前的 `primask` 供退出时恢复。 |
| `CriticalExit(uint32_t primask)` | 插入内存屏障并按传入的 `primask` 恢复中断使能状态（支持嵌套调用）。 |

### 1.2 Timer（系统时基）

文件：`Source/System/Timer.h` / `Source/System/Timer.c`

对毫秒级系统滴答时基进行轻量抽象（当前底层基于 HAL `SysTick`），供调度器、按键消抖、菜单动画与姿态采样计算时间差。

| 接口 | 说明 |
| --- | --- |
| `TimerInit()` | 初始化系统时基模块（预留入口，便于后续切换硬件定时器时基）。 |
| `TimerGetTick()` | 获取当前毫秒级系统滴答计数（`uint32_t`，当前返回 `HAL_GetTick()`）。 |

### 1.3 Delay（DWT 周期计数与高精度延时）

文件：`Source/System/Delay.h` / `Source/System/Delay.c`

基于 Cortex-M4 的 `DWT->CYCCNT` 硬件周期计数器实现微秒/毫秒阻塞延时及代码耗时测量，不占用通用定时器。

| 接口 | 说明 |
| --- | --- |
| `DelayInit()` | 使能 CoreDebug 跟踪与 DWT 周期计数器并清零 `CYCCNT`，必须在延时和耗时统计前调用。 |
| `DelayUs(uint32_t microseconds)` | 阻塞延时指定微秒数（内部按 1000µs 分片防计数器溢出）。 |
| `DelayMs(uint32_t milliseconds)` | 阻塞延时指定毫秒数。 |
| `DelayGetCycleCount()` | 读取当前 CPU 周期计数值（`DWT->CYCCNT`），可用于高精度耗时打点。 |
| `DelayCyclesToUs(uint32_t cycles)` | 将 CPU 周期数按当前 `SystemCoreClock` 换算为微秒数。 |

### 1.4 Scheduler（协作式周期任务调度器）

文件：`Source/System/Scheduler.h` / `Source/System/Scheduler.c`

前台协作式周期调度器，最多管理 `MAX_TASKS`（15）个任务；支持相位保持的周期推进、漏拍计数（`missedCount`）、运行次数（`runCount`）及单次最大执行耗时（`maxRunUs`）统计。所有任务操作与 `TaskProcess()` 仅在前台主循环调用。

| 接口 | 说明 |
| --- | --- |
| `SchedulerInit()` | 清空任务表并重置调度器状态（若正在执行 `TaskProcess()` 则忽略）。 |
| `TaskProcess()` | 主循环轮询入口：检查所有已注册任务是否到期，依次执行到期回调并更新运行计数、漏拍数与最大耗时（带重入保护）。 |
| `TaskRegister(uint32_t period, TaskFunction function)` | 注册周期任务（`period` 单位 ms，范围 `1 ~ INT32_MAX`）；若任务已存在则直接返回成功（`1`），表满或参数非法返回 `0`。 |
| `TaskUnregister(TaskFunction function)` | 从任务表中注销指定任务并清空槽位。 |
| `TaskSetPeriod(uint32_t period, TaskFunction function)` | 动态修改已注册任务的执行周期，并按当前时刻重新计算下次触发时间；成功返回 `1`。 |
| `TaskGetPeriod(TaskFunction function)` | 查询指定任务的调度周期（ms）；未注册返回 `0`。 |
| `TaskGetNextTick(TaskFunction function)` | 查询指定任务的下一次触发 tick；未注册返回 `0`。 |
| `TaskExists(TaskFunction function)` | 判断指定任务函数是否已在任务表中注册（`1` 存在，`0` 不存在）。 |
| `TaskGetCount()` | 返回当前已注册的有效任务总数。 |
| `TaskGetStatus(TaskFunction function, TaskStatus* status)` | 读取指定任务的运行统计信息（`runCount`、`missedCount`、`maxRunUs`）；成功返回 `1`。 |

### 1.5 I2CBus（统一 I2C 总线封装）

文件：`Source/System/I2CBus.h` / `Source/System/I2CBus.c`

通过同一套 `I2CBus` 结构体同时支持 **HAL 硬件 I2C**（`handle != NULL`，默认超时 5ms）与 **GPIO 软件模拟 I2C**（`handle == NULL`），地址参数统一使用 7 位设备地址（`0x00 ~ 0x7F`）。

| 接口 | 说明 |
| --- | --- |
| `I2CBusInit(const I2CBus* bus)` | 校验总线配置；硬件模式下直接确认句柄有效，软件模式下将 `SDA`/`SCL` 置高释放总线；成功返回 `1`。 |
| `I2CBusProbe(const I2CBus* bus, uint8_t address)` | 探测指定 7 位地址从机是否在线应答（硬件调用 `HAL_I2C_IsDeviceReady`，软件发送地址并检测 ACK）。 |
| `I2CBusWriteByte(const I2CBus* bus, uint8_t address, uint8_t reg, uint8_t data)` | 向指定从机的 8 位寄存器地址写入 1 字节数据；成功返回 `1`。 |
| `I2CBusWriteArray(const I2CBus* bus, uint8_t address, uint8_t reg, const uint8_t* data, uint16_t length)` | 向指定从机的 8 位寄存器连续写入 `length` 字节数据；成功返回 `1`。 |
| `I2CBusReadArray(const I2CBus* bus, uint8_t address, uint8_t reg, uint8_t* buffer, uint16_t length)` | 从指定从机的 8 位寄存器连续读取 `length` 字节数据到 `buffer`；成功返回 `1`。 |
| `I2CBusSoftStart(const I2CBus* bus)` | 软件 I2C 底层原语：产生起始信号（START）。 |
| `I2CBusSoftStop(const I2CBus* bus)` | 软件 I2C 底层原语：产生停止信号（STOP）。 |
| `I2CBusSoftSendByte(const I2CBus* bus, uint8_t value)` | 软件 I2C 底层原语：按 MSB 优先发送 1 字节并返回是否收到从机 ACK（`1` 表示 ACK）。 |
| `I2CBusSoftReceiveByte(const I2CBus* bus, uint8_t isAckEnabled)` | 软件 I2C 底层原语：接收 1 字节并根据 `isAckEnabled` 回复 ACK（`1`）或 NACK（`0`）。 |

### 1.6 PWM（定时器 PWM 封装）

文件：`Source/System/PWM.h` / `Source/System/PWM.c`

对 STM32 通用/高级定时器通道的 PWM 输出进行状态管理与安全封装，支持占空比钳位及立即清零（绕过预装载立即归零），避免启停瞬间产生毛刺。

| 接口 | 说明 |
| --- | --- |
| `PWMInit(PWM* pwm)` | 校验定时器句柄、通道号（CH1~CH4）与 ARR 范围（`1 ~ 65534`），标记已初始化并将比较值清零；成功返回 `1`。 |
| `PWMStart(PWM* pwm)` | 先清零比较值再启动对应通道的 PWM 输出（已启动则幂等返回 `1`）。 |
| `PWMStop(PWM* pwm)` | 先清零比较值再停止对应通道的 PWM 输出（未启动则幂等返回 `1`）。 |
| `PWMClear(PWM* pwm)` | 临时关闭通道输出与预装载位，将 CCR 立即清零后再恢复寄存器状态，确保比较值立刻归零。 |
| `PWMSetCompare(PWM* pwm, uint32_t compare)` | 设置 PWM 比较值（自动限幅到 `[0, ARR + 1]`，可达到 100% 占空比）；成功返回 `1`。 |
| `PWMGetPeriod(const PWM* pwm)` | 返回当前 PWM 周期计数值（`ARR + 1`）；未初始化返回 `0`。 |

### 1.7 Serial（中断驱动非阻塞串口）

文件：`Source/System/Serial.h` / `Source/System/Serial.c`

基于 HAL UART 单字节中断收发与 256 字节收发环形缓冲区（`SERIAL_BUFFER_SIZE`）的非阻塞串口驱动，记录接收溢出、硬件错误与发送拒绝计数。

| 接口 | 说明 |
| --- | --- |
| `SerialInit(Serial* device)` | 保留 `handle` 并重置环形缓冲区、状态标志与错误计数，同时启动接收中断监听。 |
| `SerialPoll(Serial* device)` | 在临界区内检查并补发未激活的接收中断与待发送队列，用于初始化及异常恢复。 |
| `SerialReadByte(Serial* device, uint8_t* byte)` | 从接收环形缓冲区非阻塞取出 1 字节；成功返回 `1`，缓冲区空或参数无效返回 `0`。 |
| `SerialSendArray(Serial* device, const uint8_t* data, uint16_t length)` | 非阻塞整包入队发送（all-or-nothing）：若发送缓冲区剩余空间不足则拒绝整包并递增 `txRejectedCount`、返回 `0`；成功入队并触发中断发送后返回 `length`。 |
| `SerialSendByte(Serial* device, uint8_t byte)` | 非阻塞发送单字节（封装 `SerialSendArray`）；成功返回 `1`。 |
| `SerialOnRx(Serial* device)` | 接收完成中断回调入口（由 `HAL_UART_RxCpltCallback` 路由）：将收到字节写入接收缓冲（满则累加 `rxOverflowCount`）并续启下一次接收。 |
| `SerialOnTx(Serial* device)` | 发送完成中断回调入口（由 `HAL_UART_TxCpltCallback` 路由）：推进发送尾指针并继续发送队列中下一字节。 |
| `SerialOnError(Serial* device)` | 串口错误中断回调入口（由 `HAL_UART_ErrorCallback` 路由）：累加 `errorCount`、同步接收状态并尝试重启收发。 |

---

## 2. Device（外设驱动层）

位置：`Source/Device/`

基于 `System` 层与 HAL 库实现各类板载及外接器件的驱动，包括通用数字输出、LED、按键、直流电机、正交编码器、OLED 显示屏及 MPU6050 六轴惯性传感器。所有驱动均以结构体实例传参，不硬编码具体引脚。

### 2.1 DigitalOut（通用数字输出）

文件：`Source/Device/DigitalOut.h` / `Source/Device/DigitalOut.c`

对单路 GPIO 开关量输出进行封装，通过 `isActiveHigh` 屏蔽高/低电平有效差异，翻转操作使用临界区保护。

| 接口 | 说明 |
| --- | --- |
| `DigitalOutInit(const DigitalOut* device)` | 初始化数字输出并将其置为关闭状态（`isOn = 0`）。 |
| `DigitalOutSet(const DigitalOut* device, uint8_t isOn)` | 按 `isActiveHigh` 极性设置输出开关状态（`isOn` 非零为开启，`0` 为关闭）。 |
| `DigitalOutReverse(const DigitalOut* device)` | 在临界区内翻转对应 GPIO 引脚电平。 |

### 2.2 LED（指示灯）

文件：`Source/Device/LED.h` / `Source/Device/LED.c`

`LED` 为 `DigitalOut` 的语义别名（`typedef DigitalOut LED`），使用 `LEDState`（`ledOff` / `ledOn`）提升调用可读性。

| 接口 | 说明 |
| --- | --- |
| `LEDInit(const LED* led)` | 初始化 LED 并默认熄灭。 |
| `LEDSet(const LED* led, LEDState state)` | 设置 LED 亮灭状态（`ledOn` 点亮，`ledOff` 熄灭）。 |
| `LEDReverse(const LED* led)` | 翻转 LED 当前亮灭状态。 |

### 2.3 Key（带消抖与事件锁存的按键）

文件：`Source/Device/Key.h` / `Source/Device/Key.c`

支持最多 8 路按键实例注册（`KEY_MAX_COUNT = 8`），自动向调度器注册 10ms 扫描任务，内置 20ms 软件消抖，并提供电平状态查询与一次性按下/释放边沿事件消费接口。

| 接口 | 说明 |
| --- | --- |
| `KeyInit(Key* key)` | 重置按键状态、将实例加入扫描表并向调度器注册 10ms 周期的 `KeyScanTask()`；成功返回 `1`。 |
| `KeyScanTask()` | 按键周期扫描任务：遍历已注册按键执行电平采样、20ms 消抖及按下/释放事件置位。 |
| `KeyIsPressed(const Key* key)` | 查询按键当前消抖后的稳定状态（`1` 按下，`0` 松开）。 |
| `KeyTakePressed(Key* key)` | 读取并清除“按下”边沿事件标志（消费型接口，每次按下仅返回一次 `1`）。 |
| `KeyTakeReleased(Key* key)` | 读取并清除“释放”边沿事件标志（消费型接口，每次松开仅返回一次 `1`）。 |

### 2.4 Motor（直流电机驱动）

文件：`Source/Device/Motor.h` / `Source/Device/Motor.c`

适配 TB6612 等“1 路 PWM + 2 路方向引脚（`IN1`/`IN2`）”H 桥驱动芯片，支持方向反转配置（`isDirInverted`）、浮点百分比占空比控制以及制动/滑行模式；切换方向前自动清零 PWM 防止直通或冲击。

| 接口 | 说明 |
| --- | --- |
| `MotorInit(const Motor* motor)` | 校验参数、初始化关联 `PWM` 并将方向脚置为制动状态（`IN1=1, IN2=1`）；成功返回 `1`。 |
| `MotorStart(const Motor* motor)` | 将方向脚置为安全制动状态并启动 `PWM` 输出（已启动则幂等返回 `1`）。 |
| `MotorDisable(const Motor* motor)` | 先执行制动（清零 PWM + 短接刹车）再停止 `PWM` 输出；成功返回 `1`。 |
| `MotorSetDuty(const Motor* motor, float duty)` | 设置电机占空比，范围 `[-100.0f, 100.0f]`（超界自动限幅，`NaN/Inf` 返回 `0`）；`0` 时自动制动，正负号结合 `isDirInverted` 决定正反转。 |
| `MotorStop(const Motor* motor)` | 停止电机（当前等价于 `MotorBrake()`）。 |
| `MotorBrake(const Motor* motor)` | 电气制动（清零 PWM，`IN1=1, IN2=1`）。 |
| `MotorCoast(const Motor* motor)` | 自由滑行（`IN1=0, IN2=0`，PWM 拉满以保持芯片使能态）；需在电机已启动状态下调用。 |

### 2.5 Encoder（正交编码器测速）

文件：`Source/Device/Encoder.h` / `Source/Device/Encoder.c`

基于 STM32 16 位定时器正交编码器模式（要求 `ARR == 65535`），支持 16 位计数器回绕差分计算、方向反转（`isDirInverted`）及 RPM 转速换算。

| 接口 | 说明 |
| --- | --- |
| `EncoderInit(Encoder* encoder)` | 校验定时器句柄、`ARR == 65535` 与有效 `countsPerRev`，清零计数器与内部测速状态；成功返回 `1`。 |
| `EncoderStart(Encoder* encoder)` | 清零计数与状态并启动 HAL 编码器模式（`TIM_CHANNEL_ALL`）；已启动则幂等返回 `1`。 |
| `EncoderStop(Encoder* encoder)` | 停止 HAL 编码器模式并清除增量和速度有效标志；成功返回 `1`。 |
| `EncoderUpdate(Encoder* encoder, uint32_t sampleMs)` | 按采样周期 `sampleMs`（ms）计算本次脉冲增量 `countDelta` 与转速 `speedRPM`（自动处理 16 位回绕，遇到歧义半周期 `32768` 时判无效并返回 `0`）。 |
| `EncoderGetCounter(const Encoder* encoder)` | 读取当前硬件计数器并转为有符号 16 位值（已应用 `isDirInverted`）。 |
| `EncoderGetDelta(const Encoder* encoder)` | 获取最近一次 `EncoderUpdate()` 计算得到的有符号脉冲增量。 |
| `EncoderGetSpeedRPM(const Encoder* encoder)` | 获取最近一次有效更新的转速（RPM）；速度无效时返回 `0.0f`。 |

### 2.6 OLED & OLEDFont（0.96 寸 SSD1306 显示屏与字库）

文件：`Source/Device/OLED.h` / `Source/Device/OLED.c`、`Source/Device/OLEDFont.h` / `Source/Device/OLEDFont.c`

驱动 128×64 分辨率 I2C OLED，内部维护 8 页×128 字节 GRAM 显存与脏页掩码（`dirtyMask`），使用 6×8 ASCII 点阵字库（`oledFont6x8[95][6]`，支持 8 行×21 列，行列从 1 开始编号）。通过调度器 10ms 分片刷新（常规每次最多刷 2 页）避免阻塞主循环，并内置全屏左右滑动动画合成支持。

| 接口 | 说明 |
| --- | --- |
| `OLEDInit(const OLED* oled)` | 初始化 I2C 总线、发送 SSD1306 初始化序列、清屏点亮，并向调度器注册 10ms 的 `OLEDRefreshTask()`；成功返回 `1`。 |
| `OLEDRefreshTask()` | 周期刷屏任务：按 `dirtyMask` 增量刷新脏页（非全刷模式每次最多刷 2 页，降低单次 I2C 耗时）。 |
| `OLEDProbe(const OLED* oled)` | 探测 OLED 在 I2C 总线上是否应答。 |
| `OLEDClear(const OLED* oled)` | 清空整个 GRAM 显存并标记全部 8 页待刷新。 |
| `OLEDGetCenterColumn(const char* string)` | 计算指定字符串在 21 列宽屏幕上的居中起始列号（`1 ~ 21`）。 |
| `OLEDShowChar(const OLED* oled, uint8_t line, uint8_t column, char ch)` | 在指定行列绘制普通 ASCII 字符（不可见字符替换为 `'?'`）。 |
| `OLEDShowCharEx(const OLED* oled, uint8_t line, uint8_t column, char ch, uint8_t isInverted)` | 在指定行列绘制字符，支持反白显示（`isInverted != 0`）。 |
| `OLEDShowString(const OLED* oled, uint8_t line, uint8_t column, const char* string)` | 从指定行列开始绘制字符串（超出右边界自动截断）。 |
| `OLEDShowLine(const OLED* oled, uint8_t line, uint8_t column, const char* string, uint8_t isInverted)` | 清空整行（或按反白填充背景）并在指定列绘制字符串，适合列表项与标题行渲染。 |
| `OLEDShowPopup(const OLED* oled, const char* line1, const char* line2)` | 在屏幕中部绘制带边框的双行提示弹窗。 |
| `OLEDInvertRows(const OLED* oled, uint8_t y, uint8_t height)` | 将指定像素纵坐标范围 `[y, y + height)` 内的整行显存按位取反（用于高亮光标/选中条）。 |
| `OLEDShowNum(const OLED* oled, uint8_t line, uint8_t column, uint32_t number, uint8_t length)` | 定长显示无符号十进制整数（高位补零）。 |
| `OLEDShowSignedNum(const OLED* oled, uint8_t line, uint8_t column, int32_t number, uint8_t length)` | 带正负号定长显示有符号十进制整数。 |
| `OLEDShowHexNum(const OLED* oled, uint8_t line, uint8_t column, uint32_t number, uint8_t length)` | 定长显示无符号十六进制整数（大写 `0-9A-F`）。 |
| `OLEDShowBinNum(const OLED* oled, uint8_t line, uint8_t column, uint32_t number, uint8_t length)` | 定长显示无符号二进制整数。 |
| `OLEDSlideCaptureSource(const OLED* oled)` | 将当前 GRAM 快照保存为滑动动画的“源画面”。 |
| `OLEDSlideCaptureTarget(const OLED* oled)` | 将当前 GRAM 快照保存为滑动动画的“目标画面”。 |
| `OLEDSlideCompose(const OLED* oled, uint8_t offset, uint8_t isRight)` | 按像素偏移 `offset` 与方向 `isRight` 将源/目标画面拼接写入 GRAM，并触发整屏刷新以完成滑动过渡帧。 |

### 2.7 MPU6050（六轴惯性传感器）

文件：`Source/Device/MPU6050.h` / `Source/Device/MPU6050.c`

通过 `I2CBus` 驱动 MPU6050（支持地址 `0x68` / `0x69`）。初始化时执行软复位并逐寄存器回读校验，配置为：时钟源 PLL X 轴、`DLPF = 3`（44Hz/42Hz）、采样分频 `4`（200Hz 采样率）、陀螺仪量程 `±1000 °/s`、加速度计量程 `±4 g`，并开启数据就绪中断状态位。

| 接口 | 说明 |
| --- | --- |
| `MPU6050Init(MPU6050* mpu)` | 校验参数与 `WHO_AM_I`（`0x68`）、软复位芯片、写入全部配置寄存器并逐项回读验证；成功返回 `1`。 |
| `MPU6050GetID(const MPU6050* mpu, uint8_t* id)` | 读取设备 `WHO_AM_I`（`0x75`）寄存器值到 `*id`；成功返回 `1`。 |
| `MPU6050CheckReady(const MPU6050* mpu, uint8_t* isReady)` | 查询中断状态寄存器（`0x3A`）的 `DATA_RDY` 位，判断是否有新采样数据就绪；通信成功返回 `1`。 |
| `MPU6050ReadRaw(const MPU6050* mpu, MPU6050Raw* data)` | 一次性突发读取 14 字节原始数据，解码三轴加速度、温度与三轴角速度的 16 位有符号原始值；成功返回 `1`。 |
| `MPU6050ReadData(const MPU6050* mpu, MPU6050Data* data)` | 读取并换算为标准物理单位：加速度（`m/s²`）、温度（`℃`）、角速度（`rad/s`）；成功返回 `1`。 |

---

## 3. Board（板级支持层）

位置：`Source/Board/`

将 `System` 与 `Device` 层的抽象驱动绑定到当前 STM32F407 硬件平台的实际外设句柄和 GPIO 引脚，统一管理板级对象实例化、上电初始化顺序以及 HAL 中断弱回调路由。

### 3.1 Board（板级对象与初始化）

文件：`Source/Board/Board.h` / `Source/Board/Board.c`

#### 对外暴露的板级硬件对象

| 对象 | 类型 | 硬件绑定与配置 |
| --- | --- | --- |
| `debugSerial` | `Serial` | 调试串口实例（已声明并接入中断路由，待绑定具体 UART 句柄并初始化）。 |
| `mpu6050` | `MPU6050` | 硬件 `I2C2`（`hi2c2`，超时 `3ms`），7 位地址 `0x68`。 |
| `oled` | `OLED` | 软件 I2C（`OLED_SCL`/`OLED_SDA`，`delayUs = 1`），7 位地址 `0x3C`。 |
| `motorLeft` | `Motor` | `TIM8_CH3` PWM + `MOTOR_A_IN1` / `MOTOR_A_IN2`（`isDirInverted = 0`）。 |
| `motorRight` | `Motor` | `TIM4_CH3` PWM + `MOTOR_B_IN1` / `MOTOR_B_IN2`（`isDirInverted = 0`）。 |
| `encoderLeft` | `Encoder` | `TIM3` 编码器模式，`countsPerRev = 13 × 4 × 20.409`（`isDirInverted = 0`）。 |
| `encoderRight` | `Encoder` | `TIM1` 编码器模式，`countsPerRev = 13 × 4 × 20.409`（`isDirInverted = 0`）。 |
| `led1` / `led2` | `const LED` | `CAR_LED1` / `CAR_LED2`，低电平点亮（`isActiveHigh = 0`）。 |
| `key1` ~ `key4` | `Key` | `KEY1` ~ `KEY4`，低电平有效（`isActiveHigh = 0`）。 |

#### 对外暴露接口

| 接口 | 说明 |
| --- | --- |
| `BoardInit()` | 按依赖顺序完成板级统一初始化：先初始化 `Timer`、`Delay`、`Scheduler`，再初始化 `LED`、`Key`、`OLED`、`Motor`、`Encoder`（并启动编码器）与 `MPU6050`；任一关键器件（电机、编码器、MPU6050）初始化失败时进入 `Error_Handler()`。 |
| `BoardProcess()` | 板级前台轮询入口（预留给串口保活 `SerialPoll()` 等板级周期维护逻辑）。 |

### 3.2 BoardIRQ（HAL 中断回调路由）

文件：`Source/Board/BoardIRQ.c`

保持 CubeMX 生成的 `stm32f4xx_it.c` 原样，将所有用户层的 HAL 弱回调集中在此文件路由到对应驱动实例。

| 回调接口 | 说明 |
| --- | --- |
| `HAL_UART_RxCpltCallback(UART_HandleTypeDef* handle)` | 若为 `debugSerial` 对应句柄，转发至 `SerialOnRx(&debugSerial)`。 |
| `HAL_UART_TxCpltCallback(UART_HandleTypeDef* handle)` | 若为 `debugSerial` 对应句柄，转发至 `SerialOnTx(&debugSerial)`。 |
| `HAL_UART_ErrorCallback(UART_HandleTypeDef* handle)` | 若为 `debugSerial` 对应句柄，转发至 `SerialOnError(&debugSerial)`。 |

---

## 4. Algorithm（算法层）

位置：`Source/Algorithm/`

硬件无关的纯数学与控制算法模块，包含 PID 控制器、一阶互补滤波器与六轴姿态解算。所有浮点输入与中间量均带有 `isfinite()` 异常防护，避免 `NaN/Inf` 污染控制环路。

### 4.1 PID（带抗积分饱和的 PID 控制器）

文件：`Source/Algorithm/PID.h` / `Source/Algorithm/PID.c`

采用对称限幅（`±outputLimit`、`±integralLimit`）与微分先行（直接使用外部测得的反馈变化率 `feedbackRate`，如陀螺仪角速度，计算 $D = -K_d \cdot \text{feedbackRate}$），内置输出饱和时的抗积分饱和（anti-windup）钳位以及积分使能开关。

| 接口 | 说明 |
| --- | --- |
| `PIDInit(PID* pid)` | 校验参数合法性（`kp`/`ki`/`kd` 有限、`outputLimit > 0`、`integralLimit >= 0`），清零内部状态并默认开启积分；成功返回 `1`。 |
| `PIDReset(PID* pid)` | 清零积分累积量 `integral` 与当前输出 `output`（不修改增益和限幅配置）。 |
| `PIDSetIntegralEnabled(PID* pid, uint8_t isEnabled)` | 动态开启或冻结积分累积（`isEnabled != 0` 开启；冻结时保留当前 `integral` 值但不再累加）。 |
| `PIDSetGains(PID* pid, float kp, float ki, float kd)` | 运行时更新 `kp`、`ki`、`kd` 增益；当 `ki == 0` 时自动清零积分项；成功返回 `1`。 |
| `PIDSetLimits(PID* pid, float outputLimit, float integralLimit)` | 运行时更新输出限幅与积分限幅，并对当前 `integral` 和 `output` 立即重新钳位；成功返回 `1`。 |
| `PIDUpdate(PID* pid, float error, float feedbackRate, float dt)` | 执行一次 PID 计算：按给定误差 `error`、反馈变化率 `feedbackRate` 与步长 `dt`（秒）更新 `pid->integral` 与 `pid->output`（含抗饱和与限幅）；参数或中间结果非法时保持原状态并返回 `0`。 |

### 4.2 (Filter)Complementary（一阶角度互补滤波）

文件：`Source/Algorithm/FComplementary.h` / `Source/Algorithm/FComplementary.c`

面向弧度制角度的一阶互补滤波器：先按角速度积分预测，再根据时间常数 `tau` 计算滤波系数 $\alpha = \frac{\tau}{\tau + dt}$ 融合参考角度（如加速度计倾角），全程在 $[-\pi, \pi)$ 范围内做角度回绕（wrap）避免 $\pm\pi$ 跳变，并支持通过 `useReference` 动态门控参考源。

| 接口 | 说明 |
| --- | --- |
| `FComplementaryInit(FComplementary* filter, float tau, float initialAngle)` | 校验时间常数（`tau > 0`）与初始角（弧度），回绕后写入 `angle` 并标记已初始化；成功返回 `1`。 |
| `FComplementaryReset(FComplementary* filter, float initialAngle)` | 在不改变 `tau` 的前提下将滤波器当前角度重置为 `initialAngle`（弧度）；成功返回 `1`。 |
| `FComplementaryUpdate(FComplementary* filter, float referenceAngle, float angleRate, float dt, uint8_t useReference)` | 执行一次互补滤波更新：`angleRate`（rad/s）积分预测；当 `useReference != 0` 时用 `referenceAngle`（rad）修正预测角，否则纯陀螺仪积分；成功返回 `1`。 |

### 4.3 Attitude（六轴姿态解算）

文件：`Source/Algorithm/Attitude.h` / `Source/Algorithm/Attitude.c`

基于 `(Filter)Complementary` 实现横滚角（`roll`）与俯仰角（`pitch`）解算（输出单位均为弧度）。内置功能包括：
- 传感器坐标系重映射（`axisMap`）；
- 上电静止自动校准（需连续 `200` 帧满足重力模长在 `g ± 10%` 内、陀螺仪零偏与抖动在阈值内，自动求取三轴 `gyroBias`）；
- 动态加速度门控（加速度模长偏离重力 `10%` 以上时自动关闭加速度参考，仅用陀螺仪积分）；
- 机体角速度到欧拉角速率的非线性转换、`±80°`（`1.396 rad`）俯仰奇异保护及采样超时（`> 30ms`）自动失效重建。

| 接口 | 说明 |
| --- | --- |
| `AttitudeInit()` | 标记姿态模块已初始化并触发一次零偏校准复位（内部调用 `AttitudeCalibrate()`）。 |
| `AttitudeCalibrate()` | 清空姿态数据、滤波器状态与陀螺仪零偏，重新进入静止 200 点零偏校准流程。 |
| `AttitudeUpdate(const AttitudeInput* input, uint32_t now)` | 输入 SI 单位的六轴数据（加速度 `m/s²`、角速度 `rad/s`）与当前毫秒时间戳 `now`，推进零偏校准或姿态互补融合；输出有效时更新内部状态并返回 `1`，校准中/超时/超角/输入非法返回 `0`。 |
| `AttitudeGet()` | 返回指向内部 `AttitudeData` 的只读指针，包含去偏后的六轴物理量、`roll`/`pitch`（弧度）、时间戳 `lastTick` 以及 `isCalibrated`/`isValid` 标志。 |

---

## 5. Menu（菜单交互层）

位置：`Source/Menu/`

基于板载 OLED 与 4 路按键构建的分层菜单框架，内部进一步拆分为 **动画内核（`MenuAnim`）→ 视图组件（`MenuView`）→ 页面逻辑（`MenuPage`）→ 核心调度（`MenuCore`）** 四个子模块，支持 200ms 整屏左右滑动切页、100ms 列表光标缓动高亮与 500ms 闪烁提示。

### 5.1 MenuAnim（闪烁与缓动动画）

文件：`Source/Menu/MenuAnim.h` / `Source/Menu/MenuAnim.c`

纯时间驱动的动画状态机，不直接操作显示硬件；滑动动画采用二次缓出曲线（ease-out quadratic）实现平滑减速。

| 接口 | 说明 |
| --- | --- |
| `MenuBlinkReset(MenuBlink* blink, uint32_t now)` | 重置闪烁计时并将可见状态置为 `1`。 |
| `MenuBlinkUpdate(MenuBlink* blink, uint32_t now, uint32_t blinkTime)` | 按周期 `blinkTime`（ms）推进闪烁翻转（`blinkTime == 0` 时常显），返回当前是否可见（`1` / `0`）。 |
| `MenuSlideStart(MenuSlide* slide, int16_t start, int16_t target, uint32_t now, uint32_t slideTime)` | 启动从 `start` 到 `target`、时长 `slideTime`（ms）的滑动动画（`slideTime == 0` 时立即到达目标值）。 |
| `MenuSlideUpdate(MenuSlide* slide, uint32_t now)` | 按当前时间戳 `now` 计算二次缓出插值并更新 `slide->current`；若本帧位置发生变化返回 `1`，未变化或已结束返回 `0`。 |

### 5.2 MenuView（OLED 视图组件与过渡渲染）

文件：`Source/Menu/MenuView.h` / `Source/Menu/MenuView.c`

将 128×64 OLED（8 行）划分为固定视觉布局：第 1 行主标题、第 2 行副标题、第 3~7 行列表区（最多 5 项，带反白高亮条与闪烁 `>` 指示符）、第 8 行底部四键提示栏，并封装切页快照与滑动合成。

| 接口 | 说明 |
| --- | --- |
| `MenuViewInit()` | 初始化列表动画状态并复位所有闪烁计时器。 |
| `MenuViewResume()` | 恢复视图状态（复位标题/副标题闪烁节拍并清除副标题缓存，常用于切页完成或进入新页面时）。 |
| `MenuViewCaptureSource()` | 捕获当前 OLED 显存作为页面滑动切换的源画面。 |
| `MenuViewCaptureTarget()` | 捕获当前 OLED 显存作为页面滑动切换的目标画面。 |
| `MenuViewSlide(int16_t offset)` | 按有符号像素偏移 `offset` 合成并刷新滑动过渡帧（正值向左滑入、负值向右滑入）。 |
| `MenuShowTitle(const char* title, uint32_t blinkTime, uint8_t isFullRedraw)` | 在第 1 行居中显示页面主标题，`blinkTime > 0` 时跟随主节拍闪烁。 |
| `MenuShowSubtitle(const char* text, uint32_t blinkTime)` | 在第 2 行居中显示副标题，文本变更时自动复位闪烁，支持独立闪烁周期。 |
| `MenuShowSign(uint8_t line, uint8_t column, uint32_t blinkTime)` | 在指定行列绘制反白选中指示符 `>`（支持随主节拍闪烁）。 |
| `MenuShowList(const char* const* items, uint8_t count, uint8_t index, uint8_t isFullRedraw)` | 在第 3~7 行渲染最多 5 项列表，驱动 100ms 光标反白条平滑滑动，并在光标停稳后显示闪烁 `>` 指示符。 |
| `MenuShowButtonConfig(const char* label1, const char* label2, const char* label3, const char* label4)` | 在第 8 行居中格式化显示 4 个按键的两字符功能提示（如 `1:DN 2:UP 3:OK 4:--`，空指针显示 `--`）。 |
| `MenuShowPopup(const char* line1, const char* line2)` | 居中显示双行带边框提示弹窗。 |

### 5.3 MenuPage（页面定义与业务交互）

文件：`Source/Menu/MenuPage.h` / `Source/Menu/MenuPage.c`

定义菜单各页面的内容与按键响应逻辑。当前包含主选择页（`menuPageSelection`）与 5 个模式子页（`MODE I ~ MODE V`：`Balance Hold`、`Single Loop`、`Figure Eight`、`Path Replay`、`Remote Control`）。

| 接口 | 说明 |
| --- | --- |
| `MenuPageInit()` | 初始化视图层及主菜单与各模式子页的选中索引。 |
| `MenuPageOnEnter(MenuPage page)` | 页面切换钩子：恢复视图闪烁状态，进入模式子页时将该页选项索引重置为 `0`。 |
| `MenuPageProcess(MenuPage page, MenuKey key, uint8_t isFullRedraw)` | 根据当前页面、按键事件与重绘标志刷新页面 UI，并返回下一步应停留或跳转的目标 `MenuPage`。 |

### 5.4 MenuCore（菜单核心调度与页面切换）

文件：`Source/Menu/MenuCore.h` / `Source/Menu/MenuCore.c`

将按键映射为菜单语义（`key1` 下移、`key2` 上移、`key3` 确认、`key4` 返回），通过调度器以 20ms 周期驱动页面刷新与切页滑动动画，并在过渡动画期间自动丢弃误触按键。

| 接口 | 说明 |
| --- | --- |
| `MenuInit()` | 初始化菜单状态（默认进入 `menuPageSelection`）、初始化页面并向调度器注册 20ms 周期的 `MenuTask()`；成功返回 `1`。 |
| `MenuTask()` | 菜单 20ms 周期任务：处理按键消费、驱动切页 200ms 滑动动画以及调用 `MenuPageProcess()` 执行常规页面刷新与跳转。 |
| `MenuGetPage()` | 获取当前所处的页面枚举值（`MenuPage`）。 |
| `MenuSwitchPage(MenuPage nextPage)` | 请求切换到目标页面：捕获当前画面快照、设置滑动方向（返回主选择页向右滑 `-128`，进入子页向左滑 `+128`）并触发 `MenuPageOnEnter()`。 |
| `MenuRequestRedraw()` | 置位全量重绘标志，强制下一周期执行一次完整页面重绘。 |

---

## 6. Control（顶层控制层）

位置：`Source/Control/`

整车应用的顶层编排入口，负责衔接 `Core/Src/main.c` 与下层各子系统（`Board`、`Algorithm`、`Menu`、`Scheduler`）。

### 6.1 Car（整车入口与主循环编排）

文件：`Source/Control/Car.h` / `Source/Control/Car.c`

由 `Core/Src/main.c` 在外设初始化完成后调用 `CarInit()`，并在 `while (1)` 主循环中持续调用 `CarProcess()`，将 CubeMX 生成代码与用户应用解耦。

| 接口 | 说明 |
| --- | --- |
| `CarInit()` | 整车总初始化入口：依次执行 `BoardInit()`、`AttitudeInit()` 与 `MenuInit()`，完成硬件、姿态解算与菜单任务注册。 |
| `CarProcess()` | 整车主循环入口：依次调用 `BoardProcess()` 与 `TaskProcess()`，驱动板级轮询与所有已注册的周期调度任务。 |
