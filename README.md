# Balance Car

Powered by JZWSBDEM [Narcissus-Technology]

## Project Introduction

A two-wheeled self-balancing vehicle firmware project based on the **STM32F407ZGT6**, developed with **STM32CubeMX, the STM32 HAL library, and Keil MDK-ARM V5**. The MCU runs at **168 MHz**.

The project combines MPU6050 attitude estimation, encoder-based odometry, cascaded speed and pitch control, line tracking, path recording and replay, and remote control. Five operating modes are available through the OLED menu:

| Mode | Function |
| --- | --- |
| **I — Balance Hold** | Maintain balance and use a position loop to return after forward or backward displacement along the vehicle's heading. |
| **II — Single Loop** | Follow A → B → C → D → A, signal at each waypoint, and stop at the finish, with a 30-second time limit. |
| **III — Figure Eight** | Repeat A → C → B → D → A for one to four laps (default four), signal at each waypoint, and stop after the final lap. |
| **IV — Path Replay** | Record a supported manually pushed path, optionally save it to Flash, and replay it after manual alignment at the starting position and heading. Maintain balance at the destination. |
| **V — Remote Control** | Accept Bluetooth or browser-based serial commands for speed and steering, with input timeout handling and zero-speed balancing after stopping. |

The onboard OLED, [PC Console](Console/README.md) and [Android Console](Console/Android/README.md) support live tuning and monitoring. Parameters and recorded paths use separate CRC-checked A/B Flash slots. The adaptive complementary filter supplies pitch by default. Kalman and Mahony estimates are also selectable.

The firmware is organized into **Board, Device, System, Control, Menu, Algorithm, Logic, Page, and Util** layers. Shared mode control is managed by `Car`, fault reporting by `Reporter`, and output protection by TIM6 and the independent watchdog.

**Vehicle testing** — All five modes have completed physical runs on the project vehicle. Mode III completed four-lap runs at 0.75 m/s on both diagonals and arcs (with Yaw Rate Feed Forward = 6.000 and Turn Lead = 0 m). These are test settings, not firmware defaults. Starting pose and wheel calibration affect repeatability.

[Competition task sheet (PDF)](Console/Miscellaneous/2024%20年全国大学生电子设计竞赛H题_自动行驶小车.pdf)

<p align="center">
  <img src="Console/Miscellaneous/question.png" alt="Balance car project task overview" width="90%">
</p>

## Module Details

<details>
<summary><strong>1. Board (Hardware Bindings and Interrupt Routing)</strong></summary>

Location: `Source/Board/`

The Board layer connects reusable device drivers to this vehicle's CubeMX peripherals and GPIO definitions. It owns the shared hardware instances, coordinates initialization, exposes initialization results, and routes HAL callbacks. Device protocols remain in Device; control and operating-mode decisions remain in higher layers.

### 1.1 Board (Hardware Instances and Startup)

Files: `Source/Board/Board.h` / `Source/Board/Board.c`

The current hardware bindings are:

| Instance | Binding / configuration |
| --- | --- |
| `debugSerial` | USART1. |
| `bluetoothSerial`, `bluetooth` | USART2 and its Bluetooth command parser. |
| `mpu6050` | Hardware I2C2, 7-bit address `0x68`, blocking bus timeout 3 ms. |
| `greyscale` | Software I2C using `TRACK_SCL` / `TRACK_SDA`, delay setting 5 us, address `0x4C`. |
| `oled` | Software I2C using `OLED_SCL` / `OLED_SDA`, delay setting 1 us, address `0x3C`. |
| `motorLeft`, `motorRight` | TIM8 CH3 / TIM4 CH3, with `MOTOR_A_*` / `MOTOR_B_*` direction pins. Both direction-inversion defaults are `0`. |
| `encoderLeft`, `encoderRight` | TIM3 / TIM1. Both default to `13 × 4 × 20.409` counts per wheel revolution and direction inversion `1`. |
| `led1`, `led2` | `CAR_LED1` / `CAR_LED2`, active low. |
| `buzzer` | `BUZZER`, active high. |
| `key1` to `key4` | `KEY1` to `KEY4`, active low. |

GPIO pin numbers, alternate functions, peripheral clocks, and timer setup come from the CubeMX-generated configuration. The encoder ratio above is the board default; application parameter loading can apply the saved calibration.

| Interface | Description |
| --- | --- |
| `BoardInit()` | Reset hardware status; initialize Timer, Delay, and Scheduler; initialize LEDs, buzzer, keys, OLED, both serial instances, and Bluetooth parsing. |
| `BoardMotionInit()` | Initialize motors, start encoders, initialize MPU6050 and greyscale acquisition, then start the TIM6 safety interrupt. Record motor, encoder, and IMU initialization failures through Reporter. |
| `BoardProcess()` | Poll both serial instances to retry reception and advance queued transmission. |
| `BoardMotionEmergencyStop()` | Directly disable motor PWM output registers and set both bridge direction pairs high. Used by the TIM6 protection path and fatal-error handling. |
| `BoardGetHardwareStatus()` | Return a read-only pointer to initialization flags, refreshing the IMU flag from its current driver state. |

`BoardMotionInit()` returns `0` if TIM6 cannot start. A return value of `1` does **not** mean every peripheral initialized successfully: individual flags must still be checked by the control layers. `BoardHardwareStatus` contains OLED, IMU, both motors, both encoders, four keys, and greyscale flags. These are initialization results, not continuous health checks.

The emergency stop bypasses HAL and normal PWM state bookkeeping so it can force the configured hardware into its braking state. Normal stop/start operations belong to Motor and Balance. IMU communication recovery belongs to `MPU6050Recover()` in the Device layer.

### 1.2 BoardIRQ (HAL Callback Dispatch)

File: `Source/Board/BoardIRQ.c`

Centralizes the application's HAL callbacks and selects the matching device by peripheral handle. These are interrupt callbacks, not foreground application interfaces.

| Callback | Dispatch |
| --- | --- |
| `HAL_TIM_PeriodElapsedCallback()` | TIM6 calls `BalanceSafetyTick()`. TIM7 calls `IndicatorOnTimer()` for status LED PWM. |
| `HAL_UART_RxCpltCallback()` | USART1 / USART2 -> the matching `SerialOnRx()`. |
| `HAL_UART_TxCpltCallback()` | USART1 / USART2 -> the matching `SerialOnTx()`. |
| `HAL_UART_ErrorCallback()` | USART1 / USART2 -> the matching `SerialOnError()`. |
| `HAL_I2C_MemRxCpltCallback()` | The IMU's hardware I2C handle -> `MPU6050OnRx()`. |
| `HAL_I2C_ErrorCallback()` | The IMU's hardware I2C handle -> `MPU6050OnError()`. |

</details>

<details>
<summary><strong>2. Device (Device Drivers)</strong></summary>

Location: `Source/Device/`

Device modules implement peripheral behavior using System services and configuration structures supplied by Board. They expose samples, input events, display operations, and actuator commands. Attitude estimation, line-position calculation, PID control, and mode state machines belong to higher layers.

Unless otherwise stated, status-returning functions use `1` for success and `0` for failure. Modules below follow their order in the Keil project.

### 2.1 DigitalOut (Shared GPIO Output)

Files: `Source/Device/DigitalOut.h` / `Source/Device/DigitalOut.c`

Provides the shared port, pin, and active-level implementation used by LED and Buzzer. GPIO mode configuration is supplied by CubeMX.

| Interface | Description |
| --- | --- |
| `DigitalOutInit(const DigitalOut* device)` | Set the configured output inactive. |
| `DigitalOutSet(const DigitalOut* device, uint8_t isOn)` | Convert logical on/off to the configured active-high or active-low GPIO level. |
| `DigitalOutReverse(const DigitalOut* device)` | Toggle the pin inside a short interrupt-masked section. |

### 2.2 Buzzer (Buzzer Output)

Files: `Source/Device/Buzzer.h` / `Source/Device/Buzzer.c`

A named wrapper around DigitalOut. `Buzzer` shares the DigitalOut structure, including active-level configuration.

| Interface | Description |
| --- | --- |
| `BuzzerInit(const Buzzer* buzzer)` | Set the output to its inactive state. |
| `BuzzerSet(const Buzzer* buzzer, BuzzerState state)` | Select `buzzerOn` or `buzzerOff`. |
| `BuzzerReverse(const Buzzer* buzzer)` | Toggle the output level. |

This driver only switches the GPIO. Beep duration and signaling sequences are handled by Indicator; it does not synthesize audio frequencies.

### 2.3 Bluetooth (Remote Command Parsing)

Files: `Source/Device/Bluetooth.h` / `Source/Device/Bluetooth.c`

Parses incoming bytes into a `BluetoothCommand`: normalized `throttle` and `turn`, a horn flag, a millisecond timestamp, and a movement-valid flag. It does not configure module pairing or AT settings, poll UART itself, or drive the motors. Console supplies incoming bytes; remote-control logic applies command selection and timeout policy.

| Interface | Description |
| --- | --- |
| `BluetoothInit(Bluetooth* bt)` | Validate the assigned Serial pointer, reset parser state, and mark the parser initialized. |
| `BluetoothReset(Bluetooth* bt)` | Clear the pending command and incomplete text frame. Does not discard the Serial RX queue. |
| `BluetoothFeedByte(Bluetooth* bt, uint8_t byte)` | Parse one byte using the current tick. |
| `BluetoothFeedTimedByte(Bluetooth* bt, uint8_t byte, uint32_t tick)` | Parse one byte with its original receive timestamp. |
| `BluetoothTakeCommand(Bluetooth* bt, BluetoothCommand* out)` | Copy a pending movement/horn command and consume its pending flags. |

| Input | Command |
| --- | --- |
| `0` / `1` / `2` / `3` / `4` / `5` | Neutral / forward / reverse / positive turn / negative turn / horn. |
| `$S` + newline | Neutral command. |
| `$H` + newline | Horn command. |
| `$J,throttle,turn` + newline | Signed integer percentages, converted to floats and clamped to `[-1, 1]`. Example: `$J,50,-20`. |

Text command letters also accept lowercase; CR or LF completes a frame. The line buffer is 24 bytes including its terminator. Text commands retain the timestamp captured at the opening `$`. Horn-only input does not refresh an already pending movement command's timestamp. The parser stores the latest command rather than a command FIFO.

### 2.4 Encoder (Wheel Count and Speed Sampling)

Files: `Source/Device/Encoder.h` / `Source/Device/Encoder.c`

Wraps a 16-bit timer in encoder mode. Each instance stores the previous counter, latest signed count delta, effective counts per wheel revolution, direction inversion, and speed validity. Timer ARR must be `65535`.

| Interface | Description |
| --- | --- |
| `EncoderInit(Encoder* encoder)` | Validate timer/count configuration, clear the hardware counter and sampling state, and mark initialized. |
| `EncoderStart(Encoder* encoder)` | Clear sampling state and the hardware counter, then start both encoder channels. An already started instance returns success. |
| `EncoderStop(Encoder* encoder)` | Stop encoder channels and clear sampling state. |
| `EncoderReset(Encoder* encoder)` | Rebase sampling to the current hardware count and clear delta/speed validity without clearing the hardware counter. |
| `EncoderUpdate(Encoder* encoder, uint32_t sampleMs)` | Calculate signed modular count change and RPM using the supplied nonzero elapsed milliseconds. |
| `EncoderGetCounter(const Encoder* encoder)` | Return a direction-adjusted signed 16-bit counter snapshot as `int32_t`. |
| `EncoderGetDelta(const Encoder* encoder)` | Return the latest sampled count delta. |
| `EncoderGetSpeedRPM(const Encoder* encoder)` | Return wheel RPM, or zero when the speed sample is invalid. |

Counter wrap is handled by choosing the shorter signed modular change. Each sampling interval must therefore contain fewer than 32768 counts in magnitude; the exactly ambiguous half-range is rejected. `EncoderGetCounter()` is not an accumulated position. Odometry converts deltas into wheel travel and vehicle position; wheel-speed filtering also belongs above this driver.

### 2.5 Greyscale (Eight-Channel Track Sensor)

Files: `Source/Device/Greyscale.h` / `Source/Device/Greyscale.c`

Communicates with the eight-channel I2C greyscale sensor. Initialization checks the sensor response and firmware version, enables all channels, and enables normalization on supported firmware (`version >= 0x36`). The driver maintains one active sensor and one shared cached frame.

| Interface | Description |
| --- | --- |
| `GreyscaleInit(Greyscale* sensor)` | Initialize communication/configuration and register the 5 ms acquisition task. |
| `GreyscaleTask()` | Advance staged analog/digital acquisition and error checks. |
| `GreyscaleGetData()` | Return a read-only pointer to the shared cached `GreyscaleData`. |
| `GreyscaleReadData(const Greyscale* sensor, GreyscaleData* data)` | Directly read the eight analog values and set their validity. Does not assemble a complete timestamped analog/digital frame. |
| `GreyscaleReadDigital(const Greyscale* sensor, uint8_t* value)` | Directly read the eight-channel digital bit mask. |
| `GreyscaleReadError(const Greyscale* sensor, uint8_t* error)` | Directly read the sensor error code. |

The task normally starts analog sampling every 20 ms and completes digital acquisition on a following task invocation. A committed cache includes `values[8]`, `digital`, `frame`, `tick`, `error`, and `isValid`. Three consecutive failed acquisition cycles invalidate it; consumers also check sample age. Tracker performs line-position calculation and filtering.

### 2.6 Key (Debounced Button Events)

Files: `Source/Device/Key.h` / `Source/Device/Key.c`

Supports up to eight registered keys, scanned every 10 ms with a 20 ms debounce interval. Each key stores its stable pressed state and separate pending press/release flags.

| Interface | Description |
| --- | --- |
| `KeyInit(Key* key)` | Register a GPIO key and ensure the shared scan task is registered. |
| `KeyScanTask()` | Sample keys and latch debounced transitions. |
| `KeyIsPressed(const Key* key)` | Read the current stable pressed state without consuming an event. |
| `KeyTakePressed(Key* key)` | Return and clear the pending press flag. |
| `KeyTakeReleased(Key* key)` | Return and clear the pending release flag. |
| `KeyTrigger(Key* key)` | Inject a pending press event without changing the physical stable state. |

Event flags are latches, not event counters. The driver does not implement long-press or automatic-repeat behavior.

### 2.7 LED (LED Output)

Files: `Source/Device/LED.h` / `Source/Device/LED.c`

A named DigitalOut wrapper for status LEDs. Board selects the active level; Indicator handles timed signaling.

| Interface | Description |
| --- | --- |
| `LEDInit(const LED* led)` | Set the LED inactive. |
| `LEDSet(const LED* led, LEDState state)` | Select `ledOn` or `ledOff`. |
| `LEDReverse(const LED* led)` | Toggle the output level. |

### 2.8 Motor (Signed PWM and Bridge States)

Files: `Source/Device/Motor.h` / `Source/Device/Motor.c`

Combines one PWM channel with two direction pins. `MotorSetDuty()` accepts a finite signed percentage in `[-100, 100]`, clamps larger magnitudes, applies direction inversion, and converts magnitude to PWM compare counts. Compare output is cleared before changing direction pins.

| Interface | Description |
| --- | --- |
| `MotorInit(const Motor* motor)` | Initialize PWM and place the direction pins in the configured braking state. |
| `MotorStart(const Motor* motor)` | Set the braking direction state and start PWM with zero compare. |
| `MotorDisable(const Motor* motor)` | Apply braking, then stop the PWM channel. |
| `MotorSetDuty(const Motor* motor, float duty)` | Apply signed duty to an initialized, started motor. Zero requests `MotorStop()`. |
| `MotorStop(const Motor* motor)` | Use the same operation as `MotorBrake()`. |
| `MotorBrake(const Motor* motor)` | Clear PWM compare and set both direction pins high; leave the PWM channel started. |
| `MotorCoast(const Motor* motor)` | Set both direction pins low and PWM compare to a full period, following the current bridge wiring convention. |

Brake and disable have different PWM start states. These pin combinations describe the current hardware convention and must be checked if the motor bridge changes. PID output generation and direction-sign calibration are handled above this driver.

### 2.9 OLED (Buffered Display Driver)

Files: `Source/Device/OLED.h` / `Source/Device/OLED.c`

Drives a **128 × 64** monochrome I2C display with one shared active display and RAM framebuffer. The 6 × 8 font provides eight text lines and 21 complete character columns. Text line/column coordinates are **1-based**; raw page indexes and pixel row indexes are **0-based**.

After initialization, drawing modifies RAM. A background task registered every 5 ms sends at most one pending **16-byte tile** per invocation, comparing against the last sent content and retrying uncertain tiles. Display refresh is gradual rather than an immediate full-frame transfer.

| Interface | Description |
| --- | --- |
| `OLEDInit(const OLED* oled)` | Initialize the bus/display, synchronously clear its eight pages, enable the display, and register background refresh. |
| `OLEDRefreshTask()` | Send at most one pending tile and update the sent-content cache. |
| `OLEDProbe(const OLED* oled)` | Check the display's I2C acknowledgement. |
| `OLEDClear(const OLED* oled)` | Clear the RAM framebuffer and mark it dirty. |
| `OLEDGetCenterColumn(const char* string)` | Calculate a 1-based centered column for up to 21 characters. |
| `OLEDShowChar(const OLED* oled, uint8_t line, uint8_t column, char ch)` | Draw one normal character. |
| `OLEDShowCharEx(const OLED* oled, uint8_t line, uint8_t column, char ch, uint8_t isInverted)` | Draw one character with optional inversion. |
| `OLEDShowString(const OLED* oled, uint8_t line, uint8_t column, const char* string)` | Draw a string from the specified text position. |
| `OLEDShowLine(const OLED* oled, uint8_t line, uint8_t column, const char* string, uint8_t isInverted)` | Draw a text line with optional inversion. |
| `OLEDInvertRows(const OLED* oled, uint8_t y, uint8_t height)` | Invert a range of pixel rows in RAM. |
| `OLEDShowNum(const OLED* oled, uint8_t line, uint8_t column, uint32_t number, uint8_t length)` | Draw an unsigned decimal number. |
| `OLEDShowSignedNum(const OLED* oled, uint8_t line, uint8_t column, int32_t number, uint8_t length)` | Draw a signed decimal number. |
| `OLEDShowHexNum(const OLED* oled, uint8_t line, uint8_t column, uint32_t number, uint8_t length)` | Draw an unsigned hexadecimal number. |
| `OLEDShowBinNum(const OLED* oled, uint8_t line, uint8_t column, uint32_t number, uint8_t length)` | Draw an unsigned binary number. |
| `OLEDReadBuffer(const OLED* oled, uint8_t buffer[OLED_PAGES][OLED_WIDTH])` | Copy the RAM framebuffer into the supplied buffer; does not read display memory over I2C. |
| `OLEDWritePage(const OLED* oled, uint8_t page, const uint8_t data[OLED_WIDTH])` | Replace one RAM page and mark it dirty. |
| `OLEDRequestFullRefresh(const OLED* oled)` | Mark all tiles uncertain/dirty so the background task retransmits the complete framebuffer. |

Menu composition, page navigation, animation, and error popups belong to Menu and Page. This driver supplies their drawing and refresh operations.

### 2.10 OLEDFont (ASCII Font Data)

Files: `Source/Device/OLEDFont.h` / `Source/Device/OLEDFont.c`

Exports `const uint8_t oledFont6x8[95][6]`, containing six column bytes for each printable ASCII character from space (`0x20`) through tilde (`0x7E`). This is a read-only font asset used by OLED and has no public functions.

### 2.11 MPU6050 (IMU Sampling and Recovery)

Files: `Source/Device/MPU6050.h` / `Source/Device/MPU6050.c`

Initializes the IMU, decodes accelerometer/gyroscope/temperature samples, manages asynchronous reads, and recovers its hardware I2C connection. The configuration uses a 200 Hz sample rate, DLPF setting `3`, accelerometer range ±4 g, and gyroscope range ±1000 degrees/s. Initialization validates identity, performs a device reset, writes configuration, and reads settings back.

`MPU6050Raw` contains signed raw counts. `MPU6050Data` contains acceleration in **m/s²**, angular velocity in **rad/s**, and temperature in **degrees Celsius**. Bias calibration, coordinate interpretation, and attitude filters belong to Estimator and Algorithm.

| Interface | Description |
| --- | --- |
| `MPU6050Init(MPU6050* mpu)` | Reset and configure the sensor, preserving identity/diagnostic fields and initialization status. |
| `MPU6050Recover(MPU6050* mpu)` | Mark the sensor uninitialized, reset its hardware I2C peripheral, and rerun sensor initialization. This is a blocking recovery operation. |
| `MPU6050GetID(const MPU6050* mpu, uint8_t* id)` | Read the identity register. |
| `MPU6050CheckReady(const MPU6050* mpu, uint8_t* isReady)` | Read the data-ready status; function success and sample readiness are separate results. |
| `MPU6050ReadRaw(const MPU6050* mpu, MPU6050Raw* data)` | Blocking read of the 14-byte raw sample. |
| `MPU6050ReadData(const MPU6050* mpu, MPU6050Data* data)` | Blocking read and unit conversion. |
| `MPU6050StartRead(MPU6050* mpu)` | Start an interrupt-driven 15-byte status-plus-sample read. Requires hardware I2C. |
| `MPU6050ResetRead(MPU6050* mpu)` | Reset hardware I2C and clear pending asynchronous flags without rerunning the sensor configuration. |
| `MPU6050TakeData(MPU6050* mpu, MPU6050Data* data, uint32_t* tick)` | Consume a completed sample if its data-ready bit is set. Optionally return its completion timestamp. |
| `MPU6050TakeError(MPU6050* mpu)` | Return and clear the pending asynchronous error flag. |
| `MPU6050OnRx(MPU6050* mpu)` | Completion callback: capture the current tick, mark data ready, and clear busy. |
| `MPU6050OnError(MPU6050* mpu)` | Error callback: latch the error, discard ready state, and clear busy. |

The async path stores one pending sample rather than a FIFO. The timestamp is captured at I2C completion, not at the sensor's physical sampling instant. BoardIRQ forwards completion/error events; Estimator controls sampling and recovery policy.

</details>

<details>
<summary><strong>3. System (System Infrastructure)</strong></summary>

Location: `Source/System/`

The System layer provides interrupt protection, timekeeping, delays, cooperative task scheduling, I2C and PWM access, buffered serial communication, Flash storage, and watchdog supervision. Peripheral initialization is generated by CubeMX; hardware bindings are supplied by the Board layer. `Watchdog` also reads the Estimator and Balance states to supervise control progress.

Unless otherwise stated, status-returning functions use `1` for success and `0` for failure. Time units are specified for each interface.

### 3.1 Delay (DWT Delays and Execution-Time Measurement)

Files: `Source/System/Delay.h` / `Source/System/Delay.c`

Uses the Cortex-M4 DWT cycle counter for blocking delays and execution-time measurements without allocating a general-purpose timer.

| Interface | Description |
| --- | --- |
| `DelayInit()` | Enable core tracing and `DWT->CYCCNT`, then reset the cycle counter. Call before using the other interfaces. |
| `DelayUs(uint32_t microseconds)` | Busy-wait for the requested microseconds, split into chunks of at most 1,000 microseconds. |
| `DelayMs(uint32_t milliseconds)` | Busy-wait in 1 ms steps. |
| `DelayGetCycleCount()` | Return the current 32-bit CPU cycle count. |
| `DelayCyclesToUs(uint32_t cycles)` | Convert a cycle count to integer microseconds using `SystemCoreClock`. |

The scheduler uses cycle differences to measure callback duration. DWT delays do not run other cooperative tasks; interrupts may extend their wall-clock duration. Cycle differences must fit within one counter wrap.

### 3.2 Scheduler (Cooperative Priority Scheduler)

Files: `Source/System/Scheduler.h` / `Source/System/Scheduler.c`

Manages up to **15 tasks** (`MAX_TASKS`) in the foreground. `TaskProcess()` selects due callbacks in this order:

```text
Estimator -> Balance -> Normal -> Background
```

These are software task priorities, separate from NVIC interrupt priorities. A running callback is not preempted by another scheduled callback. Deadlines are rechecked between callbacks, and each task slot runs at most once per `TaskProcess()` call. At most one background callback runs per call, with background selection rotated between passes. If a control task becomes due again, remaining lower-priority work is deferred to the next pass.

Missed periods are skipped while retaining the original deadline phase. `TaskStatus` records `runCount`, `missedCount`, `maxRunUs`, and `maxLateMs`.

| Interface | Description |
| --- | --- |
| `SchedulerInit()` | Clear the task table and background cursor. Ignore the request while task processing is active. |
| `TaskProcess()` | Execute eligible callbacks, advance their deadlines, and update timing statistics. Reentrant calls are ignored. |
| `TaskRegister(uint32_t period, TaskFunction function)` | Register a normal-priority callback with a period in milliseconds. |
| `TaskRegisterPriority(uint32_t period, TaskFunction function, TaskPriority priority)` | Register a callback at the specified priority. Periods must be between `1` and `INT32_MAX` ms. An already registered callback returns success without changing its settings. |
| `TaskUnregister(TaskFunction function)` | Remove a callback and clear its scheduling state and statistics. |
| `TaskSetPeriod(uint32_t period, TaskFunction function)` | Change an existing callback's period and schedule its next run relative to the current tick. |
| `TaskGetPeriod(TaskFunction function)` | Return the registered period in milliseconds, or `0` if absent. |
| `TaskGetNextTick(TaskFunction function)` | Return the scheduled next tick, or `0` if absent. |
| `TaskExists(TaskFunction function)` | Check whether the callback is registered. |
| `TaskGetCount()` | Return the number of registered callbacks. |
| `TaskGetStatus(TaskFunction function, TaskStatus* status)` | Copy the callback's execution and deadline statistics into the supplied structure. |

Registration, removal, queries, and processing are foreground operations. Long callbacks delay other tasks; this scheduler does not replace independent output protection.

### 3.3 Serial (Buffered Interrupt-Driven UART)

Files: `Source/System/Serial.h` / `Source/System/Serial.c`

Each `Serial` instance has **512-byte RX and TX ring buffers**, with one entry reserved to distinguish full from empty (**511 usable bytes per ring**). Each received byte also has a millisecond timestamp captured in the receive callback. Data transfers use HAL single-byte interrupts rather than DMA.

The module records RX overflow, UART error, and TX rejection counts. TX enqueue operations accept a complete packet or reject it without a partial enqueue. Successful enqueue does not mean physical transmission has finished.

| Interface | Description |
| --- | --- |
| `SerialInit(Serial* device)` | Preserve the assigned HAL handle, reset queues and counters, and attempt to start reception. |
| `SerialPoll(Serial* device)` | Retry inactive reception and kick queued transmission. Called by foreground maintenance and internal receive/error handling. |
| `SerialReadByte(Serial* device, uint8_t* byte)` | Consume one queued byte; return `0` if no byte is available or arguments are invalid. |
| `SerialReadTimedByte(Serial* device, uint8_t* byte, uint32_t* tick)` | Consume one byte together with its receive timestamp in milliseconds. |
| `SerialDiscardRx(Serial* device)` | Discard all currently queued RX bytes. Does not stop the UART receiver. |
| `SerialSendArray(Serial* device, const uint8_t* data, uint16_t length)` | Enqueue the entire buffer and return `length`. If space is insufficient, increment `txRejectedCount` and return `0`. |
| `SerialSendByte(Serial* device, uint8_t byte)` | Enqueue one byte and report success or failure. |
| `SerialOnRx(Serial* device)` | Queue the received byte and timestamp, count overflow if full, and restart reception. |
| `SerialOnTx(Serial* device)` | Advance the transmitted-byte tail and start the next queued byte. |
| `SerialOnError(Serial* device)` | Count a UART error, synchronize the RX active flag with HAL state, and retry RX/TX startup. |

Public TX enqueue interfaces are **main-loop only**, matching the single-producer queue design. BoardIRQ forwards UART completion and error callbacks to the corresponding instance. Packet framing, command parsing, and remote-input timeout policy belong to higher layers.

### 3.4 Timer (Millisecond Time Base)

Files: `Source/System/Timer.h` / `Source/System/Timer.c`

A lightweight wrapper around the HAL millisecond tick, used for task deadlines, timeouts, input timestamps, and state-machine timing.

| Interface | Description |
| --- | --- |
| `TimerInit()` | Reserved initialization entry; currently performs no additional setup. |
| `TimerGetTick()` | Return `HAL_GetTick()` as a `uint32_t` millisecond count. |

The counter wraps. Elapsed-time checks normally use unsigned subtraction. This time base follows HAL tick updates; it is not independent of interrupt execution.

### 3.5 Watchdog (Independent Watchdog Supervision)

Files: `Source/System/Watchdog.h` / `Source/System/Watchdog.c`

Configures the STM32 independent watchdog and registers a **100 ms** supervision task. The IWDG uses divider **32** and reload **3999**, giving a **nominal 4-second** timeout; actual timing depends on the LSI oscillator.

The watchdog is refreshed only when both Estimator and Balance task run counts have advanced. When motor output is enabled, Balance must also be Running and its last output update must be no more than **30 ms** old. A stopped or faulted controller can continue to satisfy watchdog supervision when output is disabled and both tasks remain alive.

| Interface | Description |
| --- | --- |
| `WatchdogInit()` | Register supervision, start/configure the IWDG, and perform the initial reload. Return `0` if registration or the bounded setup wait fails. |
| `WatchdogTask()` | Check task progress and output freshness; reload the IWDG only if all required conditions hold. |

`CarInit()` initializes this module after loading parameters. Once started, the IWDG is not stopped by normal mode transitions. TIM6 supplies a separate fast output guard: its 5 ms interrupt normally stops unrefreshed output after approximately 30-35 ms. TIM6 protection remains in Balance/Board and depends on interrupt execution; the IWDG provides reset supervision rather than an equivalent fast motor cutoff.

### 3.6 Critical (Interrupt-Masked Critical Sections)

File: `Source/System/Critical.h`

A header-only implementation for short atomic operations shared between the main loop and interrupt handlers. It saves `PRIMASK`, masks configurable interrupts, and uses `__DMB()` memory barriers. Nesting works when each exit restores the state saved by its matching entry.

| Interface | Description |
| --- | --- |
| `CriticalEnter()` | Save the current interrupt mask, disable configurable interrupts, and return the saved `uint32_t` mask. |
| `CriticalExit(uint32_t primask)` | Restore the supplied interrupt mask after a memory barrier. It does not unconditionally enable interrupts. |

Keep these sections short. They do not block NMI or HardFault, and they do not provide a timing guarantee for code that leaves interrupts masked.

### 3.7 PWM (Timer PWM Channel Access)

Files: `Source/System/PWM.h` / `Source/System/PWM.c`

Wraps a timer handle and one channel (`CH1` to `CH4`) with initialization and start-state tracking. CubeMX supplies the timer frequency, mode, channel routing, and GPIO configuration. This module operates on compare counts; the Motor driver converts signed duty percentages into direction and compare values.

| Interface | Description |
| --- | --- |
| `PWMInit(PWM* pwm)` | Validate the handle, channel, and ARR range (`1` to `65534`), mark the instance initialized, and clear its compare value. Reject an already started instance. |
| `PWMStart(PWM* pwm)` | Clear the compare value, start the HAL PWM channel, and update software state. An already started instance returns success. |
| `PWMStop(PWM* pwm)` | Clear the compare value before stopping the channel. An already stopped, initialized instance returns success. |
| `PWMClear(PWM* pwm)` | Temporarily disable channel output and compare preload, write CCR to zero, then restore the previous enable and preload bits. |
| `PWMSetCompare(PWM* pwm, uint32_t compare)` | Write a compare value, clamped to `[0, ARR + 1]`. Does not start the channel. |
| `PWMGetPeriod(const PWM* pwm)` | Return `ARR + 1` in timer counts, or `0` when uninitialized. |

These functions manage normal PWM operation. The register-only emergency stop is implemented separately in the Board layer and is invoked by output protection and fatal-error handlers.

### 3.8 I2CBus (Hardware and Software I2C)

Files: `Source/System/I2CBus.h` / `Source/System/I2CBus.c`

Uses one `I2CBus` structure for two implementations:

- **Hardware I2C:** `handle` points to a CubeMX-initialized HAL peripheral.
- **Software I2C:** `handle` is `NULL`; GPIO ports, pins, and `delayUs` define the bit-banged bus.

Device addresses are **7-bit addresses**; the wrapper performs the shift required by HAL. Register-addressed transfers use an 8-bit register address. Blocking hardware operations use `timeoutMs`, defaulting to **5 ms** when it is zero. Software transfers are synchronous GPIO operations and do not implement clock-stretch detection.

| Interface | Description |
| --- | --- |
| `I2CBusInit(const I2CBus* bus)` | Accept a hardware-bus configuration, or validate software pins and release SDA/SCL high. Does not generate HAL peripheral configuration. |
| `I2CBusProbe(const I2CBus* bus, uint8_t address)` | Check device acknowledgement using a hardware readiness probe or a software address transaction. |
| `I2CBusWriteByte(const I2CBus* bus, uint8_t address, uint8_t reg, uint8_t data)` | Write one byte to an 8-bit device register. |
| `I2CBusWriteArray(const I2CBus* bus, uint8_t address, uint8_t reg, const uint8_t* data, uint16_t length)` | Perform a blocking register write. |
| `I2CBusReadArray(const I2CBus* bus, uint8_t address, uint8_t reg, uint8_t* buffer, uint16_t length)` | Perform a blocking register read. Software reads use a repeated START. |
| `I2CBusReadArrayAsync(const I2CBus* bus, uint8_t address, uint8_t reg, uint8_t* buffer, uint16_t length)` | Start a hardware-only interrupt-driven register read when the bus is ready. Success means the request started, not that data is available. |
| `I2CBusIsReady(const I2CBus* bus)` | Check that a hardware HAL handle is ready and its peripheral BUSY flag is clear. Returns `0` for a software bus. |
| `I2CBusReset(const I2CBus* bus)` | Disable hardware I2C interrupts and the peripheral, reinitialize it through HAL, and check readiness. Returns `0` for a software bus. |
| `I2CBusSoftStart(const I2CBus* bus)` | Generate a START condition on a valid software-bus configuration. |
| `I2CBusSoftStop(const I2CBus* bus)` | Generate a STOP condition. |
| `I2CBusSoftSendByte(const I2CBus* bus, uint8_t value)` | Send a byte MSB first and return the received ACK state (`1` means acknowledged). |
| `I2CBusSoftReceiveByte(const I2CBus* bus, uint8_t isAckEnabled)` | Receive a byte and transmit ACK or NACK; return the received byte. |

Software-bus pins require suitable open-drain configuration and pull-ups. The low-level software primitives assume a valid configuration. Async buffers must remain valid until completion or error handling finishes; BoardIRQ routes the HAL callbacks to the owning device driver. Hardware reset is peripheral reinitialization, not a software SCL-pulse bus-recovery sequence.

### 3.9 Flash (A/B Persistent Storage)

Files: `Source/System/Flash.h` / `Source/System/Flash.c`

Stores application parameters and recorded paths in internal Flash. Each logical slot uses two independent **128 KB sectors**:

| Slot | Copy A (original location) | Copy B |
| --- | --- | --- |
| `flashSlotParams` | Sector 10: `0x080C0000` | Sector 8: `0x08080000` |
| `flashSlotPath` | Sector 11: `0x080E0000` | Sector 9: `0x080A0000` |

The Keil application region is limited to **512 KB**, starting at `0x08000000`, to exclude these storage sectors.

Writes erase and program the inactive copy while retaining the current valid record. A CRC covers record metadata and payload; readback is checked before the commit word is programmed last. Reads select the newer complete, CRC-valid record before matching the requested payload version. A damaged or incomplete newer copy can therefore fall back to the other valid copy. An initial save with no prior valid record has no previous data to recover.

Legacy single-copy records remain readable at copy A. The first upgrade writes copy B. Storage-envelope format and application payload version are separate: parameter/path interpretation and migration belong to Persister and LogicReplay.

| Interface | Description |
| --- | --- |
| `FlashWrite(FlashSlot slot, uint16_t version, const void* data, uint32_t length)` | Synchronously write, verify, and commit a nonempty payload to the alternate copy. Return success only after validating the committed record. |
| `FlashRead(FlashSlot slot, uint16_t version, void* data, uint32_t maxLength, uint32_t* outLength)` | Copy the latest valid payload if its version matches and the destination is large enough. `outLength` is optional. Empty, invalid, incompatible, or oversized records return `0`. |
| `FlashErase(FlashSlot slot)` | Logically clear a slot by committing a newer empty record. Old data may remain physically present, but is hidden by the valid clear record. |
| `FlashValid(FlashSlot slot, uint16_t version)` | Check whether the latest valid record is nonempty and matches the requested version. |
| `FlashGetStatus(FlashSlot slot)` | Return `flashEmpty`, `flashReady`, or `flashInvalid` using the same current/legacy record selection. |

| Status | Meaning |
| --- | --- |
| `flashEmpty` | The selected record is a committed clear marker, or both sectors are completely erased. |
| `flashReady` | A valid nonempty record exists. The caller must still validate its payload version, layout, and values. |
| `flashInvalid` | No valid record exists and at least one sector contains non-erased content; also returned for an invalid slot argument. |

Status queries do not erase or overwrite data. A usable fallback is reported as ready, and a valid clear marker is reported as empty. Persister and LogicReplay use the status after load failure to distinguish absent data from unusable storage and report errors through Reporter.

Erase/program operations are blocking. Callers are responsible for applying the appropriate stopped-state and busy checks. The Flash module does not manage vehicle modes, automatically save defaults, or physically destroy both historical copies when clearing a slot.

</details>

<details>
<summary><strong>4. Control (Shared Vehicle Control)</strong></summary>

Location: `Source/Control/`

Connects estimates and reusable algorithms to vehicle control. Car owns the selected mode and common operation checks; Estimator publishes sensor-derived state; Balance produces motor output; Anchor and Steering provide reusable controllers. Menu navigation is not the source of the active control mode.

### 4.1 Car (Mode Selection and Common Operations)

Files: `Source/Control/Car.h` / `Source/Control/Car.c`

Owns `CarMode` independently of the displayed menu page. OLED and serial operations use this common entry point for selection, preparation, starting, stopping, recording, and calibration. Busy checks prevent conflicting modes and configuration/storage operations. Operation results distinguish success, missing mode, busy state, missing path, and failure.

Initialization brings up Board, estimation, UI/console, control, all five mode modules, saved parameters, and finally Watchdog. Critical module initialization failures are reported before entering the fatal-error handler.

| Interface | Description |
| --- | --- |
| `CarInit()` | Initialize the vehicle's shared modules and load persistent parameters. |
| `CarGetMode()` | Return the selected mode. |
| `CarSelectMode(CarMode mode)` | Select a mode when control/activity constraints allow it; selection does not clear an existing fault. |
| `CarPrepare()` | Prepare a fresh selected mode on entry; Replay waits for explicit user action. |
| `CarCanStart()` | Check whether the selected mode can accept its next start action. |
| `CarStart()` | Dispatch start/preparation or the second route/replay start action to the selected mode. |
| `CarStop()` | Stop all mode activities, Balance, and signaling; verify stopped output state. |
| `CarRecordToggle()` | Start or finish recording in Replay mode. |
| `CarCalibrate()` | Start calibration when the vehicle is not busy. |
| `CarIsBusy()` | Check Balance state/output, all mode activity, and calibration activity. |

### 4.2 Anchor (Shared Position-Hold Controller)

Files: `Source/Control/Anchor.h` / `Source/Control/Anchor.c`

Each instance owns a position target and PID history; tuning and speed limit are shared. The current position loop is proportional only (Ki/Kd must be zero), updated at intervals of at least 40 ms. Its output is a target speed in m/s. It holds accumulated wheel position, without an absolute world-position reference.

| Interface | Description |
| --- | --- |
| `AnchorInit(Anchor* anchor)` | Initialize an instance using shared tuning. |
| `AnchorCapture(Anchor* anchor, float position, uint32_t now)` | Capture the target position and reset controller history/time. |
| `AnchorUpdate(Anchor* anchor, float position, uint32_t now)` | Update target speed from position error when the position-loop period has elapsed. |
| `AnchorGetGains(PIDGains* gains)` | Read shared Kp with zero Ki/Kd. |
| `AnchorSetGains(float kp, float ki, float kd)` | Apply shared position Kp; reject nonzero Ki/Kd. |
| `AnchorGetSpeedLimit()` | Read the shared hold-speed limit. |
| `AnchorSetSpeedLimit(float limit)` | Set the shared limit within 0.05 to 0.40 m/s. |

### 4.3 Balance (Cascaded Balance Control and Output Protection)

Speed Feed Forward adds `gain × targetSpeed` to pitch PID duty before limiting. The gain defaults to zero and is expressed in duty percentage points per m/s.

Files: `Source/Control/Balance.h` / `Source/Control/Balance.c`

Runs the pitch PD loop every 5 ms and the speed PI loop every 10 ms. The speed controller supplies target pitch around the configured mechanical midpoint, and pitch control supplies common motor duty. Separate first-order filters smooth speed and pitch-rate feedback. Requested speed changes follow acceleration/deceleration limits. Steering duty is limited to the remaining output headroom before left/right mixing.

States are Stopped, Waiting, Running, and Fault. Starting waits for valid, calibrated, fresh estimates and a near-upright pose. Configuration, tilt, input age, timing, and motor failures stop output and report diagnostics. TIM6 calls a separate interrupt-side freshness guard; Watchdog provides independent reset supervision. These protections have different timing and execution dependencies.

| Interface | Description |
| --- | --- |
| `BalanceGetFilterConfig()` | Return speed and pitch-rate low-pass time constants. |
| `BalanceSetFilterConfig(const BalanceFilterConfig* config)` | Apply validated time constants while preserving the current filter outputs. |
| `BalanceInit()` | Initialize control state, filters/PIDs, and the high-priority 5 ms task. |
| `BalanceStart()` | Request the waiting/start sequence after configuration and state checks. |
| `BalanceStop()` | Stop control, disable motor output, and clear normal control history. |
| `BalanceCoast()` | Request the supported output-disabled coasting state used for manual recording. |
| `BalanceSetSpeed(float speed)` | Set the finite bounded requested speed in m/s. |
| `BalanceSetSteering(float duty)` | Set requested differential steering duty in percent. |
| `BalanceUpdate(const BalanceInput* input, float dt)` | Update controller calculations from explicit input and elapsed seconds; hardware output is applied by BalanceTask. |
| `BalanceSetGains(BalanceLoop loop, float kp, float ki, float kd)` | Set speed PI or pitch PD gains; unsupported derivative/integral terms are rejected. |
| `BalanceTask()` | Consume Estimator data, enforce safety checks, run control, and apply motor duty. |
| `BalanceSafetyTick()` | Run the TIM6 interrupt-side output freshness check and latch an emergency stop if overdue. |
| `BalanceGetConfigError()` | Return a configuration-error message, or NULL when the required tuning is usable. |
| `BalanceGet()` | Return shared controller state, commands, outputs, and timing diagnostics. |
| `BalanceGetGains(BalanceLoop loop, PIDGains* gains)` | Read the requested loop's gains. |
| `BalanceGetMidPitchDeg(float* degrees)` | Read the mechanical midpoint in degrees. |
| `BalanceSetMidPitchDeg(float degrees)` | Set a finite mechanical midpoint within the supported range. |

### 4.4 Estimator (Sensor Acquisition and Shared Estimates)

Files: `Source/Control/Estimator.h` / `Source/Control/Estimator.c`

Runs at Estimator priority every 5 ms, consuming asynchronous IMU samples and sampling wheel odometry every 10 ms. It publishes an `EstimatorData` copy containing attitude, odometry, sample time, and fault state. The IMU transaction timeout is 15 ms. Failed reads are reset, with repeated failures stopping acquisition until recovery.

Default wheel diameters are 0.048 m and track is 0.150 m. Configurable geometry uses independent left/right scales. A scale change applies to the next encoder update while preserving accumulated position. Module readiness is separate from valid calibrated sensor data.

| Interface | Description |
| --- | --- |
| `EstimatorInit()` | Initialize attitude/odometry and register acquisition. |
| `EstimatorGetConfig()` | Return current wheel geometry and encoder ratios. |
| `EstimatorSetConfig(const OdometryConfig* next)` | Validate and apply wheel geometry and encoder ratios without resetting accumulated odometry. |
| `EstimatorRecover()` | Recover the MPU6050 and restart attitude calibration while Balance is stopped and output disabled. |
| `EstimatorCheckReady()` | Return whether the Estimator module initialized; does not imply a valid current estimate. |
| `EstimatorResetOdometry()` | Clear accumulated odometry and restart its sampling interval. |
| `EstimatorResetYaw()` | Zero the shared relative-yaw reference. |
| `EstimatorTask()` | Advance sensor acquisition, odometry, attitude processing, and fault reporting. |
| `EstimatorGet()` | Return the shared estimate snapshot. |

### 4.5 Steering (Yaw and Yaw-Rate Control)

Files: `Source/Control/Steering.h` / `Source/Control/Steering.c`

Supports Off, Yaw Hold, and Yaw Rate modes. Yaw hold wraps heading error and converts it into a target rate. Heading hold and autonomous turns limit the target to 5 rad/s. Remote mode uses the configured Max Turn value. The rate controller uses shared Kp, Ki, Kd, and Yaw Rate Feed Forward gains and limits differential duty to 30% (integral capped at 12%). Its derivative uses filtered measured yaw acceleration, and each instance owns its controller history and targets. Default yaw Kp is 2.5, and default yaw rate gains are 4.0, 0.0, 0.0, and 0.0.

| Interface | Description |
| --- | --- |
| `SteeringInit(Steering* steering)` | Initialize both controller stages and clear mode/history. |
| `SteeringReset(Steering* steering)` | Clear targets, output, and controller histories; select Off. |
| `SteeringSetOff(Steering* steering)` | Disable steering correction for an initialized instance. |
| `SteeringSetYawTarget(Steering* steering, float targetYaw)` | Select heading hold and set a target in radians. |
| `SteeringSetYawRateTarget(Steering* steering, float targetYawRate)` | Select angular-rate control and clamp the target rate. |
| `SteeringSetYawRateCommand()` / `SteeringSetYawRateBrake()` | Apply a remote turn command or brake residual rotation. |
| `SteeringGetSharedRateGains()` / `SteeringSetSharedRateGains()` | Read or update the shared yaw-rate PID gains. |
| `SteeringGetSharedYawKp(float* value)` | Read the shared heading gain. |
| `SteeringSetSharedYawKp(float value)` | Validate/apply the shared heading gain. |
| `SteeringGetSharedRateKp(float* value)` | Read the shared rate gain. |
| `SteeringSetSharedRateKp(float value)` | Validate/apply the shared rate gain. |
| `SteeringUpdate(Steering* steering, const SteeringInput* input, float dt)` | Calculate steering duty from yaw/rate feedback and elapsed seconds. |
| `SteeringWrapAngle(float angle)` | Wrap an angle to [-pi, pi). |

</details>

<details>
<summary><strong>5. Menu (Menu Framework)</strong></summary>

Location: `Source/Menu/`

Provides navigation, page configuration, drawing, and animation. MenuCore consumes keys and dispatches page callbacks; MenuConfig maps page IDs to configurations; MenuView draws into the OLED framebuffer. Page supplies concrete content and user actions. Menu animation and display transfers remain cooperative background work.

### 5.1 MenuCore (Navigation and Interaction)

Files: `Source/Menu/MenuCore.h` / `Source/Menu/MenuCore.c`

Runs a 20 ms background task for keys, selection/edit state, navigation history, page transitions, notices, and popups. New Reporter sequences automatically display their reason/action popup. Mode operations are forwarded by Page through Car; the current menu page is only UI state. Popup text pointers must remain valid while displayed.

| Interface | Description |
| --- | --- |
| `MenuInit()` | Initialize menu state, bind the display view, and register processing. |
| `MenuTask()` | Process keys, page callbacks, navigation, animation, and Reporter notifications. |
| `MenuGetPage()` | Return the displayed page ID. |
| `MenuGetModePage()` | Return the mode page represented by navigation history for UI context; this does not define Car's selected mode. |
| `MenuSwitchPage(MenuPage nextPage)` | Request a guarded page transition. |
| `MenuRequestRedraw()` | Mark the current page for a full redraw. |
| `MenuNotify(const char* text)` | Set a brief menu notice; NULL clears its text. |
| `MenuPopup(const char* line1, const char* line2, uint32_t displayTime)` | Display a two-line popup for a duration; zero duration has no automatic expiry. NULL line1 closes it. |

### 5.2 MenuConfig (Page Registry)

Files: `Source/Menu/MenuConfig.h` / `Source/Menu/MenuConfig.c`

Defines MenuItem, MenuParameter, and MenuPageConfig. A page can supply list items, parameter read/write callbacks, status content, entry/update hooks, exit checks, and back actions. A central indexed table binds every supported MenuPage to its Page-layer configuration.

| Interface | Description |
| --- | --- |
| `MenuConfigGet(MenuPage page)` | Return the configuration for a valid page ID, or NULL if unavailable. |

### 5.3 MenuView (OLED Menu Rendering)

Files: `Source/Menu/MenuView.h` / `Source/Menu/MenuView.c`

Draws titles, subtitles, list selection, parameter/status text, button hints, and popups through OLED. Captured framebuffers provide horizontal transitions. Lists support up to five visible entries; status data supplies six content lines and four key labels. View operations change the framebuffer; the Device refresh task sends it to the display.

| Interface | Description |
| --- | --- |
| `MenuViewInit(const OLED* display)` | Bind the OLED and initialize view state. |
| `MenuViewResume()` | Reset blink/subtitle state after a transition or popup. |
| `MenuViewCaptureSource()` | Capture the current framebuffer as a transition source. |
| `MenuViewCaptureTarget()` | Capture the current framebuffer as a transition target. |
| `MenuViewSlide(int16_t offset)` | Compose captured source/target content using a horizontal pixel offset. |
| `MenuShowTitle(const char* title, uint32_t blinkTime, uint8_t isFullRedraw)` | Draw a title with redraw/blink behavior. |
| `MenuShowSubtitle(const char* text, uint32_t blinkTime)` | Draw or hide the centered subtitle according to its blink state. |
| `MenuShowSign(uint8_t line, uint8_t column, uint32_t blinkTime)` | Draw the selection marker at a text position. |
| `MenuShowList(const char* const* items, uint8_t count, uint8_t index, uint8_t isFullRedraw)` | Draw up to five entries with animated selection highlighting. |
| `MenuShowButtonConfig(const char* label1, const char* label2, const char* label3, const char* label4)` | Draw the four two-character key hints. |
| `MenuShowPopup(const char* line1, const char* line2)` | Draw the bordered two-line popup. |
| `MenuFormatValue(char* text, const char* label, float value, uint8_t isValid)` | Format a label/value into a buffer of at least 22 bytes; invalid values show a placeholder. |
| `MenuShowStatus(const MenuStatusData* data, uint8_t isFullRedraw)` | Draw title, six status lines, and button hints. |

### 5.4 MenuAnim (Blink and Slide State)

Files: `Source/Menu/MenuAnim.h` / `Source/Menu/MenuAnim.c`

Small time-based animation helpers with caller-owned state. Blink updates account for elapsed periods; slides interpolate integer positions with easing. These helpers neither draw nor register tasks. Time values use milliseconds.

| Interface | Description |
| --- | --- |
| `MenuBlinkReset(MenuBlink* blink, uint32_t now)` | Show the blinking element and reset its time baseline. |
| `MenuBlinkUpdate(MenuBlink* blink, uint32_t now, uint32_t blinkTime)` | Advance blink phase and return current visibility; zero duration keeps it visible. |
| `MenuSlideStart(MenuSlide* slide, int16_t start, int16_t target, uint32_t now, uint32_t slideTime)` | Start a slide between integer positions, or jump immediately when duration is zero. |
| `MenuSlideUpdate(MenuSlide* slide, uint32_t now)` | Advance the slide and return whether its position changed. |

</details>

<details>
<summary><strong>6. Algorithm (Estimation and Reusable Algorithms)</strong></summary>

Location: `Source/Algorithm/`

Contains numerical algorithms and their state structures. Most modules are independent of hardware; Attitude coordinates the shared attitude estimate, while Tracker accepts the Device layer's greyscale data structure. Unless stated otherwise, lengths use meters, angles use radians, angular rates use rad/s, and update intervals (`dt`) use seconds. Status-returning functions use `1` for success and `0` for failure.

### 6.1 PID (Limited PID Controller)

Files: `Source/Algorithm/PID.h` / `Source/Algorithm/PID.c`

Computes `Kp * error + integral - Kd * feedbackRate`. The caller supplies the measured feedback rate; the module does not differentiate successive errors. Integral/output limits and saturation-aware integral adjustment constrain accumulation. Gains may be signed; physical feedback direction must be verified on the vehicle.

| Interface | Description |
| --- | --- |
| `PIDInit(PID* pid)` | Validate gains/limits, clear history, and enable integration. |
| `PIDReset(PID* pid)` | Clear integral and output while retaining configuration. |
| `PIDSetIntegralEnabled(PID* pid, uint8_t isEnabled)` | Enable or freeze integral accumulation. |
| `PIDSetGains(PID* pid, float kp, float ki, float kd)` | Apply finite gains; zero Ki also clears the integral. |
| `PIDGetGains(const PID* pid, PIDGains* gains)` | Copy the current gain triplet. |
| `PIDSetLimits(PID* pid, float outputLimit, float integralLimit)` | Apply output/integral limits and clamp existing state. |
| `PIDUpdate(PID* pid, float error, float feedbackRate, float dt)` | Calculate the next output using error, feedback rate, and elapsed seconds. |

### 6.2 Attitude (Calibrated Attitude Estimation)

Files: `Source/Algorithm/Attitude.h` / `Source/Algorithm/Attitude.c`

Maps IMU axes, learns gyro bias from 200 stable calibration samples, and estimates roll, pitch, and relative yaw. Adaptive complementary filters supply roll and the default pitch output. Pitch Source can switch to a valid Kalman or Mahony estimate during balancing, with a gradual transition in pitch feedback. Acceleration magnitude determines reference confidence: the default correction weight is full within 2% of gravity and falls to zero at 10% error. The complementary, Kalman and six-axis Mahony estimates are available for comparison.

Default tuning is complementary tau 0.5 s; Kalman Q-angle `1e-5`, Q-bias `1e-7`, R-angle `1e-3`; Mahony Kp 2.0 and Ki 0.05. A sample gap above 30 ms invalidates filter history. Six-axis sensing provides no absolute heading reference, so yaw drift remains possible.

| Interface | Description |
| --- | --- |
| `AttitudeGetFilterConfig()` | Return current complementary, Kalman, Mahony, and reference-confidence settings. |
| `AttitudeValidateFilterConfig(const AttitudeFilterConfig* config)` | Validate finite values, allowed ranges, and the full-error/max-error relationship. |
| `AttitudeSetFilterConfig(const AttitudeFilterConfig* config)` | Apply validated filter settings while preserving estimate history. |
| `AttitudeInit()` | Initialize attitude processing and begin calibration. |
| `AttitudeCalibrate()` | Clear estimates, filter histories, and gyro-bias learning state. |
| `AttitudeResetYaw()` | Zero relative yaw and reset the Mahony yaw reference when initialized. |
| `AttitudeUpdate(const AttitudeInput* input, uint32_t now)` | Process one IMU sample using its millisecond timestamp; return success when a valid main estimate is produced. |
| `AttitudeGet()` | Return the shared attitude data and calibration/validity flags. |

### 6.3 Odometry (Differential-Wheel Motion)

Files: `Source/Algorithm/Odometry.h` / `Source/Algorithm/Odometry.c`

Converts left/right encoder increments into wheel speeds, mean speed, signed interval travel, accumulated forward/backward position, and differential-wheel yaw change/rate. Configure each wheel diameter and counts per revolution independently, plus wheel track. `data.distance` is the current interval's signed displacement; `data.position` is its running sum. This module does not filter speed or estimate absolute X/Y.

| Interface | Description |
| --- | --- |
| `OdometryInit(Odometry* odometry, const OdometryConfig* config)` | Validate geometry, calculate distance per count, and clear output data. |
| `OdometryReset(Odometry* odometry)` | Clear accumulated motion and output validity while retaining geometry. |
| `OdometryUpdate(Odometry* odometry, int32_t leftDelta, int32_t rightDelta, float dt)` | Convert signed wheel deltas and elapsed seconds into one motion update. |

### 6.4 Navigator (Local Planar Dead Reckoning)

Files: `Source/Algorithm/Navigator.h` / `Source/Algorithm/Navigator.c`

Builds a local X/Y pose from signed accumulated odometry position and continuous world yaw. Reset defines the local origin and heading; updates integrate travel using the midpoint heading. `pose.distance` accumulates absolute travel. External landmark corrections can blend X/Y toward known coordinates. This is dead reckoning and cannot identify the vehicle's physical starting location.

| Interface | Description |
| --- | --- |
| `NavigatorReset(Navigator* nav, float odoPosition, float worldYaw)` | Set the local origin and capture odometry/world-yaw baselines. |
| `NavigatorUpdate(Navigator* nav, float odoPosition, float worldYaw)` | Integrate the next position/yaw sample into the local pose. |
| `NavigatorCorrect(Navigator* nav, float refX, float refY, float alpha)` | Blend local X/Y toward a supplied reference with alpha in (0, 1]. |
| `NavigatorDistanceTo(const Navigator* nav, float targetX, float targetY)` | Return planar distance to a local target; invalid inputs return zero, so check pose validity. |
| `NavigatorHeadingTo(const Navigator* nav, float targetX, float targetY)` | Return world heading toward a local target, including the captured yaw baseline. |

### 6.5 Recorder (Path Sampling and Following)

Files: `Source/Algorithm/Recorder.h` / `Source/Algorithm/Recorder.c`

Stores up to 512 local path points, with a warning threshold at 90% capacity. The default spatial sampling step is 0.03 m. Points contain X/Y, heading, and cumulative path distance; equal-distance consecutive points represent a turn at the same location. Stationary pauses do not consume regularly timed samples.

Following uses a forward cursor, a bounded nearest-point search, and a lookahead target, stopping the search before a recorded turn. Output includes remaining distance, nearest-point error, upcoming-stop distance, and turn/goal flags. LogicReplay supplies legality checks, motion control, capacity handling, and Flash persistence; the Recorder does not reproduce the original pushing speed or pause duration.

| Interface | Description |
| --- | --- |
| `RecorderInit(Recorder* recorder, float stepDistance)` | Initialize the point buffer with the requested step distance; zero selects the default. |
| `RecorderClear(Recorder* recorder)` | Clear points, capacity state, turn state, and follow cursor. |
| `RecorderAppend(Recorder* recorder, const NavigatorPose* pose, uint8_t isStopped)` | Append a spatial sample or supported stopped-turn sample when needed. |
| `RecorderFinish(Recorder* recorder, const NavigatorPose* pose, uint8_t isStopped)` | Finish recording and retain the final position/heading when required. |
| `RecorderResetFollow(Recorder* recorder)` | Rewind the follow cursor without deleting recorded points. |
| `RecorderFollow(Recorder* recorder, const NavigatorPose* pose, float lookahead, float goalRadius, RecorderOutput* out)` | Calculate a lookahead/turn target and progress information for a valid local pose. |

### 6.6 Tracker (Greyscale Line Position and Correction)

Files: `Source/Algorithm/Tracker.h` / `Source/Algorithm/Tracker.c`

Calculates normalized line position, confidence, active-channel count, and line-lost state from eight greyscale channels. Uses analog contrast/threshold processing with optional digital fallback, then a three-point median for position. Each instance owns detection/filter history; line correction Kp/Kd are shared. Default shared correction gains are 2.2 and 0.15.

| Interface | Description |
| --- | --- |
| `TrackerInit(Tracker* track, const TrackerConfig* config)` | Initialize detection configuration and history. |
| `TrackerReset(Tracker* track)` | Clear detection and median-filter history. |
| `TrackerUpdate(Tracker* track, const GreyscaleData* input)` | Process one greyscale frame into line-position/detection data. |
| `TrackerGetCorrectionGain(TrackerCorrectionGain id, float* value)` | Read a shared line-correction gain. |
| `TrackerSetCorrectionGain(TrackerCorrectionGain id, float value)` | Validate and apply a shared line-correction gain. |
| `TrackerUpdateCorrection(Tracker* tracker, const GreyscaleData* grey, uint32_t* lastLineTickMs)` | Update tracking and calculate line correction, updating the last-detected-line timestamp. |

### 6.7 (Filter)Complementary (Adaptive Complementary Angle Filter)

Files: `Source/Algorithm/FComplementary.h` / `Source/Algorithm/FComplementary.c`

Integrates an angular rate, then applies a wrapped reference-angle correction weighted by `referenceWeight` in `[0, 1]`. The reference correction factor is `referenceWeight * dt / (tau + dt)`. A zero weight selects prediction only. The caller computes confidence; Attitude derives it from acceleration magnitude. Output is stored in `angle`.

| Interface | Description |
| --- | --- |
| `FComplementaryInit(FComplementary* filter, float tau, float initialAngle)` | Validate tau and seed the wrapped angle. |
| `FComplementaryReset(FComplementary* filter, float initialAngle)` | Replace the angle of an initialized filter. |
| `FComplementaryUpdate(FComplementary* filter, float referenceAngle, float angleRate, float dt, float referenceWeight)` | Predict and correct one angle sample using radians, rad/s, seconds, and caller-supplied reference confidence. |

### 6.8 (Filter)Kalman (Angle and Gyro-Bias Kalman Filter)

Files: `Source/Algorithm/FKalman.h` / `Source/Algorithm/FKalman.c`

A two-state filter estimating angle and residual gyro-rate bias with a 2 x 2 covariance matrix. Configure `qAngle`, `qBias`, and `rAngle` before initialization. Their units are rad²/s, (rad/s)²/s, and rad² respectively. Output is `angle`; the main attitude path currently uses complementary filtering.

| Interface | Description |
| --- | --- |
| `FKalmanInit(FKalman* filter, float initialAngle)` | Initialize angle, zero bias, and covariance using the configured noise values. |
| `FKalmanReset(FKalman* filter, float initialAngle)` | Reinitialize the filter at the supplied angle. |
| `FKalmanUpdate(FKalman* filter, float referenceAngle, float angleRate, float dt, uint8_t useReference)` | Predict from gyro rate and optionally correct from a reference angle. A failed update preserves the previous state. |

### 6.9 (Filter)LowPass (First-Order Low-Pass Filter)

Files: `Source/Algorithm/FLowPass.h` / `Source/Algorithm/FLowPass.c`

Smooths a scalar with `alpha = dt / (tau + dt)` and `value += alpha * (input - value)`. Tau uses seconds; output keeps the input's unit. Balance uses separate instances for wheel speed and the pitch-rate signal used by the pitch D term. This filter smooths one measurement; it does not fuse an angle with an angular rate.

| Interface | Description |
| --- | --- |
| `FLowPassInit(FLowPass* filter, float tau, float initialValue)` | Set a positive time constant and initial value. |
| `FLowPassReset(FLowPass* filter, float initialValue)` | Seed the value of an initialized filter. |
| `FLowPassUpdate(FLowPass* filter, float input, float dt)` | Smooth one scalar sample and store the result in value. |

### 6.10 (Filter)Mahony (Six-Axis Quaternion Attitude Filter)

Files: `Source/Algorithm/FMahony.h` / `Source/Algorithm/FMahony.c`

Integrates body-axis gyro rates into a normalized body-to-world quaternion and corrects gravity-direction error with proportional/integral feedback. Configure Kp and Ki before initialization. Outputs are quaternion `[w, x, y, z]` and Euler angles in radians. Acceleration must use a consistent unit with +Z at rest in the level pose. Reference confidence scales gravity feedback; without a magnetometer, yaw has no absolute reference.

| Interface | Description |
| --- | --- |
| `FMahonyInit(FMahony* filter, float roll, float pitch, float yaw)` | Seed orientation from roll, pitch, and yaw and clear integral correction. |
| `FMahonyReset(FMahony* filter, float roll, float pitch, float yaw)` | Reinitialize orientation and correction history. |
| `FMahonyUpdate(FMahony* filter, const FMahonyInput* input, float dt, float referenceWeight)` | Update orientation using gyro, acceleration, elapsed seconds, and reference weight. Failure preserves the previous state. |

### 6.11 (Filter)Median (Three-Sample Median Filter)

Files: `Source/Algorithm/FMedian.h` / `Source/Algorithm/FMedian.c`

Maintains a fixed three-sample scalar window and returns its middle value in `value`. Initialization fills the entire window with the initial value. Tracker uses it to suppress isolated line-position spikes.

| Interface | Description |
| --- | --- |
| `FMedianInit(FMedian* filter, float initialValue)` | Initialize and seed all three samples. |
| `FMedianReset(FMedian* filter, float initialValue)` | Reseed an initialized window. |
| `FMedianUpdate(FMedian* filter, float input)` | Insert one sample and calculate the three-point median. |

</details>

<details>
<summary><strong>7. Logic (Five Operating Modes)</strong></summary>

Location: `Source/Logic/`

Implements the five task state machines using shared Control modules. Each mode owns its task progress and relevant navigation/tracking history. Car coordinates user operations. Track dimensions are shared; detection margins, task time limits, and transition rules stay with the mode that uses them.

### 7.1 TrackCalculator (Shared Course Geometry)

File: `Source/Logic/TrackCalculator.h`

Defines the 1.00 m straights, 0.40 m semicircle radius and 0.80 m course width. `TrackDiagonalCalculate()` builds a C2 quintic diagonal trajectory with 2.5 cm inward bias for Mode III. `TrackDiagonalProject()` projects the current vehicle pose onto the curve and returns position, tangent heading, and lookahead curvature.

### 7.2 Motion (Shared Mode Helpers)

File: `Source/Logic/Motion.h`

Shared helpers capture position and heading, command speed and steering, and hold the vehicle after settling. Modes II and III use `MotionParkApproach()`, `MotionParkDecel()`, `MotionParkSteering()` and `MotionParkIsSettled()` for the final approach and stop. Each mode owns its parking and settling state.

| Interface | Description |
| --- | --- |
| `MotionApproachSpeed(float speed, float remaining, float margin, float approachSpeed)` | Interpolate toward approach speed inside the remaining-distance braking margin. |
| `MotionIsSettled(MotionSettle* settle, float speedMps, float limitMps, uint32_t nowMs, uint32_t durationMs)` | Require speed to stay below the supplied threshold for the requested duration. |
| `MotionCapturePosition(Anchor* anchor, float positionM, uint32_t nowMs, uint8_t* isPositionSet)` | Capture an Anchor target and mark position hold as established. |
| `MotionStopOnFault(TaskFunction task)` | Stop Balance unless already faulted, stop signaling, and unregister the supplied task. |
| `MotionCommand(float speedMps, float dutyPercent, float* targetSpeed, float* steeringDuty)` | Set Balance speed/steering and publish accepted command values. |
| `MotionHold(Anchor* anchor, float positionM, uint32_t nowMs, float* targetSpeed, float* steeringDuty)` | Update Anchor and submit its speed output with zero steering. |

### 7.3 LogicHold (Mode I: Balance and Position Hold)

Files: `Source/Logic/LogicHold.h` / `Source/Logic/LogicHold.c`

After balancing starts, Mode I captures wheel position for the return controller. Once speed has settled it captures heading and uses `MotionHoldPose()` to hold both. The position reference measures travel along the wheels' path and cannot recover an arbitrary world X/Y location after rotation.

| Interface | Description |
| --- | --- |
| `LogicHoldInit()` | Initialize hold state and its Anchor instance. |
| `LogicHoldStart()` | Begin a reporting round, start Balance, and register hold processing. |
| `LogicHoldStop()` | End hold activity and stop its control task/output. |
| `LogicHoldTask()` | Capture the hold target and update position-to-speed control. |
| `LogicHoldGetState()` | Return the current Balance state. |
| `LogicHoldGet()` | Return hold activity, target position, and target speed. |
| `LogicHoldSetGains(float kp, float ki, float kd)` | Apply shared position-loop tuning through Anchor. |
| `LogicHoldGetGains(PIDGains* gains)` | Read shared position-loop tuning. |
| `LogicHoldGetSpeedLimit()` | Read the shared hold-speed limit. |
| `LogicHoldSetSpeedLimit(float limit)` | Set the shared hold-speed limit. |

### 7.4 LogicLoop1 (Mode II: Single Track Loop)

Files: `Source/Logic/LogicLoop1.h` / `Source/Logic/LogicLoop1.c`

Runs a 10 ms state machine through A -> B -> C -> D -> A. Preparation establishes balancing/position hold; a subsequent start begins the route. Straights use heading control, arcs use rate/line correction, and waypoint signaling accompanies confirmed segment transitions. Distance, yaw, line detections, and data freshness constrain transitions.

The task has a 30 s limit. It slows near the final approach and confirms settling/goal error before reporting successful completion and holding position. Timeout handling requests stopping and preserves the timeout cause; it does not guarantee a successful finish. Default straight/arc speeds are 0.28/0.20 m/s.

| Interface | Description |
| --- | --- |
| `LogicLoop1GetTuning(LogicLoop1Tuning id, float* value)` | Read the requested shared steering/line-correction tuning value. |
| `LogicLoop1SetTuning(LogicLoop1Tuning id, float value)` | Apply the requested shared steering/line-correction tuning value. |
| `LogicLoop1GetRoute()` | Return straight speed, arc speed, and brake margin. |
| `LogicLoop1SetRoute(const LogicLoop1Route* route)` | Validate/apply route settings. |
| `LogicLoop1Init()` | Initialize state, tracking, steering, and hold controllers. |
| `LogicLoop1Arm()` | Prepare the mode to balance and wait at the starting point. |
| `LogicLoop1Start()` | Prepare if needed, or begin the route from an allowed ready state. |
| `LogicLoop1GetGains(PIDGains* gains)` | Read shared position-hold gains. |
| `LogicLoop1SetGains(float kp, float ki, float kd)` | Set shared position-hold gains. |
| `LogicLoop1Stop()` | End mode activity and stop motion/signaling. |
| `LogicLoop1Task()` | Advance route transitions, stopping, goal checks, holding, and fault handling. |
| `LogicLoop1GetState()` | Return the current task state. |
| `LogicLoop1Get()` | Return route progress, sensor/goal status, and task error. |

### 7.5 LogicLoop2 (Mode III: Figure Eight)

Files: `Source/Logic/LogicLoop2.h` / `Source/Logic/LogicLoop2.c`

Mode III runs every 5 ms (200 Hz) through A → C → B → D → A. It starts with the measured heading as the navigation reference. Wheel travel and relative yaw update the estimated pose. AC and BD follow the C2 quintic diagonal using Stanley lateral tracking, analytical curvature feedforward, and a corner-braking speed envelope into C/D. CB and DA use actual-speed arc curvature feedforward and 100 Hz greyscale feedback. Confirmed arc transitions compensate for the 7 cm forward sensor offset and fuse pose and yaw; a deterministic inward sweep recovers missed entries.

The time budget is 35 seconds times the selected lap count (1–4, default 4). The final DA segment approaches the stop at A. The controller checks settling and goal error before reporting completion.

| Route setting | Firmware default | Effect |
| --- | --- | --- |
| Straight / arc speed | 0.28 / 0.20 m/s | Speed targets for diagonals and semicircles (up to 1.20 m/s). |
| Accel / Corner Decel | 0.80 / 1.20 m/s² | Running acceleration ramp and pre-corner braking deceleration. |
| Goal Decel | 0.35 m/s² | Deceleration used for final parking. Modes II and III store separate values. |
| Turn Lead | 0.15 m | Lookahead curvature/exit blend distance. Zero disables the extra blend. |

| Interface | Description |
| --- | --- |
| `LogicLoop2Init()` | Initialize route state and its navigation/control helpers. |
| `LogicLoop2Arm()` | Prepare balancing and wait for route start. |
| `LogicLoop2Start()` | Prepare if needed, or begin alignment and the configured laps. |
| `LogicLoop2Stop()` | End mode activity and stop motion/signaling. |
| `LogicLoop2Task()` | Advance alignment, diagonal/arc segments, lap counting, and final holding/fault handling. |
| `LogicLoop2GetState()` | Return the current task state. |
| `LogicLoop2Get()` | Return pose, lap/segment progress, detection flags, and error state. |
| `LogicLoop2GetRoute()` | Read route speeds, brake margin, and lap count. |
| `LogicLoop2SetRoute(const LogicLoop2Route* route)` | Validate/apply route settings. |

### 7.6 LogicReplay (Mode IV: Recording, Storage, and Replay)

Files: `Source/Logic/LogicReplay.h` / `Source/Logic/LogicReplay.c`

Coordinates a 10 ms recording/replay task, Navigator, Recorder, Steering, and Anchor. Recording uses supported manual forward motion, pauses, and stopped turns. Reverse travel beyond tolerance, excessive tilt, stale/invalid samples, invalid point gaps, and unsupported path changes invalidate the recording. Capacity is explicit: valid, incomplete, and capacity-ended paths are distinct states, and a truncated path is not silently accepted as complete.

Paths can be saved/cleared through the A/B Flash slot. Current payload version is 3, with compatible legacy loading and validation. Replay requires manual placement at the recorded origin and heading. Its two-step start establishes balance/Ready before starting travel; it does not automatically localize the vehicle. Lookahead following slows for upcoming stops, handles recorded turns, checks path/goal error, and holds at the destination. Defaults are 0.24 m/s, 0.18 m lookahead, and 0.25 m brake margin.

| Interface | Description |
| --- | --- |
| `LogicReplayInit()` | Initialize replay helpers and attempt to load/validate a saved path. |
| `LogicReplayRecordToggle()` | Start supported manual recording or finish and validate the current recording. |
| `LogicReplayArm()` | Prepare balancing and the ready state for an existing valid path. |
| `LogicReplayStart()` | Prepare if needed, or begin replay after the ready/start confirmation. |
| `LogicReplayStop()` | Stop replay/recording activity and motion/signaling. |
| `LogicReplaySavePath()` | Save a complete valid path when activity checks permit it. |
| `LogicReplayClearPath()` | Clear stored/RAM path state when permitted, reporting storage failure. |
| `LogicReplayTask()` | Advance recording, validation, following, turning, stopping, and holding. |
| `LogicReplayGetState()` | Return the current replay state. |
| `LogicReplayGet()` | Return path validity/capacity, saved status, point count, pose, and progress. |
| `LogicReplayGetConfig()` | Read speed, lookahead, and braking settings. |
| `LogicReplaySetConfig(const LogicReplayConfig* config)` | Validate/apply replay settings. |

### 7.7 LogicRemote (Mode V: Remote Drive and Balance)

Files: `Source/Logic/LogicRemote.h` / `Source/Logic/LogicRemote.c`

Runs every 10 ms, accepting normalized throttle/turn commands from the web serial interface and Bluetooth. Commands retain reception timestamps so delayed queue processing does not make old input appear fresh. It scales commands into target speed/yaw rate, signals horn requests, and requests zero speed on neutral input or timeout. Steering can briefly brake residual rotation.

Defaults are 0.30 m/s maximum speed, 2.0 rad/s maximum turn rate, and a 0.50 s timeout; the minimum configurable timeout is 0.20 s. The Remote menu and Console Editor also expose Accel and Decel for the Mode V speed ramp. Both accept 0.05–2.0 m/s² and default to 0.8 and 1.2 m/s² respectively. Connection indication and input arbitration belong here.

| Interface | Description |
| --- | --- |
| `LogicRemoteInit()` | Initialize remote configuration/state and controller instances. |
| `LogicRemoteStart()` | Begin remote activity and Balance startup. |
| `LogicRemoteStop()` | Stop remote activity and clear motion input. |
| `LogicRemoteSetInput(float throttle, float turn, uint8_t isHorn)` | Supply web throttle/turn/horn input with the current timestamp. |
| `LogicRemoteSetTimedInput(float throttle, float turn, uint8_t isHorn, uint32_t tick)` | Supply web input with its original reception timestamp. |
| `LogicRemoteResetInput(LogicRemoteSource source)` | Discard input state for the specified remote source. |
| `LogicRemoteTask()` | Select usable input, update steering/speed, and request zero speed and steering after driving. |
| `LogicRemoteGetState()` | Return the current remote state. |
| `LogicRemoteGet()` | Return link and input information and current motion targets. |
| `LogicRemoteGetConfig()` | Read speed, turn-rate, timeout, and ramp limits. |
| `LogicRemoteSetConfig(const LogicRemoteConfig* config)` | Validate/apply remote limits. |

</details>

<details>
<summary><strong>8. Page (OLED Pages and Actions)</strong></summary>

Location: `Source/Page/`

Defines the concrete pages registered by MenuConfig. Most modules export const MenuPageConfig objects and keep callbacks private. PageMotion provides common Car actions and result messages. Status menus across all five modes include an Errors entry backed by Reporter. These pages format state and request operations; the control loops run in Control/Logic.

### 8.1 PageMotion (Common Motion UI Actions)

Files: `Source/Page/PageMotion.h` / `Source/Page/PageMotion.c`

Translates CarResult values into menu notices/popups and coordinates calibration feedback. Returning from Settings does not silently advance the start sequence. Exit checks require stopping before leaving the active mode for Selection.

| Interface | Description |
| --- | --- |
| `PageMotionPrepare(MenuPage previousPage)` | Prepare the selected mode when entering from Selection. |
| `PageMotionStart()` | Request the next Car start action and show an operation-result notice on failure. |
| `PageMotionStop()` | Request CarStop and display a failure notice if needed. |
| `PageMotionCalibrate()` | Request calibration and show its running/failure popup. |
| `PageMotionUpdateCalibration()` | Update the calibration popup after completion or failure. |
| `PageMotionCanLeave(MenuPage next, MenuPage status, MenuPage settings)` | Permit supported status/settings navigation and guard exit to Selection. |

### 8.2 PageSelection (Mode Selection)

Files: `Source/Page/PageSelection.h` / `Source/Page/PageSelection.c`

Lists MODE I through MODE V with descriptive subtitles. Its exit callback selects the corresponding CarMode and refuses a conflicting switch while the vehicle is busy.

| Exported configuration | Purpose |
| --- | --- |
| `pageSelectionConfig` | Five-mode selection list, subtitles, and guarded mode-selection callback. |

### 8.3 PageHold (Balance-Hold Pages)

Files: `Source/Page/PageHold.h` / `Source/Page/PageHold.c`

Provides Mode I controls and a Status menu linking live hold data, PID monitoring, and Errors. Common start/stop/calibration actions use PageMotion.

| Exported configuration | Purpose |
| --- | --- |
| `pageHoldConfig` | Mode I main page and operation callbacks. |
| `pageHoldStatusConfig` | Live balance/position-hold status. |
| `pageHoldStatusMenuConfig` | Hold Status navigation menu. |

### 8.4 PageLoop1 (Single-Loop Pages)

Files: `Source/Page/PageLoop1.h` / `Source/Page/PageLoop1.c`

Provides Mode II controls, route status, and Settings navigation. Displays task progress and goal information without owning the route state machine.

| Exported configuration | Purpose |
| --- | --- |
| `pageLoop1Config` | Mode II main page and operation callbacks. |
| `pageLoop1StatusConfig` | Status navigation including task details, PID monitoring, and Errors. |
| `pageLoop1DetailsConfig` | Live single-loop state and progress. |

### 8.5 PageLoop2 (Figure-Eight Pages)

Files: `Source/Page/PageLoop2.h` / `Source/Page/PageLoop2.c`

Provides Mode III controls and details including current/target laps, task progress, and navigation/goal state.

| Exported configuration | Purpose |
| --- | --- |
| `pageLoop2Config` | Mode III main page and operation callbacks. |
| `pageLoop2StatusConfig` | Status navigation including task details, PID monitoring, and Errors. |
| `pageLoop2DetailsConfig` | Live figure-eight status and lap information. |

### 8.6 PageReplay (Path-Replay Pages)

Files: `Source/Page/PageReplay.h` / `Source/Page/PageReplay.c`

Provides recording/start/stop actions, recording capacity/path-state feedback, storage operations, and replay status. The ready display supports manual origin/heading alignment and the second Start confirmation before travel.

| Exported configuration | Purpose |
| --- | --- |
| `pageReplayConfig` | Mode IV main page and recording/start actions. |
| `pageReplayStatusConfig` | Status navigation including replay details, PID monitoring, and Errors. |
| `pageReplaySettingsConfig` | Replay settings navigation. |
| `pageReplayStorageConfig` | Save/clear path operations. |
| `pageReplayDetailsConfig` | Point count, path/storage state, and replay progress. |

### 8.7 PageRemote (Remote-Control Pages)

Files: `Source/Page/PageRemote.h` / `Source/Page/PageRemote.c`

Provides Mode V controls and displays link/source, input, motion, and hold state. Remote command parsing and timeout behavior remain in Device/Logic.

| Exported configuration | Purpose |
| --- | --- |
| `pageRemoteConfig` | Mode V main page and operation callbacks. |
| `pageRemoteStatusConfig` | Status navigation including details, PID monitoring, and Errors. |
| `pageRemoteDetailsConfig` | Live remote source/link and motion information. |

### 8.8 PageSettings (Parameter and Settings Pages)

Files: `Source/Page/PageSettings.h` / `Source/Page/PageSettings.c`

Builds shared and mode-specific settings menus around EditorConfig parameter groups. EditorConfig owns names, units, steps, bounds, and live accessors; these pages adapt them to MenuParameter and display/edit interaction. Parameters can be edited during balancing. Saving calls Persister while stopped and shows its result.

| Exported configuration | Purpose |
| --- | --- |
| `pageSettingsConfig` | Common settings navigation. |
| `pageSettingsPositionConfig` | Position-loop Kp editing. |
| `pageSettingsGlobalConfig` | Global settings navigation. |
| `pageSettingsSpeedConfig` | Speed PI editing. |
| `pageSettingsPitchConfig` | Pitch PD and midpoint editing. |
| `pageSettingsLoop1Config` | Mode II settings navigation. |
| `pageSettingsRouteConfig` | Mode II speeds and brake margin. |
| `pageSettingsLoop2Config` | Mode III settings navigation. |
| `pageSettingsLoop2MotionConfig` | Mode III motion settings navigation. |
| `pageSettingsLoop2RouteConfig` | Mode III speeds, brake margin, and laps. |
| `pageSettingsReplayMotionConfig` | Replay motion settings navigation. |
| `pageSettingsReplayConfig` | Replay speed, lookahead, and brake margin. |
| `pageSettingsRemoteMenuConfig` | Mode V settings navigation. |
| `pageSettingsRemoteMotionConfig` | Mode V motion settings navigation. |
| `pageSettingsRemoteConfig` | Remote speed/rate limits and input timeout. |
| `pageSettingsBalanceConfig` | Pitch/speed tuning and Save Params action. |
| `pageSettingsHoldConfig` | Anchor tuning navigation. |
| `pageSettingsMotionConfig` | Mode II route and steering/line tuning navigation. |
| `pageSettingsYawConfig` | Shared heading Kp. |
| `pageSettingsYawRateConfig` | Shared yaw-rate Kp. |
| `pageSettingsLineConfig` | Shared line-correction Kp/Kd. |
| `pageSettingsGlobalParametersConfig` | Shared parameters including Pitch Source. Use 0 for Complementary, 1 for Kalman, or 2 for Mahony. |
| `pageSettingsVehicleConfig` | Wheel diameters, wheel track, and encoder ratios. |
| `pageSettingsFiltersConfig` | Filter-family navigation. |
| `pageSettingsComplementaryConfig` | Complementary time constant. |
| `pageSettingsLowPassConfig` | Speed and pitch-rate low-pass time constants. |
| `pageSettingsKalmanConfig` | Kalman process and measurement noise settings. |
| `pageSettingsMahonyConfig` | Mahony proportional/integral gains. |
| `pageSettingsReferenceConfig` | Acceleration-reference full/max error thresholds. |

### 8.9 PageMonitor (PID Monitor Page)

Files: `Source/Page/PageMonitor.h` / `Source/Page/PageMonitor.c`

Formats Monitor data for inspection of position, speed, and pitch control alongside attitude validity. Read-only monitoring does not modify gains or controller history.

| Exported configuration | Purpose |
| --- | --- |
| `pageMonitorConfig` | Shared PID monitor status page. |

### 8.10 PageReporter (Errors, Details, and Snapshot)

Files: `Source/Page/PageReporter.h` / `Source/Page/PageReporter.c`

Reuses the shared menu framework for Reporter inspection. Details show the error name, mode, first-error time, reason, and suggested action. Snapshot formatting depends on control, motion, or system content. Clear removes the RAM diagnostic record; it does not recover hardware or restart the vehicle.

| Exported configuration | Purpose |
| --- | --- |
| `pageReporterConfig` | Errors menu with Details, Snapshot, and Clear entries. |
| `pageReporterDetailsConfig` | Error identity, cause, and action display. |
| `pageReporterSnapshotConfig` | Captured control/motion/system context display. |

</details>

<details>
<summary><strong>9. Util (Shared Application Services)</strong></summary>

Location: `Source/Util/`

Provides calibration coordination, the serial-console protocol, shared parameter editing/persistence, signaling, math helpers, monitoring, diagnostics, and telemetry. These are application support services: they connect multiple layers where necessary rather than forming a hardware-independent utility library.

### 9.1 MathUtil (Shared Scalar and Angle Math)

File: `Source/Util/MathUtil.h`

Header-only constants/macros for pi, angle conversion, scalar clamping, and angle wrapping. MathClamp assumes meaningful ordered bounds and does not reject NaN. MathWrapAngle returns zero for non-finite input; callers needing error detection must validate inputs themselves.

| Interface | Description |
| --- | --- |
| `MathClamp(float value, float minValue, float maxValue)` | Clamp a scalar between the supplied minimum and maximum. |
| `MathWrapAngle(float angle)` | Wrap a finite angle to [-pi, pi). |

### 9.2 Telemetry (Common Status Snapshot)

Files: `Source/Util/Telemetry.h` / `Source/Util/Telemetry.c`

Collects selected mode, task phase/error, lap count, can-start/activity flags, Balance/attitude/odometry values, remote/IO flags, path/storage state, and goal information. The 15-value motion array has a fixed wire order with radians, rad/s, m/s, meters, duty percent, and normalized line position. Console serializes this data; Telemetry does not send bytes or alter control targets.

| Interface | Description |
| --- | --- |
| `TelemetryGetMode()` | Build mode/phase/error/activity information from Car and the selected Logic module. |
| `TelemetryRead(TelemetryData* data)` | Fill the caller's telemetry structure from the current shared application state. |

### 9.3 Console (Browser/Serial Protocol Service)

Files: `Source/Util/Console.h` / `Source/Util/Console.c`

Runs a 5 ms background task to process bounded serial input, route commands, queue replies, and send display/telemetry updates. Uses a framed binary protocol with `0xAA 0x55` headers, frame types, lengths, and checksum validation. It supports key injection, synchronization, parameter editing/saving, start/stop/calibration, remote input, and keepalive handling. Bluetooth input is routed to binary-console handling or the Bluetooth command parser as appropriate.

Outgoing content includes OLED pages, motion/goal data, hardware flags, greyscale frames, scheduler timing, filter comparisons, parameter values, and Reporter data. Traffic is paced by channel/session state to limit cooperative task work; enqueued serial traffic is not guaranteed to reach the host immediately.

| Interface | Description |
| --- | --- |
| `ConsoleInit(Serial* serial, const OLED* display)` | Bind debug Serial/display, reset protocol/session state, and register processing. |
| `ConsoleTask()` | Process input, operation replies, and paced outbound status/display traffic. |
| `ConsoleRequestSync()` | Request retransmission of the console's current display/configuration state. |

### 9.4 EditorConfig (Central Parameter Catalog)

Files: `Source/Util/EditorConfig.h` / `Source/Util/EditorConfig.c`

Defines 52 persisted values. The OLED and both consoles group related parameters under Global, Vehicle, Filters, PID, and Modes. The wire protocol addresses each value by group and index. Yaw Rate Kp uses group 6, Ki and Kd use group 20, Turn Lead uses group 21, the two Goal Decel values use groups 22 and 23, Speed Feed Forward uses group 24, Yaw Rate Feed Forward uses group 25, and Mode III Accel / Corner Decel use group 26.

Adapters convert user-facing units such as millimeters, milliseconds, degrees, percentages, and scaled Kalman noise values into each module's native units. Cross-field checks remain in the owning configuration setters. This catalog is the central application parameter definition; it does not contain every read-only status value shown on the OLED.

| Interface | Description |
| --- | --- |
| `EditorConfigGet(ParameterGroupId id)` | Return a parameter group by ID, or NULL for an invalid ID. |

### 9.5 Persister (Application Parameter Persistence)

Files: `Source/Util/Persister.h` / `Source/Util/Persister.c`

The current parameter payload is **V12** (52 values). V8 added yaw-rate Ki and Kd, V9 added Mode III Turn Lead, V10 added Goal Decel for Modes II and III, V11 added Speed Feed Forward, and V12 added Yaw Rate Feed Forward plus Mode III Accel and Corner Decel. The loader migrates supported older payloads losslessly and validates ranges and coupled filter settings before use.

Geometry and filter configurations are applied as grouped settings; remaining values use Editor. Migrated parameters remain unsaved until explicitly saved. Save/load require an idle vehicle. Empty storage keeps RAM defaults; unusable nonempty storage reports INV_STORE_DATA. Flash handles A/B selection, CRC, and commit mechanics; this module handles parameter meaning/version migration.

| Interface | Description |
| --- | --- |
| `PersisterGetStatus()` | Return RAM-only, unsaved, or saved status using load/save state and the Editor revision. |
| `PersisterSave()` | Read the parameter catalog and write the current payload version, reporting invalid data or write failure. |
| `PersisterLoad()` | Load a supported payload version, validate/migrate it, and apply settings without automatically saving. |

### 9.6 Editor (Validated Parameter Access)

Files: `Source/Util/Editor.h` / `Source/Util/Editor.c`

Provides one access path for ParameterGroup metadata and read/write callbacks. Successful writes validate finite values and metadata bounds, then read back the effective value. A global revision increments when the effective value changes; Persister uses it to track unsaved edits. Direct module setter calls do not automatically increment this revision.

| Interface | Description |
| --- | --- |
| `EditorGet(const ParameterGroup* group, uint8_t index)` | Return one parameter's metadata, or NULL for invalid group/index. |
| `EditorRead(const ParameterGroup* group, uint8_t index, float* value)` | Read a finite live value through the group's accessor. |
| `EditorGetRevision()` | Return the shared parameter-edit revision. |
| `EditorWrite(const ParameterGroup* group, uint8_t index, float value)` | Validate, apply, and read back an edit; increment revision only for an effective change. |

### 9.7 Calibrator (Calibration Coordination)

Files: `Source/Util/Calibrator.h` / `Source/Util/Calibrator.c`

Starts stationary attitude calibration only when the vehicle is idle. It can request Estimator recovery, watches faults, and applies a 5 s calibration timeout. CalibratorGet refreshes completion/failure state when polled; there is no separate calibration task. The actual stable-sample/bias algorithm remains in Attitude.

| Interface | Description |
| --- | --- |
| `CalibratorStart()` | Check idle/readiness, recover if needed, and begin a calibration reporting round. |
| `CalibratorGet()` | Refresh and return calibration state, elapsed time, and calibrated status. |

### 9.8 Monitor (Shared PID/Attitude Monitor Data)

Files: `Source/Util/Monitor.h` / `Source/Util/Monitor.c`

Builds a shared snapshot on demand from Balance, Attitude, and position/speed/pitch gains. Attitude validity additionally requires calibration and an age no greater than 30 ms. This supports the OLED monitor without adding another control task.

| Interface | Description |
| --- | --- |
| `MonitorGet()` | Refresh and return controller/attitude/gain data with age and validity flags. |

### 9.9 Indicator (Timed Buzzer and LED Cue)

Files: `Source/Util/Indicator.h` / `Source/Util/Indicator.c`

The scheduler controls timed buzzer and track LED cues. TIM7 drives a separate status LED whose brightness cycles at different rates while idle and balancing.

| Interface | Description |
| --- | --- |
| `IndicatorInit(const Buzzer* buzzer, const LED* track, const LED* status)` | Bind cue outputs and start the status LED timer when configured. |
| `IndicatorOnTimer()` | Advance the TIM7 PWM phase. |
| `IndicatorBeep(uint32_t durationMs)` | Request a timed buzzer cue without turning on the track LED. |
| `IndicatorTrigger(uint32_t durationMs)` | Start the buzzer and track LED for the requested duration. |
| `IndicatorStop()` | Stop the buzzer and track LED and remove the stop callback. |
| `IndicatorIsActive()` | Return the current signaling state. |

### 9.10 Reporter (Global First-Error Record)

Files: `Source/Util/Reporter.h` / `Source/Util/Reporter.c`

Keeps one first-error record in RAM per accepted operation round: source, source-scoped code, mode, first-error tick, sequence, and an optional snapshot. Codes use ERR (error), INV (invalid), and EXC (exception) prefixes. Numeric codes repeat across sources, so a source/code pair is required to identify a fault.

Later reports preserve the original cause; the first available snapshot may be attached afterward. Snapshot content can describe control, task motion, or initialization context. A lookup table supplies the display name, reason, and suggested action. Reporter records diagnostics; each owning module still performs its own stop/recovery logic. Records are not retained across a reset.

| Interface | Description |
| --- | --- |
| `ReporterInit()` | Clear diagnostic state and reset sequence numbering. |
| `ReporterBegin(ReporterMode mode)` | Begin an operation round for a mode, clearing the preceding record while retaining sequence progression. |
| `ReporterSet(ReporterSource source, ReporterCode code)` | Latch the first nonempty source/code pair in the current round. |
| `ReporterSetSnapshot(ReporterSource source, ReporterCode code, const ReporterSnapshot* snapshot)` | Latch a cause if absent and attach the first available nonempty snapshot without replacing the original cause. |
| `ReporterGet(ReporterData* data)` | Copy the current record inside a short critical section. |
| `ReporterClear()` | Clear RAM diagnostics while retaining mode/sequence context; does not stop, recover, or start modules. |
| `ReporterGetInfo(ReporterSource source, ReporterCode code)` | Look up display name, reason, and action using source/code, with no-error/unknown fallbacks. |

</details>

## Console

| Client | Connection | Guide |
| --- | --- | --- |
| **PC Console** | USB serial or HC-08 BLE in a desktop browser | [Launch, telemetry and Auto PID](Console/README.md) |
| **Android Console** | HC-08 BLE in a landscape Android app | [Build, install and connect](Console/Android/README.md) |

<details>
<summary><strong>PC Console</strong> · Web Serial and Web Bluetooth</summary>

<p align="center">
  <img src="Console/Miscellaneous/pc-console.png" alt="PC Console dashboard with live telemetry and vehicle controls" width="95%">
</p>

Location: `Console/` — entry point: [Console/index.html](Console/index.html)

A browser-based serial debugging interface for the balance car. It combines live waveforms, parameter editing, sensor inspection, OLED mirroring, fault information, and Mode V remote control in one dashboard. The frontend uses HTML, CSS, and JavaScript and uses Web Serial for USB and Web Bluetooth for HC-08.

### Connection and Launch

Use a desktop browser that supports the selected connection API. Open the console over localhost or HTTPS and grant access when the browser shows its device picker.

Serve the project locally, for example by running the following command from the project root with Python installed:

```sh
python Console/serve.py
```

Open `http://127.0.0.1:8000/`, choose the connection type, and press **CONNECT** to select the device.

| Connection | Firmware interface | Current configuration |
| --- | --- | --- |
| **USB** | USB-to-UART adapter connected to USART1: PA9 TX, PA10 RX. Cross TX/RX between the adapter and MCU and connect GND. | **460800 baud, 8 data bits, no parity, 1 stop bit (8N1)**. The selected browser baud rate must match the firmware. |
| **Bluetooth (BLE · HC-08)** | HC-08 connected to USART2: PA2 TX, PA3 RX. Select the module in the browser picker. | Module-to-MCU UART: **9600 baud, 8N1**. The console uses GATT service `FFE0` and characteristic `FFE1`. |

USB uses a serial adapter. The HC-08 UART settings must match USART2. BLE carries waveform telemetry, command results and parameter sync. OLED mirroring and the background diagnostic panels use USB.

After connection, wait for fresh device status and parameter values. Wait for **DEVICE ONLINE** to confirm that the firmware is responding. **SYNC** requests another synchronization of display/configuration data. Another serial application must release the same port before the console can open it.

### Debugging Features

| Panel / feature | Purpose |
| --- | --- |
| **Waveform** | Plot pitch, filter estimates, speed, accumulated position, motor duty, yaw, angular rates, and normalized line position. Select a group, toggle channels through the legend, freeze plotting, or clear the plot. |
| **Filter comparison** | Compare raw pitch, adaptive complementary pitch, Kalman pitch, and Mahony pitch. Use Pitch Source in the Global editor group to select pitch feedback. |
| **REC / CSV** | Record received telemetry in browser memory and export it as CSV for later analysis. Recording stops at the current 90,000-sample limit. Export data before closing or reloading the page. |
| **Editor** | View and edit all 52 parameters organized into Global, Vehicle, Filters, PID, and Modes. Includes one-click **EXPORT** / **IMPORT** (`NAME: 0.000` TXT format, shared between PC and Android consoles) and group filtering. |
| **Auto PID Analysis** | View multiple parameter groups side by side and log Editor/analyst requests with device-confirmed values. Enable the local analyst bridge to share telemetry, apply individual or batched parameter writes, and run fixed-throttle Mode V tests. See [Console analysis guide](Console/README.md). |
| **System diagnostics** | Inspect selected mode, task progress, path/storage state, link freshness, and Reporter error information with available snapshots. |
| **Initialization status** | Inspect the hardware initialization flags supplied by Board. These flags are not continuous hardware health checks. |
| **Attitude inspection** | View the vehicle orientation and inspect IMU/attitude values through the attitude displays. |
| **Greyscale inspection** | Inspect all eight channels, the digital mask, sensor information, and sample validity. |
| **Scheduler inspection** | Inspect registered task periods, execution counts, missed periods, maximum execution time/lateness, sample age, output timing, and UART diagnostic counters. |
| **OLED mirror and keys** | USB mirrors the framebuffer. BLE renders the menu locally. Use **VERIFY** to compare a snapshot and **ALIGN** to synchronize the local menu. Virtual keys operate the firmware menu. |
| **Operation controls** | Request start, stop, or calibration for the selected mode through the same Car entry points used by the OLED interface. |
| **Mode V PAD** | Drive with two on-screen sticks or WASD/arrow keys; Space requests the horn. PAD is available only in Mode V. |

Waveform **REC** records telemetry on the computer. It is separate from Mode IV **Record**, which records a physical route in the vehicle firmware.

### Parameter Editing and Flash Storage

Parameter changes have three distinct stages:

| Stage | Behavior |
| --- | --- |
| **Edit** | Changing an input or its step buttons creates a local draft. The vehicle continues using its current value. |
| **APPLY** | Send drafts in the visible parameter groups to the firmware. Pressing Enter in an input applies that row. The console waits for a result and displays the effective device value or rejection. |
| **SAVE** | Save the already applied parameter set to vehicle Flash while the vehicle is stopped/inactive. Unapplied browser drafts are not saved. |

RAM-only, unsaved, and saved indications reflect the firmware's parameter storage state. Vehicle geometry and filter parameters can be changed during balancing. Re-record routes after changing the wheel calibration.

The **FILTER** waveform group compares estimates. Pitch Source in the Global editor group selects the angle used by the balance controller. PID feedback direction, filter delay, and useful tuning values still require verification on the physical vehicle.

### Suggested Debugging Workflow

1. Open the console and choose USB or Bluetooth (BLE · HC-08). Select the corresponding device in the browser picker.
2. Press **CONNECT** and wait for fresh hardware, telemetry, and parameter data. Use **SYNC** if another synchronization is needed.
3. Inspect initialization results, attitude validity, greyscale data, and Errors before starting motion. Run calibration while stopped and keep the vehicle still until it completes.
4. Select the required mode through the OLED or mirrored menu keys. Use the mode's normal preparation/start sequence; route/replay readiness remains controlled by the firmware.
5. Observe the relevant waveform group. Change a small set of parameters and **APPLY**, then inspect the confirmed values and resulting behavior.
6. Use **REC** and **CSV** to retain telemetry for comparison. Stop the vehicle, then **SAVE** the applied parameter set when satisfied.

### Remote Control and Stop Behavior

The Mode V PAD sends normalized throttle/turn input periodically. Closing the pad or losing page focus requests neutral input; the firmware also applies its own command timeout and requests zero-speed balancing after stopping. The actual response depends on serial delivery and the vehicle's control state.

**CUT OUTPUT** sends the firmware's serial stop command, as does the normal stop control. It is a communication-based stop request, not an independent hardware emergency stop. Disconnection or a blocked link can prevent delivery. The firmware's TIM6 output guard and independent watchdog remain separate protections.

Reporter information shown in the console is a RAM diagnostic record. Stopping does not itself clear that record, and a reset does not preserve it. The frontend provides visibility into the firmware state; physical balance, route accuracy, communication timing, and remote behavior remain subject to hardware testing.

</details>

<details>
<summary><strong>Android Console</strong> · HC-08 Bluetooth LE</summary>

<p align="center">
  <img src="Console/Miscellaneous/android-console.jpg" alt="Android Console in landscape with waveforms, OLED and bottom controls" width="95%">
</p>

The Android app bundles its interface and connects directly to the HC-08. It runs without the PC server. See the [Android build and connection guide](Console/Android/README.md).

1. Install the APK on a BLE-capable Android 8.0 or newer device. Enable Bluetooth and grant the requested permissions.
2. Tap **BLE CONNECT**, select the HC-08 and wait for **DEVICE ONLINE**.
3. Inspect the waveforms and use **KEY1–KEY4** to navigate the vehicle menu. **VERIFY** compares the local OLED with a device snapshot. **ALIGN** updates the local menu.
4. Use **EDITOR** to apply parameters or save them while inactive. **SYSTEM** provides synchronization, start, stop and calibration. **PAD** controls Mode V.

</details>

## Error Reference

<details>
<summary><strong>Reporter Error Codes and Suggested Actions</strong></summary>

Definitions: `Source/Util/Reporter.h` — display reasons/actions: `Source/Util/Reporter.c`

The tables below list all 74 defined nonzero Reporter errors. Meaning and action text follow the firmware lookup table used by the OLED and Console. Each numeric value is scoped by its Reporter source; it is not a globally unique error number.

### Naming and Record Behavior

| Prefix | Meaning |
| --- | --- |
| `ERR (Error)` | An operation or control error. |
| `INV (Invalid)` | Invalid input, configuration, data, or state. |
| `EXC (Exception)` | An exceptional condition detected by a module. |

Prefixes describe the condition type, not a severity ranking. `ERR_NONE` (`0`) means no error. Unknown source/code combinations use the display fallback `EXC_SYS_UNKNOWN`; this is not a separately assigned numeric error code.

Reporter retains the first error in an operation round. Later reports do not replace that cause, although the first available snapshot may be attached afterward. Starting a new reporting round clears the preceding record. **Clear** removes RAM diagnostics only; it does not stop, recover, or restart a module. Records are lost on reset.

Open a mode's **Status -> Errors -> Details / Snapshot** to inspect the record, or inspect the Reporter information in the Web Console. Stop the vehicle and investigate the cause before retrying; clearing a message alone does not resolve the fault.

### Balance

Source: `reporterBalance`

| Error Code | Value | Meaning | Suggested Action |
| --- | ---: | --- | --- |
| `ERR_BAL_PITCH` | 1 | Pitch limit | Stop, check balance |
| `ERR_BAL_ROLL` | 2 | Roll limit | Stop, check turning |
| `EXC_BAL_ESTIMATOR` | 3 | Estimator fault | Stop, check sensors |
| `INV_BAL_INPUT` | 4 | Invalid input | Stop, inspect data |
| `INV_BAL_DATA` | 5 | Invalid sensor data | Stop, recalibrate |
| `ERR_BAL_IMU_TIMEOUT` | 6 | IMU data timeout | Stop, recalibrate |
| `ERR_BAL_CONTROL_TIMEOUT` | 7 | Control timeout | Stop, inspect tasks |
| `ERR_BAL_SAFETY_TIMEOUT` | 8 | Output timeout | Stop, inspect tasks |
| `INV_BAL_CONFIG` | 9 | Invalid gains | Stop, set gains |
| `ERR_BAL_CALC` | 10 | Control calc failed | Stop, inspect data |
| `ERR_BAL_MOTOR` | 11 | Motor output failed | Stop, check motors |
| `ERR_BAL_STOP` | 12 | Motor stop failed | Cut motor power |

### Estimator

Source: `reporterEstimator`

| Error Code | Value | Meaning | Suggested Action |
| --- | ---: | --- | --- |
| `ERR_EST_IMU_READ` | 1 | IMU read failed | Stop, check IMU |
| `ERR_EST_IMU_TIMEOUT` | 2 | IMU read timeout | Stop, recalibrate |
| `ERR_EST_IMU_START` | 3 | IMU request failed | Stop, check IMU |
| `ERR_EST_IMU_RESET` | 4 | IMU reset failed | Stop, check IMU |
| `ERR_EST_ENCODER` | 5 | Encoder failed | Stop, check encoder |
| `ERR_EST_ODOMETRY` | 6 | Odometry failed | Stop, check config |

### Attitude

Source: `reporterAttitude`

| Error Code | Value | Meaning | Suggested Action |
| --- | ---: | --- | --- |
| `ERR_ATT_UPDATE` | 1 | Attitude failed | Stop, inspect IMU |

### Mode I - Balance Hold

Source: `reporterHold`

| Error Code | Value | Meaning | Suggested Action |
| --- | ---: | --- | --- |
| `ERR_HOLD_CALC` | 1 | Hold calc failed | Stop, check gains |
| `ERR_HOLD_COMMAND` | 2 | Hold command failed | Stop, inspect data |

### Mode II - Single Loop

Source: `reporterLoop1`

| Error Code | Value | Meaning | Suggested Action |
| --- | ---: | --- | --- |
| `ERR_L1_BALANCE` | 1 | Balance fault | Stop, check details |
| `EXC_L1_GREY` | 2 | Grey data exception | Stop, check grey |
| `ERR_L1_ENTRY` | 3 | Missed arc entry | Stop, check track |
| `EXC_L1_EXIT` | 4 | Arc exit exception | Stop, check track |
| `ERR_L1_TIMEOUT` | 5 | Task time limit | Stop, return to A |
| `ERR_L1_GOAL` | 6 | Goal error too big | Stop, check odo |
| `ERR_L1_STEERING` | 7 | Steering failed | Stop, check gains |
| `ERR_L1_HOLD` | 8 | Hold calc failed | Stop, check gains |
| `ERR_L1_COMMAND` | 9 | Command failed | Stop, check details |

### Mode III - Figure Eight

Source: `reporterLoop2`

| Error Code | Value | Meaning | Suggested Action |
| --- | ---: | --- | --- |
| `ERR_L2_BALANCE` | 1 | Balance fault | Stop, check details |
| `EXC_L2_GREY` | 2 | Grey data exception | Stop, check grey |
| `ERR_L2_ENTRY` | 3 | Missed arc entry | Stop, check track |
| `EXC_L2_EXIT` | 4 | Arc exit exception | Stop, check track |
| `ERR_L2_TIMEOUT` | 5 | Task time limit | Stop, return to A |
| `ERR_L2_ALIGN_TIMEOUT` | 6 | Align time limit | Stop, check turning |
| `ERR_L2_GOAL` | 7 | Goal error too big | Stop, check odo |
| `ERR_L2_NAVIGATION` | 8 | Navigation failed | Stop, inspect data |
| `ERR_L2_STEERING` | 9 | Steering failed | Stop, check gains |
| `ERR_L2_HOLD` | 10 | Hold calc failed | Stop, check gains |
| `ERR_L2_COMMAND` | 11 | Command failed | Stop, check details |

### Mode IV - Path Replay

Source: `reporterReplay`

| Error Code | Value | Meaning | Suggested Action |
| --- | ---: | --- | --- |
| `ERR_RPL_NO_PATH` | 1 | No recorded path | Record a valid path |
| `ERR_RPL_BALANCE` | 2 | Balance fault | Stop, check details |
| `ERR_RPL_OFF_PATH` | 3 | Off recorded path | Stop, align at A |
| `ERR_RPL_TIMEOUT` | 4 | Replay time limit | Stop, return to A |
| `ERR_RPL_FLASH` | 5 | Path storage failed | Stop, retry storage |
| `ERR_RPL_FULL` | 6 | Path buffer full | Record shorter path |
| `EXC_RPL_RECORD` | 7 | Record interrupted | Stop, check sensors |
| `INV_RPL_PATH` | 8 | Invalid path | Record a new path |
| `ERR_RPL_GOAL` | 9 | Goal error too big | Stop, check odo |
| `ERR_RPL_NAVIGATION` | 10 | Navigation failed | Stop, inspect data |
| `ERR_RPL_FOLLOW` | 11 | Path follow failed | Stop, check path |
| `ERR_RPL_STEERING` | 12 | Steering failed | Stop, check gains |
| `ERR_RPL_HOLD` | 13 | Hold calc failed | Stop, check gains |
| `ERR_RPL_COMMAND` | 14 | Command failed | Stop, check details |
| `ERR_RPL_COAST` | 15 | Record coast failed | Stop, check motors |
| `ERR_RPL_RECORD_TIMEOUT` | 16 | Record gap timeout | Stop, inspect tasks |
| `INV_RPL_REVERSE` | 17 | Reverse in record | Record forward only |
| `INV_RPL_TILT` | 18 | Record tilt limit | Record upright |
| `INV_RPL_DATA` | 19 | Invalid record data | Stop, check sensors |
| `INV_RPL_STATE` | 20 | Bad recording state | Stop, record again |

### Mode V - Remote Control

Source: `reporterRemote`

| Error Code | Value | Meaning | Suggested Action |
| --- | ---: | --- | --- |
| `ERR_REM_BALANCE` | 1 | Balance fault | Stop, check details |
| `ERR_REM_STEERING` | 2 | Steering failed | Stop, check gains |
| `ERR_REM_HOLD` | 3 | Hold calculation failed in older firmware | Stop, check gains |
| `ERR_REM_COMMAND` | 4 | Command failed | Stop, check details |

### Parameter Storage

Source: `reporterStore`

| Error Code | Value | Meaning | Suggested Action |
| --- | ---: | --- | --- |
| `ERR_STORE_WRITE` | 1 | Flash write failed | Stop, retry storage |
| `ERR_STORE_ERASE` | 2 | Flash erase failed | Stop, retry storage |
| `INV_STORE_DATA` | 3 | Invalid stored data | Check or save again |

### Calibration

Source: `reporterCalibrator`

| Error Code | Value | Meaning | Suggested Action |
| --- | ---: | --- | --- |
| `ERR_CAL_RECOVER` | 1 | IMU recovery failed | Stop, check IMU |
| `ERR_CAL_TIMEOUT` | 2 | Calibration timeout | Keep still, retry |
| `EXC_CAL_ABORT` | 3 | Calibration aborted | Stop, check sensors |

### System Initialization

Source: `reporterSystem`

| Error Code | Value | Meaning | Suggested Action |
| --- | ---: | --- | --- |
| `ERR_SYS_HARDWARE_INIT` | 1 | Hardware init fail | Check hardware |
| `ERR_SYS_MODULE_INIT` | 2 | Module init failed | Check module setup |
| `ERR_SYS_TASK_REGISTER` | 3 | Task register fail | Check task capacity |

Suggested actions are troubleshooting guidance. The reporting module owns the actual stop/recovery behavior; Reporter itself records and presents the fault. In particular, `ERR_BAL_STOP` means the normal motor-stop operation failed, so its action is **Cut motor power**.

</details>

## Parameter Reference

<details>
<summary><strong>Vehicle tuning parameters</strong> · V12 · 17 groups · 52 values</summary>

These settings come from the project vehicle’s [Params-20261224-164720-V12.txt](Parameters/Params-20261224-164720-V12.txt). They can differ from the firmware defaults. **Step** is the increment used by the Console editor. A dash indicates that the editor lists no unit. For Kalman noise settings, multiply the displayed value by the scale in the unit column.

### 01 · Global

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 01 | Mid | -2.000 | deg | 0.1 | Mechanical pitch offset |
| 02 | Hold Speed Limit | 0.400 | m/s | 0.01 | Maximum return speed during position hold |
| 03 | Start Boost | 4.800 | % | 0.1 | Motor startup duty compensation |
| 04 | Pitch Source | 1.000 | - | 1 | Pitch feedback source (0 = complementary, 1 = Kalman, 2 = Mahony) |

### 02 · Vehicle

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 05 | Left Diameter | 47.000 | mm | 0.1 | Left wheel diameter |
| 06 | Right Diameter | 47.000 | mm | 0.1 | Right wheel diameter |
| 07 | ~~Wheel Track~~ | 139.000 | mm | 0.1 | Distance between the centers of the two wheels |
| 08 | Left Counts | 1061.268 | counts/rev | 1 | Encoder counts per left wheel revolution |
| 09 | Right Counts | 1061.268 | counts/rev | 1 | Encoder counts per right wheel revolution |

### 03 · Filters / Complementary

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 10 | Tau | 500.000 | ms | 10 | Complementary filter time constant |

### 04 · Filters / LowPass

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 11 | Speed Tau | 35.000 | ms | 1 | Speed filter time constant |
| 12 | Pitch D Tau | 5.000 | ms | 1 | Pitch derivative filter time constant |

### 05 · Filters / Kalman

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 13 | Q Angle | 1.000 | x1e-5 | 0.1 | Angle process noise |
| 14 | Q Bias | 1.000 | x1e-7 | 0.1 | Gyroscope bias process noise |
| 15 | R Angle | 1.000 | x1e-3 | 0.1 | Angle measurement noise |

### 06 · Filters / Mahony

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 16 | Kp | 2.000 | 1/s | 0.1 | Proportional attitude correction gain |
| 17 | Ki | 0.050 | 1/s² | 0.01 | Integral attitude correction gain |

### 07 · Filters / Reference

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 18 | Full Error | 2.000 | % | 0.1 | Maximum acceleration magnitude error for full accelerometer weight |
| 19 | Max Error | 10.000 | % | 0.1 | Acceleration magnitude error at which accelerometer weight reaches zero |

### 08 · PID / Pitch

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 20 | Kp | -250.000 | - | 1 | Pitch error gain |
| 21 | Kd | -14.000 | - | 0.1 | Pitch rate feedback gain |

### 09 · PID / Speed

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 22 | Kp | -0.850 | - | 0.1 | Speed error gain |
| 23 | Ki | -0.550 | - | 0.001 | Integral gain for speed error |
| 24 | Speed Feed Forward | -80.000 | %/(m/s) | 2 | Motor duty added per unit of target speed |

### 10 · PID / Position

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 25 | Kp | 0.200 | - | 0.1 | Position error gain |

### 11 · PID / Yaw

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 26 | Kp | 3.000 | - | 0.05 | Heading error gain |

### 12 · PID / Yaw Rate

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 27 | Kp | 7.500 | - | 0.05 | Yaw rate error gain |
| 28 | Ki | 3.000 | - | 0.05 | Integral gain for yaw rate error |
| 29 | Kd | 0.050 | - | 0.01 | Derivative gain for yaw rate control |
| 30 | Yaw Rate Feed Forward | 6.000 | %/(rad/s) | 0.1 | Differential duty added per unit of target yaw rate |

### 13 · PID / Line Follow

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 31 | Kp | 2.200 | - | 0.05 | Lateral line error gain |
| 32 | Kd | 0.150 | - | 0.01 | Gain for the rate of change of line position |

### 14 · Modes / Single Loop (Loop1)

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 33 | Straight | 0.280 | m/s | 0.01 | Target speed on straights |
| 34 | Arc | 0.280 | m/s | 0.01 | Target speed on semicircles |
| 35 | Goal Decel | 0.350 | m/s² | 0.01 | Deceleration during the final approach |
| 36 | Brake dist | 0.100 | m | 0.01 | Braking distance before the finish |

### 15 · Modes / Figure Eight (Loop2)

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 37 | Straight | 0.750 | m/s | 0.01 | Target speed on diagonals |
| 38 | Arc | 0.750 | m/s | 0.01 | Target speed on semicircles |
| 39 | Accel | 0.800 | m/s² | 0.05 | Running acceleration ramp limit |
| 40 | Corner Decel | 1.200 | m/s² | 0.05 | Braking deceleration envelope before entering arcs |
| 41 | Goal Decel | 0.350 | m/s² | 0.01 | Deceleration during the final approach |
| 42 | ~~Turn Lead~~ | 0.000 | m | 0.01 | Distance over which steering blends into the next segment. Zero disables the extra blend. |
| 43 | Brake dist | 1.500 | m | 0.01 | Braking distance before the finish |
| 44 | Laps | 4.000 | - | 1 | Number of laps |

### 16 · Modes / Replay

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 45 | Speed | 0.240 | m/s | 0.01 | Target replay speed |
| 46 | Lookahead | 0.180 | m | 0.01 | Distance ahead along the recorded path |
| 47 | Brake dist | 0.250 | m | 0.01 | Braking distance before the destination |

### 17 · Modes / Remote

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 48 | Max Speed | 0.220 | m/s | 0.01 | Maximum commanded speed |
| 49 | Max Turn | 3.000 | rad/s | 0.1 | Maximum commanded yaw rate |
| 50 | Accel | 0.150 | m/s² | 0.05 | Acceleration limit |
| 51 | Decel | 0.150 | m/s² | 0.05 | Deceleration limit |
| 52 | Timeout | 0.500 | s | 0.1 | Time without fresh input before the controller requests a stop |

</details>

<details>
<summary><strong>Experimental parameters</strong> · V13 · 3 groups · 10 modified values (Modes II &amp; III)</summary>

These high-speed experimental overrides come from [Params-20261226-230120-V13.txt](Parameters/Params-20261226-230120-V13.txt). All unlisted parameters remain identical to V12.

- **Scope**: Mode II (Single Loop / Loop1) and Mode III (Figure Eight / Loop2).
- **Sensitivity**: Battery level (voltage) and initial placement significantly affect Mode III performance.
  - Medium-to-low battery voltage can cause loss of balance during motion.
  - Initial placement strongly affects the probability of losing the line when entering arcs.
- **Known Issues**:
  - Both Mode II and Mode III may fail to trigger the audio-visual cue at the finish line and are prone to spinning in place and losing the line.
  - Mode III is highly prone to sliding off the track and losing the line.
- **Mitigation**: Reduce the target speed.

### 12 · PID / Yaw Rate

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 30 | Yaw Rate Feed Forward | 11.750 | %/(rad/s) | 0.1 | Differential duty added per unit of target yaw rate |

### 14 · Modes / Single Loop (Loop1)

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 33 | Straight | 0.700 | m/s | 0.01 | Target speed on straights |
| 34 | Arc | 0.700 | m/s | 0.01 | Target speed on semicircles |
| 35 | Goal Decel | 0.700 | m/s² | 0.01 | Deceleration during the final approach |
| 36 | Brake dist | 1.000 | m | 0.01 | Braking distance before the finish |

### 15 · Modes / Figure Eight (Loop2)

| # | Parameter | Value | Unit | Step | Description |
| ---: | --- | ---: | --- | ---: | --- |
| 37 | Straight | 0.930 | m/s | 0.01 | Target speed on diagonals |
| 38 | Arc | 0.930 | m/s | 0.01 | Target speed on semicircles |
| 39 | Accel | 1.200 | m/s² | 0.05 | Running acceleration ramp limit |
| 40 | Corner Decel | 1.500 | m/s² | 0.05 | Braking deceleration envelope before entering arcs |
| 41 | Goal Decel | 0.750 | m/s² | 0.01 | Deceleration during the final approach |

</details>

## License

Original software and project documentation authored by JZWSBDEM are licensed under the [MIT License](LICENSE), copyright 2026 JZWSBDEM.

Third-party dependencies in `Drivers/` retain their existing licenses and copyright notices. Vendor-generated code, startup files, and other third-party content retain their original terms; the project license does not replace them.

PCB and Solidworks hardware/mechanical design materials are excluded from the project MIT license. Rights to those materials remain with their respective rights holders; this repository does not grant additional permissions for them. The core board references the open-source PCB [STM32F407ZGT6](https://oshwhub.com/lyh6767/STM32F407ZGT6-ZET6_V2_2).
