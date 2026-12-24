window.ConsoleApp = window.ConsoleApp || {};

window.ConsoleApp.Protocol = {
  HEADER_0: 0xAA,
  HEADER_1: 0x55,
  FRAME_OLED_PAGE: 0x01,
  FRAME_TELEMETRY: 0x02,
  FRAME_HARDWARE: 0x03,
  FRAME_PID_V2: 0x07,
  FRAME_RESULT: 0x09,
  FRAME_FILTER: 0x0A,
  FRAME_FILTER_EXTRA: 0x0B,
  FRAME_GOAL: 0x0C,
  FRAME_REPORTER: 0x0D,
  FRAME_MENU: 0x0E,
  FRAME_OLED_CHECK: 0x0F,
  VERSION: 1,
  TELEMETRY_SIZE: 81,
  FRAME_GREYSCALE: 0x05,
  FRAME_TASKS: 0x06,
  FRAME_KEY: 0x10,
  FRAME_SYNC: 0x11,
  SYNC_PITCH_SOURCE: 0x01,
  SYNC_REMOTE_RAMP: 0x02,
  SYNC_YAW_RATE_EXTRA: 0x04,
  SYNC_TURN_LEAD: 0x08,
  SYNC_GOAL_DECEL: 0x10,
  SYNC_SPEED_FF: 0x20,
  SYNC_LOOP2_MOTION: 0x40,
  FRAME_PID_SET_V2: 0x14,
  FRAME_CMD: 0x13,
  FRAME_REMOTE: 0x15,
  FRAME_KEEPALIVE: 0x16,
  FRAME_MENU_REQUEST: 0x17,
  MENU_ALIGN: 0x01,
  CMD_START: 0x01,
  CMD_STOP: 0x02,
  CMD_CALIBRATE: 0x03,
  CMD_READ_PID: 0x04,
  CMD_SAVE_PARAMS: 0x05,
  CMD_RECORD: 0x06,
  CMD_SAVE_PATH: 0x07,
  CMD_CLEAR_PATH: 0x08,
  CMD_CLEAR_ERRORS: 0x09,
  CMD_START_MODE_BASE: 0x20
};

const HC08_SERVICE = "0000ffe0-0000-1000-8000-00805f9b34fb";
const HC08_CHARACTERISTIC = "0000ffe1-0000-1000-8000-00805f9b34fb";

window.ConsoleApp.SerialLink = class SerialLink {
  constructor(onFrame, onStateChange) {
    this.onFrame = onFrame;
    this.onStateChange = onStateChange;
    this.port = null;
    this.reader = null;
    this.writer = null;
    this.bleDevice = null;
    this.bleCharacteristic = null;
    this.bleWrite = Promise.resolve();
    this.isConnected = false;
    this.onBleData = (event) => {
      if (!this.isConnected || event.target !== this.bleCharacteristic) return;
      const value = event.target.value;
      for (let i = 0; i < value.byteLength; i++) this.feedByte(value.getUint8(i));
    };
    this.onBleDisconnect = (event) => {
      if (event.target === this.bleDevice) this.disconnect();
    };

    this.rxState = 0;
    this.rxType = 0;
    this.rxLen = 0;
    this.rxIdx = 0;
    this.rxXor = 0;
    this.rxBuf = new Uint8Array(256);
  }

  static isSupported(transport) {
    return transport === "ble" ? Boolean(navigator.bluetooth?.requestDevice) : Boolean(navigator.serial?.requestPort);
  }

  feedByte(byte) {
    const P = window.ConsoleApp.Protocol;
    switch (this.rxState) {
      case 0:
        if (byte === P.HEADER_0) this.rxState = 1;
        break;
      case 1:
        if (byte === P.HEADER_1) this.rxState = 2;
        else if (byte !== P.HEADER_0) this.rxState = 0;
        break;
      case 2:
        this.rxType = byte;
        this.rxXor = byte;
        this.rxState = 3;
        break;
      case 3:
        this.rxLen = byte;
        this.rxXor ^= byte;
        this.rxIdx = 0;
        this.rxState = this.rxLen > 0 ? 4 : 5;
        break;
      case 4:
        this.rxBuf[this.rxIdx++] = byte;
        this.rxXor ^= byte;
        if (this.rxIdx >= this.rxLen) this.rxState = 5;
        break;
      case 5:
        if (byte === this.rxXor && this.onFrame) {
          this.onFrame(this.rxType, this.rxBuf.subarray(0, this.rxLen), this.rxLen);
        }
        this.rxState = 0;
        break;
      default:
        this.rxState = 0;
        break;
    }
  }

  async sendFrame(type, payload = []) {
    if (!this.isConnected || (!this.writer && !this.bleCharacteristic)) return false;
    const P = window.ConsoleApp.Protocol;
    const frame = new Uint8Array(5 + payload.length);
    frame[0] = P.HEADER_0;
    frame[1] = P.HEADER_1;
    frame[2] = type;
    frame[3] = payload.length;
    let xor = type ^ payload.length;
    for (let i = 0; i < payload.length; i++) {
      frame[4 + i] = payload[i];
      xor ^= payload[i];
    }
    frame[4 + payload.length] = xor;
    const characteristic = this.bleCharacteristic;
    if (!characteristic) {
      await this.writer.write(frame);
      return true;
    }

    const write = this.bleWrite.then(async () => {
      if (!this.isConnected || this.bleCharacteristic !== characteristic) return false;
      await characteristic.writeValueWithoutResponse(frame);
      return true;
    });
    this.bleWrite = write.catch(() => {});
    return write;
  }

  async connectBle() {
    const device = await navigator.bluetooth.requestDevice({
      acceptAllDevices: true,
      optionalServices: [HC08_SERVICE]
    }).catch((err) => {
      if (err.name === "NotFoundError") return null;
      throw err;
    });
    if (!device) return false;

    this.bleDevice = device;
    device.addEventListener("gattserverdisconnected", this.onBleDisconnect);
    const server = await device.gatt.connect();
    const service = await server.getPrimaryService(HC08_SERVICE);
    const characteristic = await service.getCharacteristic(HC08_CHARACTERISTIC);
    if (!characteristic.properties.notify || !characteristic.properties.writeWithoutResponse) {
      throw new Error("HC-08 FFE1 must support notifications and writes without response.");
    }

    this.bleCharacteristic = characteristic;
    characteristic.addEventListener("characteristicvaluechanged", this.onBleData);
    await characteristic.startNotifications();
    if (!server.connected || this.bleDevice !== device) throw new Error("HC-08 disconnected during setup.");
    return true;
  }

  async connect(baudRate, transport = "usb") {
    const isBle = transport === "ble";
    try {
      this.rxState = 0;
      if (isBle) {
        if (!await this.connectBle()) return false;
      } else {
        this.port = await navigator.serial.requestPort();
        await this.port.open({ baudRate: Number(baudRate) });
        this.writer = this.port.writable.getWriter();
        this.reader = this.port.readable.getReader();
      }
      this.isConnected = true;
      if (this.onStateChange) this.onStateChange(true);
      if (!isBle) this.readLoop();
      return true;
    } catch (err) {
      if (isBle || err.name !== "NotFoundError") {
        alert((isBle ? "Failed to connect to HC-08: " : "Failed to open serial port: ") + err.message);
      }
      await this.disconnect();
      return false;
    }
  }

  async readLoop() {
    try {
      while (this.port && this.port.readable && this.reader) {
        const { value, done } = await this.reader.read();
        if (done) break;
        if (value) {
          for (let i = 0; i < value.length; i++) {
            this.feedByte(value[i]);
          }
        }
      }
    } catch (err) {
      if (this.isConnected) console.error("Serial read error:", err);
    } finally {
      if (this.isConnected) await this.disconnect();
    }
  }

  async disconnect() {
    const wasConnected = this.isConnected;
    this.isConnected = false;
    this.bleCharacteristic?.removeEventListener("characteristicvaluechanged", this.onBleData);
    const device = this.bleDevice;
    this.bleDevice = null;
    this.bleCharacteristic = null;
    this.bleWrite = Promise.resolve();
    if (device) {
      device.removeEventListener("gattserverdisconnected", this.onBleDisconnect);
      if (device.gatt.connected) device.gatt.disconnect();
    }
    if (this.onStateChange && wasConnected) this.onStateChange(false);
    try { if (this.reader) { await this.reader.cancel(); this.reader.releaseLock(); } } catch (_) {}
    try { if (this.writer) { this.writer.releaseLock(); } } catch (_) {}
    try { if (this.port) { await this.port.close(); } } catch (_) {}
    this.reader = null;
    this.writer = null;
    this.port = null;
  }
};

window.ConsoleApp.CommandRequests = class CommandRequests {
  constructor(link) {
    this.link = link;
    this.pending = new Map();
    this.nextId = 0;
  }

  send(type, data, timeout = 1200) {
    const id = this.nextId = (this.nextId + 1) & 0xffff;
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => this.fail(id, "Device did not confirm", "TimeoutError"), timeout);
      this.pending.set(id, { type, timer, resolve, reject });
      this.link.sendFrame(type, [...data, id & 0xff, id >> 8]).then((sent) => {
        if (!sent) this.fail(id, "Command not sent");
      }, () => this.fail(id, "Command not sent"));
    });
  }

  accept(payload) {
    const view = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
    const id = view.getUint16(0, true);
    const request = this.pending.get(id);
    if (!request || request.type !== payload[2]) return;
    clearTimeout(request.timer);
    this.pending.delete(id);
    request.resolve({ code: payload[3], effective: view.getFloat32(4, true) });
  }

  fail(id, reason, name = "Error") {
    const request = this.pending.get(id);
    if (!request) return;
    clearTimeout(request.timer);
    this.pending.delete(id);
    request.reject(Object.assign(new Error(reason), {name}));
  }

  reset(reason) {
    for (const id of this.pending.keys()) this.fail(id, reason);
  }
};

window.ConsoleApp.ReporterInfo = {
  "1:1": {"name": "ERR_BAL_PITCH", "reason": "Pitch limit", "action": "Stop, check balance"},
  "1:2": {"name": "ERR_BAL_ROLL", "reason": "Roll limit", "action": "Stop, check turning"},
  "1:3": {"name": "EXC_BAL_ESTIMATOR", "reason": "Estimator fault", "action": "Stop, check sensors"},
  "1:4": {"name": "INV_BAL_INPUT", "reason": "Invalid input", "action": "Stop, inspect data"},
  "1:5": {"name": "INV_BAL_DATA", "reason": "Invalid sensor data", "action": "Stop, recalibrate"},
  "1:6": {"name": "ERR_BAL_IMU_TIMEOUT", "reason": "IMU data timeout", "action": "Stop, recalibrate"},
  "1:7": {"name": "ERR_BAL_CONTROL_TIMEOUT", "reason": "Control timeout", "action": "Stop, inspect tasks"},
  "1:8": {"name": "ERR_BAL_SAFETY_TIMEOUT", "reason": "Output timeout", "action": "Stop, inspect tasks"},
  "1:9": {"name": "INV_BAL_CONFIG", "reason": "Invalid gains", "action": "Stop, set gains"},
  "1:10": {"name": "ERR_BAL_CALC", "reason": "Control calc failed", "action": "Stop, inspect data"},
  "1:11": {"name": "ERR_BAL_MOTOR", "reason": "Motor output failed", "action": "Stop, check motors"},
  "1:12": {"name": "ERR_BAL_STOP", "reason": "Motor stop failed", "action": "Cut motor power"},
  "2:1": {"name": "ERR_EST_IMU_READ", "reason": "IMU read failed", "action": "Stop, check IMU"},
  "2:2": {"name": "ERR_EST_IMU_TIMEOUT", "reason": "IMU read timeout", "action": "Stop, recalibrate"},
  "2:3": {"name": "ERR_EST_IMU_START", "reason": "IMU request failed", "action": "Stop, check IMU"},
  "2:4": {"name": "ERR_EST_IMU_RESET", "reason": "IMU reset failed", "action": "Stop, check IMU"},
  "2:5": {"name": "ERR_EST_ENCODER", "reason": "Encoder failed", "action": "Stop, check encoder"},
  "2:6": {"name": "ERR_EST_ODOMETRY", "reason": "Odometry failed", "action": "Stop, check config"},
  "3:1": {"name": "ERR_ATT_UPDATE", "reason": "Attitude failed", "action": "Stop, inspect IMU"},
  "4:1": {"name": "ERR_HOLD_CALC", "reason": "Hold calc failed", "action": "Stop, check gains"},
  "4:2": {"name": "ERR_HOLD_COMMAND", "reason": "Hold command failed", "action": "Stop, inspect data"},
  "5:1": {"name": "ERR_L1_BALANCE", "reason": "Balance fault", "action": "Stop, check details"},
  "5:2": {"name": "EXC_L1_GREY", "reason": "Grey data exception", "action": "Stop, check grey"},
  "5:3": {"name": "ERR_L1_ENTRY", "reason": "Missed arc entry", "action": "Stop, check track"},
  "5:4": {"name": "EXC_L1_EXIT", "reason": "Arc exit exception", "action": "Stop, check track"},
  "5:5": {"name": "ERR_L1_TIMEOUT", "reason": "Task time limit", "action": "Stop, return to A"},
  "5:6": {"name": "ERR_L1_GOAL", "reason": "Goal error too big", "action": "Stop, check odo"},
  "5:7": {"name": "ERR_L1_STEERING", "reason": "Steering failed", "action": "Stop, check gains"},
  "5:8": {"name": "ERR_L1_HOLD", "reason": "Hold calc failed", "action": "Stop, check gains"},
  "5:9": {"name": "ERR_L1_COMMAND", "reason": "Command failed", "action": "Stop, check details"},
  "6:1": {"name": "ERR_L2_BALANCE", "reason": "Balance fault", "action": "Stop, check details"},
  "6:2": {"name": "EXC_L2_GREY", "reason": "Grey data exception", "action": "Stop, check grey"},
  "6:3": {"name": "ERR_L2_ENTRY", "reason": "Missed arc entry", "action": "Stop, check track"},
  "6:4": {"name": "EXC_L2_EXIT", "reason": "Arc exit exception", "action": "Stop, check track"},
  "6:5": {"name": "ERR_L2_TIMEOUT", "reason": "Task time limit", "action": "Stop, return to A"},
  "6:6": {"name": "ERR_L2_ALIGN_TIMEOUT", "reason": "Align time limit", "action": "Stop, check turning"},
  "6:7": {"name": "ERR_L2_GOAL", "reason": "Goal error too big", "action": "Stop, check odo"},
  "6:8": {"name": "ERR_L2_NAVIGATION", "reason": "Navigation failed", "action": "Stop, inspect data"},
  "6:9": {"name": "ERR_L2_STEERING", "reason": "Steering failed", "action": "Stop, check gains"},
  "6:10": {"name": "ERR_L2_HOLD", "reason": "Hold calc failed", "action": "Stop, check gains"},
  "6:11": {"name": "ERR_L2_COMMAND", "reason": "Command failed", "action": "Stop, check details"},
  "7:1": {"name": "ERR_RPL_NO_PATH", "reason": "No recorded path", "action": "Record a valid path"},
  "7:2": {"name": "ERR_RPL_BALANCE", "reason": "Balance fault", "action": "Stop, check details"},
  "7:3": {"name": "ERR_RPL_OFF_PATH", "reason": "Off recorded path", "action": "Stop, align at A"},
  "7:4": {"name": "ERR_RPL_TIMEOUT", "reason": "Replay time limit", "action": "Stop, return to A"},
  "7:5": {"name": "ERR_RPL_FLASH", "reason": "Path storage failed", "action": "Stop, retry storage"},
  "7:6": {"name": "ERR_RPL_FULL", "reason": "Path buffer full", "action": "Record shorter path"},
  "7:7": {"name": "EXC_RPL_RECORD", "reason": "Record interrupted", "action": "Stop, check sensors"},
  "7:8": {"name": "INV_RPL_PATH", "reason": "Invalid path", "action": "Record a new path"},
  "7:9": {"name": "ERR_RPL_GOAL", "reason": "Goal error too big", "action": "Stop, check odo"},
  "7:10": {"name": "ERR_RPL_NAVIGATION", "reason": "Navigation failed", "action": "Stop, inspect data"},
  "7:11": {"name": "ERR_RPL_FOLLOW", "reason": "Path follow failed", "action": "Stop, check path"},
  "7:12": {"name": "ERR_RPL_STEERING", "reason": "Steering failed", "action": "Stop, check gains"},
  "7:13": {"name": "ERR_RPL_HOLD", "reason": "Hold calc failed", "action": "Stop, check gains"},
  "7:14": {"name": "ERR_RPL_COMMAND", "reason": "Command failed", "action": "Stop, check details"},
  "7:15": {"name": "ERR_RPL_COAST", "reason": "Record coast failed", "action": "Stop, check motors"},
  "7:16": {"name": "ERR_RPL_RECORD_TIMEOUT", "reason": "Record gap timeout", "action": "Stop, inspect tasks"},
  "7:17": {"name": "INV_RPL_REVERSE", "reason": "Reverse in record", "action": "Record forward only"},
  "7:18": {"name": "INV_RPL_TILT", "reason": "Record tilt limit", "action": "Record upright"},
  "7:19": {"name": "INV_RPL_DATA", "reason": "Invalid record data", "action": "Stop, check sensors"},
  "7:20": {"name": "INV_RPL_STATE", "reason": "Bad recording state", "action": "Stop, record again"},
  "8:1": {"name": "ERR_REM_BALANCE", "reason": "Balance fault", "action": "Stop, check details"},
  "8:2": {"name": "ERR_REM_STEERING", "reason": "Steering failed", "action": "Stop, check gains"},
  "8:3": {"name": "ERR_REM_HOLD", "reason": "Hold calc failed", "action": "Stop, check gains"},
  "8:4": {"name": "ERR_REM_COMMAND", "reason": "Command failed", "action": "Stop, check details"},
  "9:1": {"name": "ERR_STORE_WRITE", "reason": "Flash write failed", "action": "Stop, retry storage"},
  "9:2": {"name": "ERR_STORE_ERASE", "reason": "Flash erase failed", "action": "Stop, retry storage"},
  "9:3": {"name": "INV_STORE_DATA", "reason": "Invalid stored data", "action": "Check or save again"},
  "10:1": {"name": "ERR_CAL_RECOVER", "reason": "IMU recovery failed", "action": "Stop, check IMU"},
  "10:2": {"name": "ERR_CAL_TIMEOUT", "reason": "Calibration timeout", "action": "Keep still, retry"},
  "10:3": {"name": "EXC_CAL_ABORT", "reason": "Calibration aborted", "action": "Stop, check sensors"},
  "11:1": {"name": "ERR_SYS_HARDWARE_INIT", "reason": "Hardware init fail", "action": "Check hardware"},
  "11:2": {"name": "ERR_SYS_MODULE_INIT", "reason": "Module init failed", "action": "Check module setup"},
  "11:3": {"name": "ERR_SYS_TASK_REGISTER", "reason": "Task register fail", "action": "Check task capacity"}
};

window.ConsoleApp.DecodeReporter = function(payload) {
  if (payload.byteLength !== 56) return null;
  const view = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
  const info = window.ConsoleApp.ReporterInfo[`${payload[0]}:${payload[1]}`];
  return {
    source: payload[0], code: payload[1], mode: payload[2],
    hasError: (payload[3] & 1) !== 0, hasSnapshot: (payload[3] & 2) !== 0,
    tick: view.getUint32(4, true), sequence: view.getUint32(8, true),
    type: payload[12], state: payload[13], detail: payload[14],
    isDataValid: (payload[15] & 1) !== 0, motorFlags: payload[15] >> 1,
    values: Array.from({length: 7}, (_, i) => view.getFloat32(16 + i * 4, true)),
    pointCount: view.getUint16(44, true),
    attitudeAgeMs: view.getUint32(48, true), outputAgeMs: view.getUint32(52, true),
    name: info?.name || "EXC_SYS_UNKNOWN",
    reason: info?.reason || "Unknown error", action: info?.action || "Stop, check details"
  };
};
