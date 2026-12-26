(() => {
  const { Protocol, SerialLink, OLEDDisplay, LocalOLEDMenu, WaveformScope, Attitude2DHUD, Attitude3DHUD, GreyscalePanel, RemotePad } = window.ConsoleApp;

  const connectBtn = document.getElementById("connectBtn");
  const remotePadBtn = document.getElementById("remotePadBtn");
  const padSource = document.getElementById("padSource");
  const estopBtn = document.getElementById("estopBtn");
  const syncBtn = document.getElementById("syncBtn");
  const clearBtn = document.getElementById("clearBtn");
  const oledPanelTitle = document.getElementById("oledPanelTitle");
  const verifyOLEDButton = document.getElementById("verifyOLEDButton");
  const alignOLEDButton = document.getElementById("alignOLEDButton");
  const oledVerifyStatus = document.getElementById("oledVerifyStatus");
  const attitudePreview = document.getElementById("attitudePreview");
  const hardwarePreview = document.getElementById("hardwarePreview");
  const pidApplyBtn = document.getElementById("pidApplyBtn");
  const pidSaveBtn = document.getElementById("pidSaveBtn");
  const pidExportBtn = document.getElementById("pidExportBtn");
  const pidExportVer = document.getElementById("pidExportVer");
  const pidImportBtn = document.getElementById("pidImportBtn");
  const pidImportFile = document.getElementById("pidImportFile");
  const pidSaveStatus = document.getElementById("pidSaveStatus");
  const pidStorageState = document.getElementById("pidStorageState");
  const modeState = document.getElementById("modeState");
  const pathState = document.getElementById("pathState");
  const reporterState = document.getElementById("reporterState");
  const reporterReason = document.getElementById("reporterReason");
  const reporterAction = document.getElementById("reporterAction");
  const reporterSnapshot = document.getElementById("reporterSnapshot");
  const commandStatus = document.getElementById("commandStatus");
  const recordBtn = document.getElementById("recordBtn");
  const cmdStartBtn = document.getElementById("cmdStartBtn");
  const cmdStopBtn = document.getElementById("cmdStopBtn");
  const cmdCalibBtn = document.getElementById("cmdCalibBtn");
  const pidRows = Array.from(document.querySelectorAll(".pid-row"));
  const baudSelect = document.getElementById("baudSelect");
  const transportSelect = document.getElementById("transportSelect");
  const colorSelect = document.getElementById("colorSelect");
  const statusBadge = document.getElementById("statusBadge");
  const statusDot = document.getElementById("statusDot");
  const statusText = document.getElementById("statusText");
  const statsText = document.getElementById("statsText");
  const rxPagesVal = document.getElementById("rxPagesVal");
  const txKeysVal = document.getElementById("txKeysVal");
  const apiWarn = document.getElementById("apiWarn");
  const keyButtons = Array.from(document.querySelectorAll(".key-btn"));
  const hwEntries = Array.from(document.querySelectorAll(".hw-cell"), (cell) => ({
    cell,
    bits: cell.dataset.hw.split(" ").map(Number),
    labels: cell.dataset.hwLabels?.split(" "),
  }));
  const hwCount = hwEntries.reduce((count, { bits }) => count + bits.length, 0);
  const mpuHwCell = document.getElementById("mpuHwCell");
  const mpuModal = document.getElementById("mpuModal");
  const mpuModalClose = document.getElementById("mpuModalClose");
  const greyscaleHwCell = document.getElementById("greyscaleHwCell");
  const greyscaleModal = document.getElementById("greyscaleModal");
  const greyscaleModalClose = document.getElementById("greyscaleModalClose");
  const mpuIdVal = document.getElementById("mpuIdVal");
  const mpuDiagVal = document.getElementById("mpuDiagVal");
  const hwSummary = document.getElementById("hwSummary");
  const balanceStateTag = document.getElementById("balanceStateTag");
  const estimatorStateVal = document.getElementById("estimatorStateVal");
  const balanceSysVal = document.getElementById("balanceSysVal");
  const posHoldStateVal = document.getElementById("posHoldStateVal");
  const steeringStateVal = document.getElementById("steeringStateVal");
  const tasksRowKey = document.getElementById("tasksRowKey");
  const tasksCountVal = document.getElementById("tasksCountVal");
  const tasksModal = document.getElementById("tasksModal");
  const tasksModalClose = document.getElementById("tasksModalClose");
  const tasksTableBody = document.getElementById("tasksTableBody");
  const tasksModalSummary = document.getElementById("tasksModalSummary");
  const tasksTiming = document.getElementById("tasksTiming");
  const remoteModal = document.getElementById("remoteModal");
  const remoteModalClose = document.getElementById("remoteModalClose");
  const calStateVal = document.getElementById("calStateVal");
  const led1Sq = document.getElementById("led1Sq");
  const led2Sq = document.getElementById("led2Sq");
  const indLed = document.getElementById("indLed");
  const outEnLed = document.getElementById("outEnLed");
  const pitchVal = document.getElementById("pitchVal");
  const rollVal = document.getElementById("rollVal");
  const rateVal = document.getElementById("rateVal");
  const targetPitchVal = document.getElementById("targetPitchVal");
  const scopeStatus = document.getElementById("scopeStatus");
  const csvBtn = document.getElementById("csvBtn");
  const groupButtons = Array.from(document.querySelectorAll(".btn-tab[data-group]"));
  const editorGroupSelect = document.getElementById("editorGroupSelect");
  const pidGroupRows = Array.from(document.querySelectorAll(".pid-group-row"));
  const freezeBtn = document.getElementById("freezeBtn");
  const clearScopeBtn = document.getElementById("clearScopeBtn");

  const RAD_TO_DEG = 180 / Math.PI;
  const BALANCE_STATES = ["STOPPED", "WAITING", "RUNNING", "FAULT"];
  const TASK_NAMES = [
    "KeyScanTask",
    "OLEDRefreshTask",
    "GreyscaleTask",
    "EstimatorTask",
    "BalanceTask",
    "LogicHoldTask",
    "LogicLoop1Task",
    "MenuTask",
    "ConsoleTask",
    "IndicatorStop",
    "LogicLoop2Task",
    "LogicReplayTask",
    "LogicRemoteTask",
    "WatchdogTask"
  ];

  let rxPages = 0;
  let txKeys = 0;
  const MODE_NAMES = ["", "HOLD", "SINGLE LOOP", "FIGURE EIGHT", "REPLAY", "REMOTE"];
  const MODE_PHASES = [
    [], BALANCE_STATES,
    ["IDLE","WAITING","READY","AB","BC","CD","DA","STOPPING","FINISHED","FAULT"],
    ["IDLE","WAITING","READY","ALIGN A","AC","ALIGN C","CB","ALIGN B","BD","ALIGN D","DA","STOPPING","FINISHED","FAULT"],
    ["IDLE","RECORDING","WAITING","READY","REPLAYING","STOPPING","FINISHED","FAULT","TURNING"],
    ["IDLE","WAITING","RUNNING","FAULT"]
  ];
  const RESULT_ERRORS = ["", "Invalid value or command", "Current state blocks this command", "Select a mode", "Device could not start or complete this action", "Flash write failed", "No valid path"];
  const LINK_TIMEOUT_MS = 1000;
  let lastTelemetryAt = null;
  let lastDeviceTick = null;
  let lastSeq = null;
  let deviceElapsedMs = 0;
  let hasProtocol = false;
  let commandSequence = 0;
  let deviceStatus = null;
  let canWrite = false;
  let isFresh = false;
  let legacyTimeOrigin = performance.now();
  let isRemoteMode = false;
  let latestFilter = null;
  let latestFilterExtra = null;
  let latestGoal = null;
  let latestReport = null;

  function openMpuModal() {
    mpuModal.classList.add("open");
    requestAnimationFrame(() => attitude2d.render());
  }

  function closeMpuModal() {
    mpuModal.classList.remove("open");
  }

  function openGreyscaleModal() {
    greyscaleModal.classList.add("open");
  }

  function closeGreyscaleModal() {
    greyscaleModal.classList.remove("open");
  }

  function openTasksModal() {
    tasksModal.classList.add("open");
  }

  function closeTasksModal() {
    tasksModal.classList.remove("open");
  }

  function openRemoteModal() {
    if (!canWrite || !isRemoteMode) return;
    remoteModal.classList.add("open");
    remotePad.open();
  }

  function closeRemoteModal() {
    remoteModal.classList.remove("open");
    remotePad.close();
  }

  function resetTasksUI() {
    tasksCountVal.textContent = "-- / 15";
    tasksModalSummary.textContent = "ACTIVE: -- / 15";
    tasksTableBody.innerHTML = '<tr><td colspan="6" class="tasks-empty">OFFLINE (AWAITING 0x06 FRAME)</td></tr>';
    tasksTiming.textContent = "";
  }

  function resetHardwareUI() {
    isRemoteMode = false;
    remotePadBtn.disabled = true;
    closeRemoteModal();
    greyscalePanel.reset();
    resetTasksUI();
    hwEntries.forEach(({ cell }) => {
      cell.classList.remove("pass", "fail");
      cell.querySelector(".hw-txt").textContent = "--";
      cell.querySelector(".led-sq").className = "led-sq";
    });
    hwSummary.textContent = `INIT: --/${hwCount}`;
    mpuIdVal.textContent = "--";
    mpuDiagVal.textContent = "--";
    for (const value of [pitchVal, rollVal, rateVal, targetPitchVal]) value.textContent = "--";
    attitude2d.setPitch(0);
    estimatorStateVal.textContent = "STANDBY";
    balanceSysVal.textContent = "—";
    posHoldStateVal.textContent = "IDLE";
    steeringStateVal.textContent = "IDLE";
    calStateVal.textContent = "--";
    led1Sq.className = "led-sq";
    led2Sq.className = "led-sq";
    indLed.className = "led-sq";
    outEnLed.className = "led-sq";
    balanceStateTag.textContent = "—";
  }

  function updateHardwareUI(mask, mpuDiag, mpuWhoAmI) {
    let passCount = 0;
    hwEntries.forEach(({ cell, bits, labels }) => {
      const failedBits = bits.filter((bit) => (mask & (1 << bit)) === 0);
      const isInit = failedBits.length === 0;
      let status = isInit ? "PASS" : "FAIL";
      if (!isInit && labels) {
        const failedLabels = failedBits.map((bit) => labels[bits.indexOf(bit)]);
        status = `FAIL (${failedLabels.join(", ")})`;
      }
      cell.classList.toggle("pass", isInit);
      cell.classList.toggle("fail", !isInit);
      cell.querySelector(".hw-txt").textContent = status;
      cell.querySelector(".led-sq").className = isInit ? "led-sq ok" : "led-sq err";
      passCount += bits.length - failedBits.length;
    });
    const hex = "0x" + mpuWhoAmI.toString(16).toUpperCase().padStart(2, "0");
    const diagNames = ["OK", "NO_ACK", "ADDR_0x69", "BAD_ID", "CFG_ERR"];
    mpuIdVal.textContent = hex;
    mpuDiagVal.textContent = diagNames[mpuDiag] || String(mpuDiag);
    hwSummary.textContent = `INIT: ${passCount}/${hwCount}`;
  }

  function updateStats() {
    rxPagesVal.textContent = String(rxPages);
    txKeysVal.textContent = String(txKeys);
    const linkState = statusText.textContent;
    statsText.textContent = `LINK: ${linkState} · PROTO: 0xAA55 · RX: ${rxPages} PAGES · TX: ${txKeys} KEYS`;
  }

  const oled = new OLEDDisplay(document.getElementById("oled"), updateStats);
  const oledMenu = new LocalOLEDMenu((slot) => {
    const row = pidRows.find((item) => Number(item.dataset.slot) === slot);
    if (!isPidReady || !row || !hasParameter(row)) return null;
    return {
      value: Number(row.dataset.deviceValue),
      step: Number(row.dataset.step),
      min: Number(row.dataset.min),
      max: Number(row.dataset.max),
    };
  });
  let oledCheckSequence = 0;
  let pendingOLEDCheck = null;

  function updateOLEDControls() {
    const isMirror = transportSelect.value === "usb";
    const isReady = isMirror ? oled.mirrorPages === 255 : oled.menu !== null;
    verifyOLEDButton.disabled = !canWrite || !isReady || pendingOLEDCheck !== null;
    alignOLEDButton.hidden = isMirror;
    alignOLEDButton.disabled = isMirror || verifyOLEDButton.disabled;
    clearBtn.disabled = !isMirror;
    keyButtons.forEach((btn) => { btn.disabled = !link.isConnected || !canWrite || pendingOLEDCheck?.align === true; });
  }

  function showOLEDResult(message, isError = false) {
    oledVerifyStatus.textContent = message;
    oledVerifyStatus.title = message;
    oledVerifyStatus.classList.toggle("error", isError);
  }

  function resetOLEDSession() {
    if (pendingOLEDCheck) clearTimeout(pendingOLEDCheck.timer);
    pendingOLEDCheck = null;
    const isMirror = transportSelect.value === "usb";
    oledPanelTitle.textContent = isMirror ? "[06] OLED MIRROR // INPUT" : "[06] OLED LOCAL // INPUT";
    oledMenu.reset();
    oled.showMenu(!isMirror && link.isConnected ? oledMenu.view() : null);
    oled.resetMirror();
    showOLEDResult("");
  }

  function finishOLEDRequest(id, message, isError = false) {
    if (pendingOLEDCheck?.id !== id) return;
    clearTimeout(pendingOLEDCheck.timer);
    pendingOLEDCheck = null;
    showOLEDResult(message, isError);
    updateOLEDControls();
  }

  function finishOLEDCheck(id, differences) {
    finishOLEDRequest(id, differences.length ? `OLED MISMATCH · ${differences.join(" · ")}` : "MATCH", differences.length > 0);
  }

  async function requestOLED(align) {
    if ((align ? alignOLEDButton : verifyOLEDButton).disabled) return;
    oledCheckSequence = oledCheckSequence % 255 + 1;
    const id = oledCheckSequence;
    const name = align ? "ALIGN" : "VERIFY";
    const timeout = () => finishOLEDRequest(id, `${name} TIMEOUT · No reply`, true);
    pendingOLEDCheck = {id, align, menu: oled.menu, timer: setTimeout(timeout, 3000)};
    showOLEDResult(align ? "ALIGNING…" : "VERIFYING…");
    updateOLEDControls();
    try {
      const payload = align ? [id, Protocol.MENU_ALIGN] : [id];
      if (!await link.sendFrame(Protocol.FRAME_MENU_REQUEST, payload)) finishOLEDRequest(id, `${name} NOT SENT`, true);
    } catch {
      finishOLEDRequest(id, `${name} NOT SENT`, true);
    }
  }

  function alignOLED(id, menu) {
    if (menu.kind === 2 || menu.isEditing) {
      finishOLEDRequest(id, menu.kind === 2 ? "EXIT CAR POPUP FIRST" : "EXIT CAR EDITING FIRST", true);
      return;
    }
    if (!oledMenu.align(menu)) {
      finishOLEDRequest(id, "ALIGN FAILED · Unknown menu", true);
      return;
    }
    oled.showMenu(oledMenu.view());
    finishOLEDRequest(id, "ALIGNED");
  }

  const scope = new WaveformScope(document.getElementById("scope"), document.getElementById("scopeLegend"), scopeStatus);
  const attitude2d = new Attitude2DHUD(document.getElementById("attitude"));
  const attitude3d = new Attitude3DHUD(document.getElementById("attitude3d"));
  const greyscalePanel = new GreyscalePanel(document.getElementById("gsBars"), {
    bus: document.getElementById("gsBusVal"),
    state: document.getElementById("gsStateVal"),
    version: document.getElementById("gsVerVal"),
    norm: document.getElementById("gsNormVal"),
    digital: document.getElementById("gsDigVal"),
    error: document.getElementById("gsErrVal")
  });
  const remotePad = new RemotePad({
    leftPad: document.getElementById("leftStickPad"),
    leftKnob: document.getElementById("leftStickKnob"),
    rightPad: document.getElementById("rightStickPad"),
    rightKnob: document.getElementById("rightStickKnob"),
    thrVal: document.getElementById("padThrVal"),
    turnVal: document.getElementById("padTurnVal"),
    hornBtn: document.getElementById("padHornBtn")
  }, sendRemote);

  function handleTelemetry(payload, len) {
    const view = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
    const isExt = len >= 63;
    const versioned = len === Protocol.TELEMETRY_SIZE && payload[63] === Protocol.VERSION;
    let missing = 0;
    let deviceTick = null;
    let seq = null;
    if (versioned) {
      deviceTick = view.getUint32(64, true);
      seq = view.getUint32(68, true);
      if (lastSeq !== null) {
        const tickDelta = (deviceTick - lastDeviceTick) >>> 0;
        const seqDelta = (seq - lastSeq) >>> 0;
        if (tickDelta >= 0x80000000 || seqDelta >= 0x80000000) {
          resetDeviceSession("Device restarted");
        } else if (!seqDelta) {
          return;
        } else {
          deviceElapsedMs += tickDelta;
          missing = seqDelta - 1;
        }
      } else {
        scope.clear();
      }
      lastSeq = seq;
      lastDeviceTick = deviceTick;
      const flags = payload[80];
      deviceStatus = {
        mode: payload[72], phase: payload[73], error: payload[74],
        lap: payload[75], laps: payload[76], path: payload[77],
        points: view.getUint16(78, true), canStart: (flags & 1) !== 0,
        active: (flags & 2) !== 0, pathSaved: (flags & 4) !== 0,
        storage: (flags >> 3) & 3
      };
    } else if (hasProtocol) {
      resetDeviceSession("Device restarted or protocol changed");
      requestSync();
    }
    hasProtocol = versioned;
    lastTelemetryAt = performance.now();
    const targetPitchDeg = view.getFloat32(0, true) * RAD_TO_DEG;
    const currentPitchDeg = view.getFloat32(4, true) * RAD_TO_DEG;
    const pitchRateDeg = view.getFloat32(8, true) * RAD_TO_DEG;
    const rollDeg = view.getFloat32(12, true) * RAD_TO_DEG;
    const targetSpeed = view.getFloat32(16, true);
    const currentSpeed = view.getFloat32(20, true);
    const leftSpeed = view.getFloat32(24, true);
    const rightSpeed = view.getFloat32(28, true);
    const targetPos = view.getFloat32(32, true);
    const currentPos = view.getFloat32(36, true);
    const balanceDuty = view.getFloat32(40, true);
    const yawDeg = isExt ? view.getFloat32(44, true) * RAD_TO_DEG : 0;
    const yawRateDeg = isExt ? view.getFloat32(48, true) * RAD_TO_DEG : 0;
    const steeringDuty = isExt ? view.getFloat32(52, true) : 0;
    const linePos = isExt ? view.getFloat32(56, true) : 0;
    const flags = isExt ? payload[60] : payload[44];
    const balState = isExt ? payload[61] : payload[45];
    const ioFlags = isExt ? payload[62] : 0;

    const isEstReady = (flags & (1 << 0)) !== 0;
    const isEstFault = (flags & (1 << 1)) !== 0;
    const isCalibrated = (flags & (1 << 2)) !== 0;
    const isAttValid = (flags & (1 << 3)) !== 0;
    const isOutEnabled = (flags & (1 << 4)) !== 0;
    const isPosHoldActive = (flags & (1 << 5)) !== 0;
    const isSteeringActive = (flags & (1 << 6)) !== 0;
    const isIndActive = (flags & (1 << 7)) !== 0;
    const isLed1On = (ioFlags & (1 << 0)) !== 0;
    const isLed2On = (ioFlags & (1 << 1)) !== 0;
    isRemoteMode = (ioFlags & (1 << 2)) !== 0;
    const remoteSource = (ioFlags >> 3) & 3;
    const sourceLabel = ["CONTROL IDLE", "WEB IN CONTROL", "BLUETOOTH IN CONTROL"][remoteSource] || "";
    if (padSource.textContent !== sourceLabel) padSource.textContent = sourceLabel;
    if (deviceStatus) {
      deviceStatus.canCalibrate = balState === 0 && deviceStatus.path !== 1;
    }
    refreshConnection();
    if ((!canWrite || !isRemoteMode) && remotePad.isOpen) closeRemoteModal();

    if (!isEstReady) estimatorStateVal.textContent = "OFF";
    else if (isEstFault) estimatorStateVal.textContent = "FAULT";
    else if (!isCalibrated) estimatorStateVal.textContent = "CALIBRATING";
    else if (isAttValid) estimatorStateVal.textContent = "READY";
    else estimatorStateVal.textContent = "WAIT";

    const balLabel = BALANCE_STATES[balState] || "UNKNOWN";
    calStateVal.textContent = isCalibrated ? "DONE" : "BUSY";
    led1Sq.className = (isLed1On || isIndActive) ? "led-sq on" : "led-sq";
    led2Sq.className = isLed2On ? "led-sq on" : "led-sq";
    indLed.className = isIndActive ? "led-sq on" : "led-sq";
    outEnLed.className = isOutEnabled ? "led-sq ok" : "led-sq";
    balanceStateTag.textContent = balLabel;
    balanceSysVal.textContent = balLabel;
    posHoldStateVal.textContent = isPosHoldActive ? "ACTIVE" : "IDLE";
    steeringStateVal.textContent = isSteeringActive ? "ACTIVE" : "IDLE";

    pitchVal.textContent = `${currentPitchDeg.toFixed(2)}°`;
    rollVal.textContent = `${rollDeg.toFixed(2)}°`;
    rateVal.textContent = `${pitchRateDeg.toFixed(1)}°/s`;
    targetPitchVal.textContent = `${targetPitchDeg.toFixed(2)}°`;

    if (transportSelect.value !== "ble") {
      attitude3d.setAttitude(currentPitchDeg, rollDeg, yawDeg);
    }
    if (mpuModal.classList.contains("open")) {
      attitude2d.setPitch(currentPitchDeg);
    }
    const analysisSample = {
      t: versioned ? deviceElapsedMs / 1000 : (performance.now() - legacyTimeOrigin) / 1000,
      deviceTick, seq, missing,
      flags, balState, ioFlags,
      mode: deviceStatus?.mode, phase: deviceStatus?.phase, error: deviceStatus?.error,
      lap: deviceStatus?.lap,
      targetPitchDeg,
      currentPitchDeg,
      rollDeg,
      rawPitchDeg: latestFilter && latestFilter.isValid ? latestFilter.rawPitchDeg : NaN,
      compPitchDeg: latestFilter && latestFilter.isValid ? latestFilter.compPitchDeg : currentPitchDeg,
      kalmanPitchDeg: latestFilter && latestFilter.isKalmanValid ? latestFilter.kalmanPitchDeg : NaN,
      kalmanValid: Boolean(latestFilter && latestFilter.isKalmanValid),
      mahonyRollDeg: latestFilterExtra?.isMahonyValid ? latestFilterExtra.mahonyRollDeg : NaN,
      mahonyPitchDeg: latestFilterExtra?.isMahonyValid ? latestFilterExtra.mahonyPitchDeg : NaN,
      mahonyYawDeg: latestFilterExtra?.isMahonyValid ? latestFilterExtra.mahonyYawDeg : NaN,
      mahonyValid: Boolean(latestFilterExtra?.isMahonyValid),
      filteredPitchRateDeg: latestFilterExtra?.isPitchRateValid ? latestFilterExtra.filteredPitchRateDeg : NaN,
      pitchRateValid: Boolean(latestFilterExtra?.isPitchRateValid),
      pitchRateDeg,
      targetSpeed,
      currentSpeed,
      leftSpeed,
      rightSpeed,
      targetPos: isRemoteMode && !isPosHoldActive ? NaN : targetPos,
      currentPos,
      balanceDuty,
      yawDeg,
      yawRateDeg,
      steeringDuty,
      linePos
    };
    scope.pushSample(analysisSample);
    autoPid.onTelemetry(analysisSample);
    updateRecordingButtons();
  }

  let isPidReady = false;
  let isApplying = false;
  let isSaving = false;
  let parameterBytes = 0;
  const drafts = new Map();

  function hasParameter(row) {
    return (Number(row.dataset.slot) + 1) * 4 <= parameterBytes;
  }

  function updateEditor() {
    const editable = canWrite && isPidReady;
    pidApplyBtn.disabled = !editable || isApplying || isSaving ||
      !pidRows.some((row) => hasParameter(row) && drafts.has(row) && !row.classList.contains("hidden"));
    pidSaveBtn.disabled = !editable || isApplying || isSaving || pidRows.some(row => hasParameter(row) && drafts.has(row));
    pidSaveBtn.title = drafts.size ? "Apply local drafts first" : "Save applied parameters to Flash while stopped";
    const exportDisabled = !isPidReady || isApplying || isSaving;
    pidExportBtn.disabled = exportDisabled;
    if (pidExportVer) pidExportVer.disabled = exportDisabled;
    pidImportBtn.disabled = !editable || isApplying || isSaving;
    for (const row of pidRows) {
      const disabled = !editable || isSaving || !hasParameter(row);
      row.querySelector(".pid-input").disabled = disabled;
      row.querySelectorAll(".step-btn").forEach((button) => { button.disabled = disabled; });
    }
  }

  function showEffective(row, value) {
    if (!Number.isFinite(value)) return;
    const input = row.querySelector(".pid-input");
    input.title = `Device value: ${value.toFixed(3)}`;
    row.dataset.deviceValue = String(value);
    if (!drafts.has(row)) input.value = value.toFixed(3);
  }

  let pendingPidReadback = null;
  function handlePID(payload) {
    const view = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
    const needsRefresh = !isPidReady || parameterBytes !== payload.byteLength;
    parameterBytes = payload.byteLength;
    for (const row of pidRows) {
      if (hasParameter(row)) {
        showEffective(row, view.getFloat32(Number(row.dataset.slot) * 4, true));
      } else {
        delete row.dataset.deviceValue;
        const input = row.querySelector(".pid-input");
        input.title = "Not available in this firmware version";
        if (!drafts.has(row)) input.value = "—";
      }
    }
    if (needsRefresh) {
      isPidReady = true;
      updateEditor();
    }
    pendingPidReadback?.(true);
    if (link.isConnected && transportSelect.value === "ble") oled.showMenu(oledMenu.view());
  }

  function handleTasks(payload, len) {
    if (len < 3) return;
    const totalCount = payload[0];
    const maxTasks = payload[1] || 15;
    const entryCount = payload[2];
    const lateOffset = 3 + entryCount * 13;
    const statsOffset = lateOffset + entryCount * 2;
    const hasTiming = len >= statsOffset + 26;
    if (len < lateOffset) return;

    tasksCountVal.textContent = `${totalCount} / ${maxTasks}`;
    tasksModalSummary.textContent = `ACTIVE: ${totalCount} / ${maxTasks}`;

    const view = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
    if (hasTiming) {
      const readCount = (offset) => view.getUint32(statsOffset + offset, true);
      const formatAge = (offset) => {
        const age = view.getUint16(statsOffset + offset, true);
        return age === 0xFFFF ? "—" : `${age} ms`;
      };
      const motorPeriod = readCount(0) ? `${readCount(0)} / ${readCount(4)} µs` : "—";
      tasksTiming.textContent = `PWM last / max ${motorPeriod} · IMU ${formatAge(20)} (max at output ${formatAge(24)}) · Grey ${formatAge(22)} · UART RX drops USB ${readCount(8)} / BT ${readCount(16)} · USB TX rejected ${readCount(12)}`;
    } else {
      tasksTiming.textContent = "";
    }

    if (entryCount === 0) {
      tasksTableBody.innerHTML = '<tr><td colspan="6" class="tasks-empty">NO ACTIVE TASKS</td></tr>';
      return;
    }
    let html = "";
    for (let i = 0; i < entryCount; i++) {
      const base = 3 + i * 13;
      const taskId = payload[base];
      const periodMs = view.getUint16(base + 1, true);
      const maxUs = view.getUint16(base + 3, true);
      const missed = view.getUint32(base + 5, true);
      const runs = view.getUint32(base + 9, true);
      const name = TASK_NAMES[taskId] || `Task#${taskId}`;
      const missedCls = missed > 0 ? ' class="tasks-warn"' : "";
      const lateness = hasTiming ? `${view.getUint16(lateOffset + i * 2, true)} ms` : "—";
      html += `<tr><td>${name}</td><td>${periodMs} ms</td><td>${maxUs} us</td><td>${lateness}</td><td${missedCls}>${missed}</td><td>${runs}</td></tr>`;
    }
    tasksTableBody.innerHTML = html;
  }

  function handleFrame(type, payload, len) {
    if (type === Protocol.FRAME_RESULT && len === 8) {
      requests.accept(payload);
      return;
    }
    if (type === Protocol.FRAME_OLED_PAGE && len === oled.width + 1) {
      if (transportSelect.value === "ble") return;
      if (oled.updatePage(payload[0], payload.subarray(1))) {
        rxPages++;
        updateOLEDControls();
      }
      return;
    }
    if (type === Protocol.FRAME_MENU && transportSelect.value === "ble") {
      const request = pendingOLEDCheck;
      if (request && request.id === payload[0]) {
        const menu = OLEDDisplay.readMenu(payload, request.align);
        if (!menu) return;
        if (request.align) alignOLED(request.id, menu);
        else finishOLEDCheck(request.id, OLEDDisplay.menuDifferences(request.menu, menu));
      }
      return;
    }
    if (type === Protocol.FRAME_OLED_CHECK && transportSelect.value === "usb" && len === 1 + oled.pages * 4) {
      if (pendingOLEDCheck?.id === payload[0]) finishOLEDCheck(payload[0], oled.mirrorDifferences(payload));
      return;
    }
    if (type === Protocol.FRAME_HARDWARE && len >= 2) {
      const mask = payload[0] | (payload[1] << 8);
      const mpuDiag = len >= 3 ? payload[2] : 0;
      const mpuWhoAmI = len >= 4 ? payload[3] : 0;
      updateHardwareUI(mask, mpuDiag, mpuWhoAmI);
      return;
    }
    if (type === Protocol.FRAME_PID_V2 && [156, 160, 164, 172, 180, 184, 192, 196, 208].includes(len)) {
      handlePID(payload);
      return;
    }
    if (type === Protocol.FRAME_FILTER && len === 13) {
      const view = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
      const flags = payload[12];
      latestFilter = {
        rawPitchDeg: view.getFloat32(0, true) * RAD_TO_DEG,
        compPitchDeg: view.getFloat32(4, true) * RAD_TO_DEG,
        kalmanPitchDeg: view.getFloat32(8, true) * RAD_TO_DEG,
        isValid: (flags & 1) !== 0,
        isKalmanValid: (flags & 2) !== 0
      };
      return;
    }
    if (type === Protocol.FRAME_FILTER_EXTRA && len === 17) {
      const view = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
      const flags = payload[16];
      latestFilterExtra = {
        mahonyRollDeg: view.getFloat32(0, true) * RAD_TO_DEG,
        mahonyPitchDeg: view.getFloat32(4, true) * RAD_TO_DEG,
        mahonyYawDeg: view.getFloat32(8, true) * RAD_TO_DEG,
        filteredPitchRateDeg: view.getFloat32(12, true) * RAD_TO_DEG,
        isMahonyValid: (flags & 1) !== 0,
        isPitchRateValid: (flags & 2) !== 0
      };
      return;
    }
    if (type === Protocol.FRAME_REPORTER && len === 56) {
      latestReport = window.ConsoleApp.DecodeReporter(payload);
      refreshConnection();
      return;
    }
    if (type === Protocol.FRAME_GOAL && len === 10) {
      const view = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
      latestGoal = {
        mode: payload[0], isValid: payload[1] !== 0,
        errorM: view.getFloat32(2, true), yawErrorDeg: view.getFloat32(6, true) * RAD_TO_DEG
      };
      refreshConnection();
      return;
    }
    if (type === Protocol.FRAME_GREYSCALE && len === 13) {
      greyscalePanel.update(payload);
      return;
    }
    if (type === Protocol.FRAME_TASKS) {
      handleTasks(payload, len);
      return;
    }
    if (type === Protocol.FRAME_TELEMETRY && (len === 63 || len === 46 || len === Protocol.TELEMETRY_SIZE)) {
      handleTelemetry(payload, len);
    }
  }

  function resetDeviceSession(reason) {
    pendingPidReadback?.(false);
    parameterBytes = 0;
    autoPid.setEnabled(false);
    commandSequence++;
    requests.reset(reason);
    scope.stopRecording();
    updateRecordingButtons();
    hasProtocol = false;
    deviceStatus = null;
    latestFilter = null;
    latestFilterExtra = null;
    latestGoal = null;
    latestReport = null;
    isPidReady = false;
    lastSeq = null;
    lastDeviceTick = null;
    deviceElapsedMs = 0;
    legacyTimeOrigin = performance.now();
    resetOLEDSession();
    commandStatus.textContent = reason;
    updateEditor();
  }

  function refreshConnection() {
    const age = lastTelemetryAt === null ? Infinity : performance.now() - lastTelemetryAt;
    const fresh = link.isConnected && age <= LINK_TIMEOUT_MS;
    const writable = fresh && hasProtocol;
    if (canWrite !== writable) {
      canWrite = writable;
      updateEditor();
    }
    if (isFresh && !fresh) {
      closeRemoteModal();
      scope.markStale();
      for (const value of [balanceStateTag, balanceSysVal, estimatorStateVal, calStateVal,
        posHoldStateVal, steeringStateVal, pitchVal, rollVal, rateVal, targetPitchVal])
        value.textContent = "—";
      outEnLed.className = "led-sq";
    }
    isFresh = fresh;
    const label = !link.isConnected ? "OFFLINE" : fresh
      ? (hasProtocol ? "DEVICE ONLINE" : "ONLINE · READ ONLY")
      : lastTelemetryAt === null ? (transportSelect.value === "ble" ? "BLE CONNECTED" : "PORT OPEN") : "DATA STALE";
    statusBadge.classList.toggle("connected", fresh);
    statusDot.className = fresh ? "led-sq on" : "led-sq err";
    if (statusText.textContent !== label) {
      statusText.textContent = label;
      updateStats();
    }
    const state = deviceStatus;
    const mode = state?.mode ?? 0;
    const errorSource = ({2: 5, 3: 6, 4: 7})[mode];
    const error = window.ConsoleApp.ReporterInfo[`${errorSource}:${state?.error}`]?.reason;
    const phase = MODE_PHASES[mode]?.[state?.phase] || "UNKNOWN";
    modeState.textContent = !fresh ? "—" : !mode ? "SELECT MODE" :
      `${MODE_NAMES[mode] || mode} · ${phase}${state.laps ? ` · ${state.lap}/${state.laps}` : ""}${state.error ? ` · ${error || `ERR ${state.error}`}` : ""}`;
    if (fresh && latestGoal?.isValid && latestGoal.mode === mode) {
      const label = mode === 2 ? "Arc err" : "Goal err";
      modeState.textContent += ` · ${label} ${(latestGoal.errorM * 100).toFixed(1)} cm`;
      if (mode === 2) modeState.textContent += ` · Yaw err ${latestGoal.yawErrorDeg.toFixed(1)}°`;
    }
    pathState.textContent = fresh && state ?
      `${["EMPTY", "RECORDING", "VALID", "INCOMPLETE", "FULL"][state.path] || "UNKNOWN"} · ${state.points} pts${state.pathSaved ? " · FLASH" : ""}` : "—";
    pidStorageState.textContent = fresh && state ?
      (["RAM defaults", "RAM changed · unsaved", "Saved to Flash"][state.storage] || "—") : "—";
    const report = fresh ? latestReport : null;
    reporterState.textContent = !report ? "ERRORS: —" : !report.hasError ? "ERRORS: NONE" : report.name;
    reporterReason.textContent = report?.hasError ? `${report.reason} · ${MODE_NAMES[report.mode] || "SYSTEM"} · ${(report.tick / 1000).toFixed(3)} s · RAM record` : "";
    reporterAction.textContent = report?.hasError ? `Action: ${report.action} · STOP does not clear this record` : "";
    reporterSnapshot.textContent = "";
    if (report?.hasError && report.hasSnapshot) {
      const v = report.values;
      if (report.type === 1) {
        reporterSnapshot.textContent = `${report.isDataValid ? "Last known" : "Data invalid"}: pitch ${(v[0] * RAD_TO_DEG).toFixed(1)}°, roll ${(v[1] * RAD_TO_DEG).toFixed(1)}°, rate ${(v[2] * RAD_TO_DEG).toFixed(1)}°/s, speed ${v[3].toFixed(2)}, target ${v[4].toFixed(2)} m/s, L/R ${v[5].toFixed(1)}/${v[6].toFixed(1)}%, IMU ${report.attitudeAgeMs} ms, output ${report.outputAgeMs} ms, flags ${report.motorFlags}`;
      } else if (report.type === 2) {
        const parts = [`State ${report.state}`, `distance ${v[2].toFixed(2)} m`, `angle ${(v[4] * RAD_TO_DEG).toFixed(1)}°`];
        if (report.detail === 6 || report.detail === 7) parts.push(`X/Y ${v[0].toFixed(2)}/${v[1].toFixed(2)} m`);
        const hasErrorValue = (report.source === 5 && report.code === 6) || (report.source === 6 && report.code === 7) || (report.source === 7 && (report.code === 9 || report.code === 3));
        if (hasErrorValue) parts.push(`error ${v[3].toFixed(3)} m`);
        if (report.detail === 7) parts.push(`points ${report.pointCount}`);
        reporterSnapshot.textContent = parts.join(", ");
      } else if (report.type === 3) {
        const objects = ["Unknown", "Motion timer", "Estimator", "Menu", "Console", "Balance", "Hold", "Loop1", "Loop2", "Replay", "Remote", "Left motor", "Right motor", "Left encoder", "Right encoder", "IMU", "Watchdog"];
        reporterSnapshot.textContent = `Initialization: ${objects[report.detail] || "Unknown module"}`;
      }
    }
    cmdStartBtn.disabled = !canWrite || !state?.canStart;
    cmdCalibBtn.disabled = !canWrite || !state?.canCalibrate;
    remotePadBtn.disabled = !canWrite || !isRemoteMode;
    updateOLEDControls();
    updateRecordingButtons();
  }

  let lastSyncAttemptAt = 0;

  function handleConnectionState(connected) {
    lastTelemetryAt = null;
    lastSyncAttemptAt = 0;
    resetDeviceSession(connected ? "" : "Device disconnected");
    connectBtn.textContent = connected ? "DISCONNECT" : "CONNECT";
    connectBtn.classList.toggle("btn-accent", !connected);
    connectBtn.classList.toggle("btn-danger", connected);
    transportSelect.disabled = connected;
    baudSelect.disabled = connected || transportSelect.value === "ble";
    syncBtn.disabled = !connected;
    estopBtn.disabled = !connected;
    cmdStopBtn.disabled = !connected;
    if (!connected) resetHardwareUI();
    refreshConnection();
    updateStats();
  }

  const link = new SerialLink(handleFrame, handleConnectionState);
  const requests = new window.ConsoleApp.CommandRequests(link);
  const autoPid = new window.ConsoleApp.AutoPIDAnalysis(pidRows, () => ({
    connected: link.isConnected,
    fresh: canWrite && lastTelemetryAt !== null && performance.now() - lastTelemetryAt <= LINK_TIMEOUT_MS,
    pidReady: isPidReady,
    busy: isApplying || isSaving || drafts.size > 0,
    deviceStatus
  }), async command => {
    if (!canWrite || !isPidReady || lastTelemetryAt === null || performance.now() - lastTelemetryAt > LINK_TIMEOUT_MS) throw new Error("Device unavailable");
    if (isApplying || isSaving || drafts.size) throw new Error("Editor is busy or has local drafts");
    if (command.kind === "motion") return runAnalysisMotion(command);
    const row = pidRows.find(row => Number(row.dataset.loop) === command.group && Number(row.dataset.idx) === command.index);
    if (!row) throw new Error("Unknown parameter");
    const before = Number(row.dataset.deviceValue);
    const value = command.value;
    if (!Number.isFinite(Math.fround(value)) || !Number.isFinite(before)) throw new Error("Invalid parameter value");
    if (Math.abs(before - command.expected) > 0.00001) throw new Error("Parameter changed since request");
    isApplying = true;
    updateEditor();
    try {
      const result = await sendPID(row, value, "AUTO PID", command.reason);
      showEffective(row, result.effective);
      return {status: result.status ?? (result.code === 0 ? "Confirmed" : "Rejected"), code: result.code, effective: result.effective};
    } finally {
      isApplying = false;
      updateEditor();
    }
  });


  function updateTransportControls() {
    const isBle = transportSelect.value === "ble";
    const supported = SerialLink.isSupported(transportSelect.value);
    baudSelect.disabled = link.isConnected || isBle;
    attitudePreview.classList.toggle("unavailable", isBle);
    hardwarePreview.classList.toggle("unavailable", isBle);
    updateOLEDControls();
    connectBtn.disabled = !link.isConnected && !supported;
    apiWarn.style.display = supported ? "none" : "block";
    apiWarn.textContent = isBle
      ? "Web Bluetooth unavailable. Open the console in a supported desktop browser over localhost or HTTPS."
      : "Web Serial unavailable. Open the console in a supported desktop browser.";
  }

  updateTransportControls();

  async function sendKey(keyId) {
    if (!link.isConnected || !canWrite) return;
    try {
      if (!await link.sendFrame(Protocol.FRAME_KEY, [keyId])) {
        commandStatus.textContent = "Key not sent";
        return;
      }
      if (link.isConnected && transportSelect.value === "ble") {
        oledMenu.press(keyId);
        oled.showMenu(oledMenu.view());
      }
      txKeys++;
      updateStats();
    } catch (err) {
      commandStatus.textContent = `Key not sent · ${err.message}`;
    }
  }

  async function requestSync() {
    try {
      await link.sendFrame(Protocol.FRAME_SYNC, [Protocol.VERSION]);
      await link.sendFrame(Protocol.FRAME_SYNC, [Protocol.VERSION,
        Protocol.SYNC_PITCH_SOURCE | Protocol.SYNC_REMOTE_RAMP | Protocol.SYNC_YAW_RATE_EXTRA |
        Protocol.SYNC_TURN_LEAD | Protocol.SYNC_GOAL_DECEL | Protocol.SYNC_SPEED_FF | Protocol.SYNC_LOOP2_MOTION]);
    } catch (err) {
      commandStatus.textContent = "Sync could not be sent";
    }
  }

  async function sendCommand(cmd) {
    const stop = cmd === Protocol.CMD_STOP;
    if (!link.isConnected || (!canWrite && !stop)) return;
    const name = stop ? "Stop" : cmd === Protocol.CMD_START ? "Start" : "Calibration";
    const sequence = ++commandSequence;
    const showResult = (message) => {
      if (sequence === commandSequence) commandStatus.textContent = message;
    };
    showResult(`${name} requested…`);
    try {
      if (stop && !canWrite) {
        const sent = await link.sendFrame(Protocol.FRAME_CMD, [cmd]);
        showResult(sent ? "Stop sent · motor state unconfirmed" : "Stop not sent");
        return;
      }
      const result = await requests.send(Protocol.FRAME_CMD, [cmd]);
      showResult(result.code === 0 ? (stop ? "Motor output disabled" : `${name} accepted`) :
        `${name}: ${RESULT_ERRORS[result.code] || "Rejected"}`);
    } catch (err) {
      showResult(`${name}: ${err.message}`);
    }
  }

  async function sendRemote(throttle, turn, horn) {
    if (!link.isConnected || (!canWrite && (throttle || turn || horn))) return;
    const t = Math.max(-100, Math.min(100, Math.round(throttle))) & 0xFF;
    const r = Math.max(-100, Math.min(100, Math.round(turn))) & 0xFF;
    const h = horn ? 1 : 0;
    try {
      return await link.sendFrame(Protocol.FRAME_REMOTE, [t, r, h]);
    } catch (err) {
      console.error("TX remote failed:", err);
      return false;
    }
  }

  async function runAnalysisMotion(command) {
    const {sessionId, durationMs, throttle} = command;
    const segments = command.segments ?? [{turn: command.turn, durationMs}];
    if (!Number.isInteger(throttle) || Math.abs(throttle) > 100 ||
        !Array.isArray(segments) || !segments.length || segments.length > 20 ||
        segments.some(s => !s || ![s.turn, s.durationMs].every(Number.isInteger) ||
          Object.keys(s).length !== 2 || Math.abs(s.turn) > 100 || s.durationMs < 200) ||
        !(throttle || segments.some(s => s.turn)) || durationMs > 4000 ||
        segments.reduce((total, s) => total + s.durationMs, 0) !== durationMs)
      throw new Error("Invalid motion request");
    const ready = () => autoPid.enabled && !document.hidden && !remotePad.isOpen && canWrite &&
      autoPid.sessionId === sessionId && performance.now() - autoPid.lastBridgeTick < 1200 &&
      deviceStatus?.mode === 5 && deviceStatus.error === 0 && autoPid.latest?.balState === 2 &&
      lastTelemetryAt !== null && performance.now() - lastTelemetryAt <= 600;
    if (Date.now() > (command.startBy ?? command.expiresAt)) throw new Error("Motion request expired");
    if (!ready()) throw new Error("Mode 5 must be balancing with Analysis in the foreground");
    const start = autoPid.latest.t;
    let position = autoPid.latest.currentPos;
    let travel = 0;
    const decel = Number(pidRows.find(row => row.dataset.loop === "19" && row.dataset.idx === "1")?.dataset.deviceValue);
    if (!Number.isFinite(position) || !Number.isFinite(decel) || decel <= 0 ||
        !(Math.abs(autoPid.latest.currentSpeed) < 0.06) || autoPid.latest.targetSpeed !== 0)
      throw new Error("Wait for stationary telemetry and valid braking parameters");
    const starts = [];
    let deadline = performance.now();
    let lastSend = deadline;
    try {
      drive: for (const [index, segment] of segments.entries()) {
        const {turn} = segment;
        deadline += segment.durationMs;
        if (performance.now() >= deadline) throw new Error("Missed motion segment");
        starts.push(autoPid.latest.t);
        autoPid.motionProgress = `Mode 5 · ${index + 1}/${segments.length} · Throttle ${throttle}% · Turn ${turn}%`;
        while (performance.now() < deadline) {
          if (autoPid.brakeRequested) break drive;
          const now = performance.now();
          if (!ready() || now - lastSend > 300) throw new Error("Motion interrupted");
          const sample = autoPid.latest;
          travel += Math.abs(sample.currentPos - position);
          position = sample.currentPos;
          const speed = Math.max(Math.abs(sample.currentSpeed), Math.abs(sample.targetSpeed));
          // Leave room for telemetry latency, the speed ramp and unmodelled coasting.
          const reserve = speed * 0.8 + speed * speed / (2 * decel) + 0.3;
          if (!Number.isFinite(travel + reserve) || travel >= 1.2 || travel + reserve >= 2) {
            autoPid.brakeRequested = true;
            break drive;
          }
          lastSend = now;
          if (!await sendRemote(throttle, turn, 0)) throw new Error("Motion transmission failed");
          if (autoPid.brakeRequested) break drive;
          if (!ready()) throw new Error("Motion interrupted");
          await new Promise(resolve => {
            const timer = setTimeout(resolve, Math.max(0, Math.min(now + 100, deadline) - performance.now()));
            autoPid.wakeMotion = () => { clearTimeout(timer); resolve(); };
          });
          autoPid.wakeMotion = null;
        }
      }
    } finally {
      if (!await sendRemote(0, 0, 0)) throw new Error("Neutral transmission unconfirmed");
    }
    return {status: autoPid.brakeRequested ? "Brake sent" : "Sent", code: 0, start, end: autoPid.latest?.t, segmentStarts: starts};
  }

  function requestPidReadback() {
    return new Promise(resolve => {
      const timer = setTimeout(() => pendingPidReadback?.(false), 1800);
      pendingPidReadback = received => {
        clearTimeout(timer);
        pendingPidReadback = null;
        resolve(received);
      };
      link.sendFrame(Protocol.FRAME_CMD, [Protocol.CMD_READ_PID]).catch(() => {});
    });
  }

  async function sendPID(row, value, source = "EDITOR", reason = "") {
    const buf = new ArrayBuffer(6);
    const view = new DataView(buf);
    view.setUint8(0, Number(row.dataset.loop));
    view.setUint8(1, Number(row.dataset.idx));
    view.setFloat32(2, value, true);
    const entry = autoPid.record(row, value, source, reason);
    try {
      const result = await requests.send(Protocol.FRAME_PID_SET_V2, new Uint8Array(buf));
      autoPid.finish(entry, result);
      return result;
    } catch (error) {
      if (source === "AUTO PID" && error.name === "TimeoutError" && autoPid.enabled && link.isConnected) {
        if (await requestPidReadback()) {
          const effective = Number(row.dataset.deviceValue);
          if (Number.isFinite(effective)) {
            const status = effective === Math.fround(value) ? "Verified" : "Readback mismatch";
            const result = {status, code: null, effective};
            autoPid.finish(entry, result);
            return result;
          }
        }
        error.message = "No write acknowledgement or parameter readback within 3 s";
      }
      autoPid.finish(entry, null, error);
      throw error;
    }
  }

  editorGroupSelect.addEventListener("change", () => {
    const selected = editorGroupSelect.value;
    pidRows.forEach((row) => {
      const group = row.dataset.displayGroup ?? row.dataset.loop;
      row.classList.toggle("hidden", selected !== "all" && group !== selected);
    });
    pidGroupRows.forEach((hdr) => {
      hdr.classList.toggle("hidden", selected !== "all" && hdr.dataset.groupHdr !== selected);
    });
    updateEditor();
  });

  function setDraft(row, value) {
    drafts.set(row, { value });
    row.classList.add("has-draft");
    row.classList.remove("apply-error");
    row.title = "Local draft";
    updateEditor();
  }

  async function applyDrafts(rows) {
    if (isApplying || !canWrite || !isPidReady) return;
    const work = rows.filter((row) => hasParameter(row) && drafts.has(row)).map((row) => [row, drafts.get(row)]);
    if (!work.length) return;
    isApplying = true;
    updateEditor();
    let applied = 0;
    let vehicleChanged = false;
    const failures = [];
    pidSaveStatus.textContent = `Applying ${work.length}…`;
    for (const [row, draft] of work) {
      const name = `#${Number(row.dataset.slot) + 1}`;
      const value = draft.value.trim() === "" ? NaN : Number(draft.value);
      if (!Number.isFinite(Math.fround(value))) {
        row.classList.add("apply-error");
        row.title = "Invalid value";
        failures.push(`${name} invalid`);
        continue;
      }
      if (!canWrite) {
        failures.push("Device unavailable · remaining drafts kept");
        break;
      }
      try {
        const previous = Number(row.dataset.deviceValue);
        const result = await sendPID(row, value);
        if (result.code !== 0) {
          const reason = RESULT_ERRORS[result.code] || "Rejected";
          row.classList.add("apply-error");
          row.title = reason;
          showEffective(row, result.effective);
          failures.push(`${name} ${reason}`);
          continue;
        }
        if (drafts.get(row) === draft) {
          drafts.delete(row);
          row.classList.remove("has-draft", "apply-error");
          row.title = "Applied";
        }
        if (Number(row.dataset.loop) === 11 && previous !== result.effective)
            vehicleChanged = true;
        showEffective(row, result.effective);
        applied++;
      } catch (err) {
        row.classList.add("apply-error");
        row.title = err.message;
        failures.push(`${name} ${err.message}`);
        break;
      }
    }
    isApplying = false;
    pidSaveStatus.textContent = `${applied}/${work.length} applied${failures.length ? ` · ${failures.join("; ")}` : ""}${vehicleChanged ? " · Re-record old paths" : ""}`;
    updateEditor();
  }

  pidRows.forEach((row) => {
    const step = Number(row.dataset.step);
    const input = row.querySelector(".pid-input");
    input.addEventListener("input", () => setDraft(row, input.value));
    input.addEventListener("keydown", (e) => {
      if (e.key !== "Enter") return;
      e.preventDefault();
      applyDrafts([row]);
      input.blur();
    });
    row.querySelectorAll(".step-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        const cur = Number(input.value);
        const next = (Number.isFinite(cur) ? cur : 0) + Number(btn.dataset.dir) * step;
        input.value = next.toFixed(3);
        setDraft(row, input.value);
      });
    });
  });

  pidApplyBtn.addEventListener("click", () => applyDrafts(pidRows.filter((row) => !row.classList.contains("hidden"))));

  async function saveParameters() {
    if (pidSaveBtn.disabled) return;
    isSaving = true;
    updateEditor();
    pidSaveStatus.textContent = "Saving applied parameters…";
    try {
      const result = await requests.send(Protocol.FRAME_CMD, [Protocol.CMD_SAVE_PARAMS], 5500);
      pidSaveStatus.textContent = result.code === 0 ? "Parameters saved" : (RESULT_ERRORS[result.code] || "Save rejected");
    } catch (err) {
      pidSaveStatus.textContent = `Save: ${err.message}`;
    } finally {
      isSaving = false;
      updateEditor();
    }
  }

  pidSaveBtn.addEventListener("click", saveParameters);

  function normalizeParamKey(name) {
    return name.toLowerCase().replace(/\s+/g, " ").trim();
  }

  function getParameterExportName(row) {
    const groupText = row.cells[0].textContent.trim();
    const paramCell = row.cells[1].cloneNode(true);
    paramCell.querySelectorAll(".param-unit").forEach((el) => el.remove());
    const paramText = paramCell.textContent.replace(/\s+/g, " ").trim();
    if (paramText.toLowerCase().startsWith(`${groupText.toLowerCase()} `)) return paramText;
    return `${groupText} ${paramText}`;
  }

  function exportAllParameters() {
    if (!isPidReady) return;
    const lines = [];
    for (const row of pidRows) {
      if (!hasParameter(row)) continue;
      const value = Number(row.dataset.deviceValue);
      if (!Number.isFinite(value)) continue;
      lines.push(`${getParameterExportName(row)}: ${value.toFixed(3)}`);
    }
    if (!lines.length) {
      pidSaveStatus.textContent = "Export failed: no synced parameters";
      return;
    }
    const now = new Date();
    const pad = (n) => String(n).padStart(2, "0");
    const stamp = `${now.getFullYear()}${pad(now.getMonth() + 1)}${pad(now.getDate())}-${pad(now.getHours())}${pad(now.getMinutes())}${pad(now.getSeconds())}`;
    const blob = new Blob([`${lines.join("\r\n")}\r\n`], { type: "text/plain;charset=utf-8" });
    const url = URL.createObjectURL(blob);
    const rawVer = (pidExportVer ? pidExportVer.value : "").trim();
    const cleanVer = rawVer.replace(/^[vV]+/, "").replace(/[^0-9A-Za-z._-]/g, "");
    const verTag = `V${cleanVer || "0"}`;
    const fileName = `Params-${stamp}-${verTag}.txt`;
    const linkEl = document.createElement("a");
    linkEl.href = url;
    linkEl.download = fileName;
    document.body.appendChild(linkEl);
    linkEl.click();
    linkEl.remove();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
    pidSaveStatus.textContent = `Exported ${lines.length} parameters (${fileName})`;
  }

  async function importAllParameters(file) {
    if (!file || isApplying || isSaving || !canWrite || !isPidReady) return;
    let text = "";
    try {
      text = await file.text();
    } catch (err) {
      pidSaveStatus.textContent = `Import read failed: ${err.message}`;
      return;
    }

    const rowByKey = new Map();
    for (const row of pidRows) {
      rowByKey.set(normalizeParamKey(getParameterExportName(row)), row);
    }
    const legacyAliases = [
      ["global bmax speed", "global hold speed limit"],
      ["global speed feed forward", "speed feed forward"],
      ["remote rmax speed", "remote max speed"],
      ["route straight", "loop1 straight"],
      ["route arc", "loop1 arc"],
      ["route brake dist", "loop1 brake dist"],
    ];
    for (const [alias, canonical] of legacyAliases) {
      if (rowByKey.has(canonical)) rowByKey.set(alias, rowByKey.get(canonical));
    }

    const parsed = new Map();
    const unknown = [];
    const invalidLines = [];
    const rawLines = text.replace(/^\uFEFF/, "").split(/\r?\n/);
    for (let i = 0; i < rawLines.length; i++) {
      const line = rawLines[i].trim();
      if (!line || line.startsWith("#") || line.startsWith("//")) continue;
      const match = line.match(/^([^:=]+?)\s*[:=]\s*([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)$/);
      if (!match) {
        invalidLines.push(`L${i + 1}`);
        continue;
      }
      const key = normalizeParamKey(match[1]);
      const value = Number(match[2]);
      const row = rowByKey.get(key);
      if (!row) {
        unknown.push(match[1].trim());
        continue;
      }
      if (!Number.isFinite(Math.fround(value))) {
        invalidLines.push(`L${i + 1}`);
        continue;
      }
      parsed.set(row, value);
    }

    if (!parsed.size) {
      pidSaveStatus.textContent = `Import failed: no valid parameters found${invalidLines.length ? ` (${invalidLines.length} bad lines)` : ""}`;
      return;
    }

    isApplying = true;
    updateEditor();
    let updated = 0;
    let unchanged = 0;
    let vehicleChanged = false;
    let pending = [];
    const failures = [];

    for (const [row, value] of parsed) {
      if (!hasParameter(row)) {
        failures.push(`${getParameterExportName(row)} unavailable`);
        continue;
      }
      const current = Number(row.dataset.deviceValue);
      if (Number.isFinite(current) && Math.fround(current) === Math.fround(value)) {
        drafts.delete(row);
        row.classList.remove("has-draft", "apply-error");
        showEffective(row, current);
        unchanged++;
      } else {
        pending.push([row, value]);
      }
    }

    for (let pass = 0; pass < 2 && pending.length; pass++) {
      const retry = [];
      for (const [row, value] of pending) {
        const label = getParameterExportName(row);
        if (!canWrite) {
          failures.push("Device unavailable");
          retry.length = 0;
          break;
        }
        pidSaveStatus.textContent = `Importing ${updated + unchanged}/${parsed.size} · ${label}…`;
        try {
          const previous = Number(row.dataset.deviceValue);
          const result = await sendPID(row, value);
          if (result.code !== 0) {
            if (pass === 0) {
              retry.push([row, value]);
            } else {
              const reason = RESULT_ERRORS[result.code] || "Rejected";
              row.classList.add("apply-error");
              row.title = reason;
              showEffective(row, result.effective);
              failures.push(`${label} ${reason}`);
            }
            continue;
          }
          drafts.delete(row);
          row.classList.remove("has-draft", "apply-error");
          row.title = "Imported";
          if (Number(row.dataset.loop) === 11 && previous !== result.effective)
            vehicleChanged = true;
          showEffective(row, result.effective);
          updated++;
        } catch (err) {
          row.classList.add("apply-error");
          row.title = err.message;
          failures.push(`${label} ${err.message}`);
          retry.length = 0;
          break;
        }
      }
      pending = retry;
    }

    isApplying = false;
    const notes = [];
    if (unknown.length) notes.push(`${unknown.length} unknown`);
    if (invalidLines.length) notes.push(`${invalidLines.length} bad lines`);
    if (failures.length) notes.push(failures.join("; "));
    if (vehicleChanged) notes.push("Re-record old paths");
    pidSaveStatus.textContent = `Imported ${updated + unchanged}/${parsed.size} (${updated} updated, ${unchanged} unchanged)${notes.length ? ` · ${notes.join(" · ")}` : ""}`;
    updateEditor();
  }

  pidExportBtn.addEventListener("click", exportAllParameters);
  pidImportBtn.addEventListener("click", () => {
    if (pidImportBtn.disabled) return;
    pidImportFile.value = "";
    pidImportFile.click();
  });
  pidImportFile.addEventListener("change", () => {
    const file = pidImportFile.files?.[0];
    pidImportFile.value = "";
    if (file) importAllParameters(file);
  });

  cmdStartBtn.addEventListener("click", () => sendCommand(Protocol.CMD_START));
  cmdStopBtn.addEventListener("click", () => sendCommand(Protocol.CMD_STOP));
  estopBtn.addEventListener("click", () => sendCommand(Protocol.CMD_STOP));
  cmdCalibBtn.addEventListener("click", () => sendCommand(Protocol.CMD_CALIBRATE));

  transportSelect.addEventListener("change", () => {
    resetOLEDSession();
    updateTransportControls();
    refreshConnection();
  });

  connectBtn.addEventListener("click", async () => {
    connectBtn.disabled = true;
    transportSelect.disabled = true;
    try {
      if (link.isConnected) {
        await link.disconnect();
      } else if (await link.connect(baudSelect.value, transportSelect.value)) {
        lastSyncAttemptAt = performance.now();
        await requestSync();
      }
    } finally {
      transportSelect.disabled = link.isConnected;
      updateTransportControls();
    }
  });

  syncBtn.addEventListener("click", requestSync);
  verifyOLEDButton.addEventListener("click", () => requestOLED(false));
  alignOLEDButton.addEventListener("click", () => requestOLED(true));
  clearBtn.addEventListener("click", () => oled.clear());
  colorSelect.addEventListener("change", () => oled.setColor(colorSelect.value));

  groupButtons.forEach((btn) => {
    btn.addEventListener("click", () => {
      groupButtons.forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      scope.setGroup(btn.dataset.group);
    });
  });

  freezeBtn.addEventListener("click", () => {
    const frozen = scope.toggleFreeze();
    freezeBtn.classList.toggle("btn-tab", frozen);
    freezeBtn.classList.toggle("active", frozen);
  });

  clearScopeBtn.addEventListener("click", () => scope.clear());
  function updateRecordingButtons() {
    recordBtn.disabled = !canWrite && !scope.isRecording;
    const label = scope.isRecording ? "STOP REC" : "REC";
    if (recordBtn.textContent !== label) recordBtn.textContent = label;
    csvBtn.disabled = scope.recording.length === 0;
  }

  recordBtn.addEventListener("click", () => {
    if (scope.isRecording) scope.stopRecording();
    else if (canWrite) scope.startRecording();
    updateRecordingButtons();
  });
  csvBtn.addEventListener("click", () => scope.exportCSV());

  keyButtons.forEach((btn) => {
    btn.addEventListener("click", () => sendKey(Number(btn.dataset.key)));
  });

  const shortcutMap = {
    ArrowDown: 1,
    KeyS: 1,
    ArrowUp: 2,
    KeyW: 2,
    Enter: 3,
    Space: 3,
    Escape: 4,
    Backspace: 4
  };

  mpuHwCell.addEventListener("click", openMpuModal);
  mpuModalClose.addEventListener("click", closeMpuModal);
  mpuModal.addEventListener("click", (e) => {
    if (e.target === mpuModal) closeMpuModal();
  });

  greyscaleHwCell.addEventListener("click", openGreyscaleModal);
  greyscaleModalClose.addEventListener("click", closeGreyscaleModal);
  greyscaleModal.addEventListener("click", (e) => {
    if (e.target === greyscaleModal) closeGreyscaleModal();
  });

  tasksRowKey.addEventListener("click", openTasksModal);
  tasksCountVal.addEventListener("click", openTasksModal);
  tasksModalClose.addEventListener("click", closeTasksModal);
  tasksModal.addEventListener("click", (e) => {
    if (e.target === tasksModal) closeTasksModal();
  });

  remotePadBtn.addEventListener("click", openRemoteModal);
  remoteModalClose.addEventListener("click", closeRemoteModal);
  remoteModal.addEventListener("click", (e) => {
    if (e.target === remoteModal) closeRemoteModal();
  });

  window.addEventListener("keydown", (e) => {
    if (document.activeElement && document.activeElement.tagName === "INPUT")
      return;
    if (remoteModal.classList.contains("open")) {
      if (e.code === "Escape") {
        e.preventDefault();
        closeRemoteModal();
        return;
      }
      if (e.repeat) {
        if (["KeyW", "KeyS", "KeyA", "KeyD", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "Space"].includes(e.code)) {
          e.preventDefault();
        }
        return;
      }
      if (remotePad.handleKey(e.code, true)) {
        e.preventDefault();
      }
      return;
    }
    if (mpuModal.classList.contains("open") || greyscaleModal.classList.contains("open") || tasksModal.classList.contains("open")) {
      if (e.code === "Escape") {
        e.preventDefault();
        closeMpuModal();
        closeGreyscaleModal();
        closeTasksModal();
      }
      return;
    }
    const keyId = shortcutMap[e.code];
    if (!keyId || e.repeat) return;
    const btn = keyButtons[keyId - 1];
    if (btn.disabled) return;
    e.preventDefault();
    btn.classList.add("active");
    setTimeout(() => btn.classList.remove("active"), 120);
    sendKey(keyId);
  });

  window.addEventListener("keyup", (e) => {
    if (!remoteModal.classList.contains("open")) return;
    if (remotePad.handleKey(e.code, false)) {
      e.preventDefault();
    }
  });

  function neutralRemotePad() {
    if (!remotePad.isOpen) return;
    remotePad.resetAxes();
    remotePad.sendNow(0);
  }

  window.addEventListener("blur", neutralRemotePad);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) {
      if (autoPid.motionActive) autoPid.setEnabled(false);
      neutralRemotePad();
    }
  });

  window.addEventListener("resize", () => {
    scope.render();
    if (transportSelect.value !== "ble") attitude3d.render();
    if (mpuModal.classList.contains("open")) attitude2d.render();
  });

  resetOLEDSession();
  refreshConnection();
  updateStats();
  setInterval(() => {
    refreshConnection();
    if (!link.isConnected || performance.now() - lastSyncAttemptAt < 1000) return;
    if (!isFresh || !hasProtocol) {
      lastSyncAttemptAt = performance.now();
      requestSync();
    } else if (transportSelect.value === "ble") {
      lastSyncAttemptAt = performance.now();
      link.sendFrame(Protocol.FRAME_KEEPALIVE).catch(() => {});
    }
  }, 200);
})();
