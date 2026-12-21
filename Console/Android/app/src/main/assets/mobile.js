(() => {
  const {Protocol: P, SerialLink, CommandRequests, OLEDDisplay, LocalOLEDMenu, WaveformScope, RemotePad, MobileParameters, ReporterInfo} = window.ConsoleApp;
  const get = id => document.getElementById(id);
  const set = (id, value) => { get(id).textContent = value; };
  const buttons = [...document.querySelectorAll("[data-key]")];
  const modes = ["SELECT MODE", "HOLD", "SINGLE LOOP", "FIGURE EIGHT", "REPLAY", "REMOTE"];
  const balances = ["STOPPED", "WAITING", "RUNNING", "FAULT"];
  const phases = [[], balances,
    ["IDLE","WAITING","READY","AB","BC","CD","DA","STOPPING","FINISHED","FAULT"],
    ["IDLE","WAITING","READY","ALIGN A","AC","ALIGN C","CB","ALIGN B","BD","ALIGN D","DA","STOPPING","FINISHED","FAULT"],
    ["IDLE","RECORDING","WAITING","READY","REPLAYING","STOPPING","FINISHED","FAULT","TURNING"],
    ["IDLE","WAITING","RUNNING","FAULT"]];
  const results = ["OK", "Invalid value", "Device busy", "Select a mode", "Unavailable", "Save failed", "No valid path"];
  const radians = 180 / Math.PI;
  const parameterData = new Map(MobileParameters.map(parameter => [parameter.slot, parameter]));
  const values = new Map();
  const drafts = new Map();
  let connected = false;
  let busy = false;
  let lastAt = -Infinity;
  let lastTick = null;
  let lastSeq = null;
  let elapsed = 0;
  let lastSync = -Infinity;
  let state = null;
  let filter = {};
  let check = null;
  let checkId = 0;
  let activePanel = null;
  let editorBusy = false;
  let session = 0;
  let txKeys = 0;

  class AndroidLink extends SerialLink {
    async sendFrame(type, payload = []) {
      if (!connected) return false;
      let checksum = type ^ payload.length;
      const data = [P.HEADER_0, P.HEADER_1, type, payload.length];
      for (const byte of payload) {
        checksum ^= byte;
        data.push(byte);
      }
      data.push(checksum);
      return NativeBLE.write(btoa(String.fromCharCode(...data)));
    }
  }

  const link = new AndroidLink(Receive);
  const requests = new CommandRequests(link);
  const oled = new OLEDDisplay(get("oled"));
  const menu = new LocalOLEDMenu(slot => {
    const parameter = parameterData.get(slot);
    return parameter && values.has(slot) ? {...parameter, value: values.get(slot)} : null;
  });
  const scope = new WaveformScope(get("scope"), get("legend"), get("scopeStatus"));
  const pad = new RemotePad({leftPad:get("leftPad"), leftKnob:get("leftKnob"), rightPad:get("rightPad"), rightKnob:get("rightKnob"),
    thrVal:get("throttle"), turnVal:get("turn"), hornBtn:get("horn")}, async (throttle, turn, horn) => {
    const neutral = throttle === 0 && turn === 0 && horn === 0;
    if (neutral || CanDrive()) await link.sendFrame(P.FRAME_REMOTE, [throttle & 255, turn & 255, horn]);
  });

  function Online() { return connected && performance.now() - lastAt <= 1000; }
  function CanDrive() { return Online() && state?.mode === 5 && state.balance === 2 && state.output; }

  function EstimatorStatus(flags) {
    if (!(flags & 1)) return "OFF";
    if (flags & 2) return "FAULT";
    if (!(flags & 4)) return "CALIBRATING";
    return flags & 8 ? "READY" : "WAIT";
  }

  function Refresh() {
    const online = Online();
    const drive = CanDrive();
    if (!drive && pad.isOpen) pad.close();
    if (drive && activePanel?.id === "pad" && !document.hidden && !pad.isOpen) pad.open();
    get("connect").disabled = busy;
    set("connect", connected ? "DISCONNECT" : "BLE CONNECT");
    if (connected) set("linkStatus", online ? "DEVICE ONLINE" : lastTick === null ? "WAITING FOR DATA" : "DATA STALE");
    set("systemLink", get("linkStatus").textContent);
    set("txKeys", txKeys);
    const flags = state?.flags ?? 0;
    set("estimator", online ? EstimatorStatus(flags) : "—");
    set("balance", online ? balances[state.balance] ?? "UNKNOWN" : "—");
    set("anchor", !online ? "—" : flags & 32 ? "ACTIVE" : "IDLE");
    set("steering", !online ? "—" : flags & 64 ? "ACTIVE" : "IDLE");
    const phase = phases[state?.mode]?.[state?.phase] ?? "UNKNOWN";
    const laps = state?.laps ? ` · ${state.lap}/${state.laps}` : "";
    set("mode", !online ? "—" : state.mode ? `${modes[state.mode] ?? "UNKNOWN"} · ${phase}${laps}` : modes[0]);
    set("path", online ? `${["EMPTY", "RECORDING", "VALID", "INCOMPLETE", "FULL"][state.path] ?? "UNKNOWN"} · ${state.points} pts${state.saved ? " · FLASH" : ""}` : "—");
    const error = online && state.error ? ReporterInfo[`${state.mode + 3}:${state.error}`] : null;
    set("error", !online ? "ERRORS: —" : state.error ? `ERRORS: ${error?.name ?? state.error}${error ? ` · ${error.reason}` : ""}` : "ERRORS: NONE");
    set("storage", online ? ["RAM defaults", "Unsaved", "Saved to Flash"][state.storage] ?? "—" : "—");
    set("padStatus", drive ? "MODE V · ACTIVE" : "START MODE V ON OLED");
    get("verify").disabled = get("align").disabled = !online || check !== null;
    for (const button of buttons) button.disabled = !online || check?.align === true;
    get("horn").disabled = !drive;
    get("stop").disabled = get("cutOutput").disabled = get("sync").disabled = !connected;
    get("start").disabled = !online || !state.canStart;
    get("calibrate").disabled = !online || state.balance !== 0 || state.path === 1;
    get("group").disabled = editorBusy;
    get("apply").disabled = !online || editorBusy || !GroupDrafts().length;
    get("save").disabled = !online || state.balance !== 0 || editorBusy || drafts.size > 0 || !values.size;
    for (const input of get("parameters").querySelectorAll("input")) input.disabled = !online || editorBusy || !values.has(Number(input.dataset.slot));
  }

  async function Sync() {
    lastSync = performance.now();
    await link.sendFrame(P.FRAME_SYNC, [P.VERSION]);
    await link.sendFrame(P.FRAME_SYNC, [P.VERSION,
      P.SYNC_PITCH_SOURCE | P.SYNC_REMOTE_RAMP | P.SYNC_YAW_RATE_EXTRA | P.SYNC_TURN_LEAD | P.SYNC_GOAL_DECEL | P.SYNC_SPEED_FF]);
  }

  function Reset() {
    session++;
    lastAt = -Infinity;
    lastTick = lastSeq = null;
    elapsed = 0;
    lastSync = -Infinity;
    state = null;
    filter = {};
    values.clear();
    drafts.clear();
    requests.reset("Device session changed");
    if (check) clearTimeout(check.timer);
    check = null;
    pad.close();
    menu.reset();
    oled.showMenu(connected ? menu.view() : null);
    oled.resetMirror();
    scope.clear();
    OLEDResult("");
    set("systemResult", "");
    set("editorStatus", "");
    RenderParameters();
  }

  window.MobileBLE = {
    state(isConnected, message) {
      connected = isConnected;
      busy = message === "Scanning…" || message === "Connecting…";
      set("linkStatus", message);
      Reset();
      Refresh();
      if (connected) Sync();
    },
    receive(encoded) {
      for (const char of atob(encoded)) link.feedByte(char.charCodeAt(0));
    },
    pause() { ClosePanel(); },
    back() {
      if (!activePanel) return false;
      ClosePanel();
      return true;
    }
  };

  function Receive(type, bytes, length) {
    const view = new DataView(bytes.buffer, bytes.byteOffset, length);
    if (type === P.FRAME_RESULT && length === 8) requests.accept(bytes);
    if (type === P.FRAME_TELEMETRY && length === 81 && bytes[63] === P.VERSION) Telemetry(bytes, view);
    if (type === P.FRAME_PID_V2 && [156, 160, 164, 172, 180, 184, 192, 196].includes(length)) {
      for (const row of MobileParameters) {
        if ((row.slot + 1) * 4 <= length) {
          const value = view.getFloat32(row.slot * 4, true);
          if (Number.isFinite(value)) values.set(row.slot, value);
        } else values.delete(row.slot);
      }
      if (activePanel?.id === "editor") UpdateValues();
      oled.showMenu(menu.view());
      Refresh();
    }
    if (type === P.FRAME_MENU && check && bytes[0] === check.id) {
      const snapshot = OLEDDisplay.readMenu(bytes, check.align);
      if (snapshot) CheckReply(snapshot);
    }
    if (type === P.FRAME_FILTER && length === 13) {
      filter.rawPitchDeg = bytes[12] & 1 ? view.getFloat32(0, true) * radians : NaN;
      filter.compPitchDeg = bytes[12] & 1 ? view.getFloat32(4, true) * radians : NaN;
      filter.kalmanPitchDeg = view.getFloat32(8, true) * radians;
      filter.kalmanValid = Boolean(bytes[12] & 2);
    }
    if (type === P.FRAME_FILTER_EXTRA && length === 17) {
      ["mahonyRollDeg", "mahonyPitchDeg", "mahonyYawDeg", "filteredPitchRateDeg"].forEach((name, index) => {
        filter[name] = view.getFloat32(index * 4, true) * radians;
      });
      filter.mahonyValid = Boolean(bytes[16] & 1);
      filter.pitchRateValid = Boolean(bytes[16] & 2);
    }
  }

  function Telemetry(bytes, view) {
    const tick = view.getUint32(64, true);
    const seq = view.getUint32(68, true);
    let missing = 0;
    if (lastSeq !== null) {
      const delta = (seq - lastSeq) >>> 0;
      const time = (tick - lastTick) >>> 0;
      if (!delta) return;
      if (delta >= 0x80000000 || time >= 0x80000000) { Reset(); Sync(); }
      else { elapsed += time; missing = delta - 1; }
    }
    lastSeq = seq;
    lastTick = tick;
    lastAt = performance.now();
    state = {mode:bytes[72], phase:bytes[73], error:bytes[74], lap:bytes[75], laps:bytes[76], path:bytes[77], points:view.getUint16(78, true),
      saved:Boolean(bytes[80] & 4), storage:(bytes[80] >> 3) & 3, canStart:Boolean(bytes[80] & 1),
      balance:bytes[61], flags:bytes[60], output:Boolean(bytes[60] & 16)};
    const names = ["targetPitchDeg","currentPitchDeg","pitchRateDeg","rollDeg","targetSpeed","currentSpeed","leftSpeed",
      "rightSpeed","targetPos","currentPos","balanceDuty","yawDeg","yawRateDeg","steeringDuty","linePos"];
    const sample = {...filter, t:elapsed/1000, deviceTick:tick, seq, missing};
    names.forEach((name, index) => { sample[name] = view.getFloat32(index * 4, true) * (name.endsWith("Deg") ? radians : 1); });
    if (state.mode === 5) sample.targetPos = NaN;
    scope.pushSample(sample);
    Refresh();
  }

  function OLEDResult(message) {
    set("oledResult", message);
    get("oledResult").disabled = !message;
  }

  function FinishCheck(message) {
    if (!check) return;
    clearTimeout(check.timer);
    check = null;
    OLEDResult(message);
    Refresh();
  }

  async function RequestCheck(align) {
    if (!Online() || check) return;
    checkId = checkId % 255 + 1;
    const id = checkId;
    check = {id, align, shown:oled.menu, timer:setTimeout(() => FinishCheck("NO SNAPSHOT RECEIVED"), 3000)};
    OLEDResult(align ? "ALIGNING…" : "VERIFYING…");
    Refresh();
    if (!await link.sendFrame(P.FRAME_MENU_REQUEST, align ? [id,P.MENU_ALIGN] : [id]) && check?.id === id) FinishCheck("REQUEST NOT SENT");
  }

  function CheckReply(snapshot) {
    if (!check.align) {
      const differences = OLEDDisplay.menuDifferences(check.shown, snapshot);
      FinishCheck(differences.length ? `OLED MISMATCH · ${differences.join(" · ")}` : "MATCH");
    } else if (snapshot.kind === 2 || snapshot.isEditing) {
      FinishCheck(snapshot.kind === 2 ? "EXIT CAR POPUP FIRST" : "EXIT CAR EDITING FIRST");
    } else if (menu.align(snapshot)) {
      oled.showMenu(menu.view());
      FinishCheck("ALIGNED");
    } else FinishCheck("ALIGN FAILED · Unknown menu");
  }

  function RenderParameters() {
    const holder = get("parameters");
    const group = get("group").value;
    holder.replaceChildren();
    for (const row of MobileParameters.filter(item => item.group === group)) {
      const line = document.createElement("div");
      line.className = "parameter";
      line.dataset.slot = row.slot;
      const label = document.createElement("label");
      label.textContent = row.label;
      label.htmlFor = `parameter-${row.slot}`;
      const input = document.createElement("input");
      input.id = label.htmlFor;
      input.dataset.slot = row.slot;
      input.type = "text";
      input.inputMode = "decimal";
      input.addEventListener("input", () => {
        if (input.value.trim() !== "" && Number(input.value) === Number(values.get(row.slot))) drafts.delete(row.slot);
        else drafts.set(row.slot, input.value);
        input.classList.toggle("dirty", drafts.has(row.slot));
        Refresh();
      });
      line.append(label,input);
      holder.append(line);
    }
    UpdateValues();
  }

  function UpdateValues() {
    for (const line of get("parameters").children) {
      const slot = Number(line.dataset.slot);
      const value = values.get(slot);
      const input = line.querySelector("input");
      if (input !== document.activeElement) input.value = drafts.get(slot) ?? (value === undefined ? "" : String(+value.toFixed(6)));
      input.placeholder = value === undefined ? "—" : "";
      input.classList.toggle("dirty", drafts.has(slot));
    }
  }

  function GroupDrafts() {
    const group = get("group").value;
    return MobileParameters.filter(row => row.group === group && drafts.has(row.slot) && values.has(row.slot));
  }

  async function Apply() {
    if (get("apply").disabled) return;
    const changes = GroupDrafts().map(row => ({row, text: drafts.get(row.slot), value: Number(drafts.get(row.slot))}));
    const invalid = changes.find(({text, value}) => !text.trim() || !Number.isFinite(Math.fround(value)));
    if (invalid) {
      set("editorStatus", `${invalid.row.label} · Invalid value`);
      return;
    }
    editorBusy = true;
    const currentSession = session;
    let applied = 0;
    let label = "";
    Refresh();
    try {
      for (const {row, value} of changes) {
        label = row.label;
        if (!Online()) throw new Error("Device unavailable");
        const payload = new Uint8Array(6);
        payload[0] = row.loop;
        payload[1] = row.index;
        new DataView(payload.buffer).setFloat32(2, value, true);
        set("editorStatus", `Applying ${applied + 1}/${changes.length} · ${label}`);
        const reply = await requests.send(P.FRAME_PID_SET_V2, payload);
        if (currentSession !== session) return;
        if (reply.code !== 0) {
          set("editorStatus", `Applied ${applied}/${changes.length} · ${label} · ${results[reply.code] ?? "Rejected"}`);
          return;
        }
        values.set(row.slot, reply.effective);
        drafts.delete(row.slot);
        applied++;
        UpdateValues();
        oled.showMenu(menu.view());
      }
      set("editorStatus", `Applied ${applied}/${changes.length}`);
    } catch (error) { if (currentSession === session) set("editorStatus", `Applied ${applied}/${changes.length} · ${label} unconfirmed · ${error.message}`); }
    finally { editorBusy = false; Refresh(); }
  }

  async function Command(command, output = "systemResult") {
    if (!connected || (!Online() && command !== P.CMD_STOP)) return;
    const currentSession = session;
    set(output, "Waiting for device…");
    try {
      if (command === P.CMD_STOP && !Online()) {
        set(output, await link.sendFrame(P.FRAME_CMD, [command]) ? "Stop sent · unconfirmed" : "Stop not sent");
        return;
      }
      const reply = await requests.send(P.FRAME_CMD, [command], command === P.CMD_SAVE_PARAMS ? 5500 : 1500);
      if (currentSession === session) set(output, command === P.CMD_STOP && reply.code === 0 ? "Motor output disabled" : results[reply.code] ?? "Rejected");
    } catch (error) { if (currentSession === session) set(output, `Unconfirmed · ${error.message}`); }
  }

  function ClosePanel() {
    pad.close();
    if (activePanel?.open) activePanel.close();
    activePanel = null;
  }

  function OpenPanel(id) {
    ClosePanel();
    activePanel = get(id);
    activePanel.showModal();
    if (id === "editor") RenderParameters();
    Refresh();
  }

  for (const group of new Set(MobileParameters.map(row => row.group))) get("group").add(new Option(group, group));
  get("group").addEventListener("change", () => { RenderParameters(); Refresh(); });
  get("connect").onclick = () => {
    if (connected) { ClosePanel(); NativeBLE.disconnect(); }
    else NativeBLE.connect();
  };
  get("verify").onclick = () => RequestCheck(false);
  get("align").onclick = () => RequestCheck(true);
  get("oledResult").onclick = () => { set("detailText", get("oledResult").textContent); OpenPanel("detail"); };
  for (const button of buttons) button.onclick = async () => {
    const key = Number(button.dataset.key);
    if (Online() && await link.sendFrame(P.FRAME_KEY, [key]) && connected) {
      txKeys++;
      menu.press(key);
      oled.showMenu(menu.view());
    }
  };
  for (const button of document.querySelectorAll("[data-panel]")) button.onclick = () => OpenPanel(button.dataset.panel);
  for (const button of document.querySelectorAll("[data-close]")) button.onclick = ClosePanel;
  for (const dialog of document.querySelectorAll("dialog")) dialog.addEventListener("cancel", event => { event.preventDefault(); ClosePanel(); });
  get("signal").onchange = event => scope.setGroup(event.target.value);
  get("freeze").onclick = () => { scope.toggleFreeze(); get("freeze").setAttribute("aria-pressed", String(scope.isFrozen)); };
  get("clearScope").onclick = () => scope.clear();
  get("sync").onclick = Sync;
  get("start").onclick = () => Command(P.CMD_START);
  get("calibrate").onclick = () => Command(P.CMD_CALIBRATE);
  get("stop").onclick = () => Command(P.CMD_STOP);
  get("cutOutput").onclick = () => { OpenPanel("system"); Command(P.CMD_STOP); };
  get("apply").onclick = Apply;
  get("save").onclick = async () => {
    if (editorBusy) return;
    editorBusy = true;
    Refresh();
    try { await Command(P.CMD_SAVE_PARAMS, "editorStatus"); }
    finally { editorBusy = false; Refresh(); }
  };
  document.addEventListener("visibilitychange", () => { if (document.hidden) ClosePanel(); });
  window.addEventListener("resize", () => scope.scheduleRender());
  setInterval(() => {
    Refresh();
    if (!connected || document.hidden || performance.now() - lastSync < 1000) return;
    if (!Online()) { scope.markStale(); Sync(); }
    else { lastSync = performance.now(); link.sendFrame(P.FRAME_KEEPALIVE); }
  }, 200);
  Refresh();
})();
