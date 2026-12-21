(() => {
  class AutoPIDAnalysis {
    constructor(rows, getState, apply) {
      this.rows = rows;
      this.getState = getState;
      this.apply = apply;
      this.modal = document.getElementById("autoPidModal");
      this.enabled = false;
      this.token = null;
      this.busy = false;
      this.motionActive = false;
      this.brakeRequested = false;
      this.motionProgress = "";
      this.lastBridgeTick = -Infinity;
      this.samples = [];
      this.results = [];
      this.entries = [];
      this.selected = new Set(["global", "3", "2", "0"]);
      this.sessionId = crypto.randomUUID();
      this.message = "Analysis paused";
      this.groups = new Map();
      const names = new Map(Array.from(document.getElementById("editorGroupSelect").options,
        option => [option.value, option.textContent.trim()]));
      for (const row of rows) {
        const group = row.dataset.displayGroup ?? row.dataset.loop;
        if (!this.groups.has(group)) this.groups.set(group, {name: names.get(group) || row.cells[0].textContent.trim(), rows: []});
        this.groups.get(group).rows.push(row);
      }
      const buttons = document.getElementById("autoPidGroups");
      for (const [id, group] of this.groups) {
        const button = document.createElement("button");
        button.textContent = group.name;
        button.setAttribute("aria-pressed", String(this.selected.has(id)));
        button.addEventListener("click", () => {
          if (this.selected.has(id)) this.selected.delete(id); else this.selected.add(id);
          button.setAttribute("aria-pressed", String(this.selected.has(id)));
          this.render();
        });
        buttons.append(button);
      }
      document.getElementById("autoPidBtn").addEventListener("click", () => {
        this.modal.classList.add("open");
        this.render();
        document.getElementById("autoPidClose").focus();
      });
      const close = () => { this.modal.classList.remove("open"); this.setEnabled(false); document.getElementById("autoPidBtn").focus(); };
      document.getElementById("autoPidClose").addEventListener("click", close);
      this.modal.addEventListener("click", event => { if (event.target === this.modal) close(); });
      window.addEventListener("keydown", event => {
        if (!this.modal.classList.contains("open")) return;
        event.stopImmediatePropagation();
        if (event.code === "Escape") { event.preventDefault(); close(); }
        if (event.code === "Tab") {
          const buttons = [...this.modal.querySelectorAll("button:not(:disabled)")];
          if (event.shiftKey && document.activeElement === buttons[0]) { event.preventDefault(); buttons.at(-1).focus(); }
          else if (!event.shiftKey && document.activeElement === buttons.at(-1)) { event.preventDefault(); buttons[0].focus(); }
        }
      }, true);
      document.getElementById("autoPidBrake").addEventListener("click", () => {
        this.brakeRequested = true;
        this.wakeMotion?.();
      });
      document.getElementById("autoPidStop").addEventListener("click", () => {
        this.setEnabled(false);
        document.getElementById("estopBtn").click();
      });
      document.getElementById("autoPidEnable").addEventListener("click", () => this.setEnabled(!this.enabled));
      document.getElementById("autoPidClear").addEventListener("click", () => { this.entries = []; this.renderLog(); });
      setInterval(() => { this.render(); this.tick(); }, 250);
    }

    setEnabled(enabled) {
      this.enabled = enabled;
      if (!enabled) this.wakeMotion?.();
      if (enabled) this.sessionId = crypto.randomUUID();
      this.samples = [];
      this.message = enabled ? "Connecting to local analysis bridge…" : "Analysis paused";
      document.getElementById("autoPidEnable").textContent = enabled ? "PAUSE ANALYSIS" : "ENABLE ANALYSIS";
      this.tick(true);
      this.render();
    }

    onTelemetry(sample) {
      this.latest = sample;
      if (this.enabled) {
        this.samples.push(sample);
        if (this.samples.length > 500) this.samples.shift();
      }
    }

    parameter(row) {
      const state = this.getState();
      const value = state.pidReady && row.dataset.deviceValue !== undefined ? Number(row.dataset.deviceValue) : null;
      return {group: Number(row.dataset.loop), index: Number(row.dataset.idx), name: row.cells[1].textContent.trim(), value, min: Number(row.dataset.min), max: Number(row.dataset.max), step: Number(row.dataset.step)};
    }

    record(row, value, source, reason) {
      const parameter = this.parameter(row);
      const group = this.groups.get(row.dataset.displayGroup ?? row.dataset.loop);
      const entry = {time: new Date().toLocaleTimeString(), source, name: `${group.name} / ${parameter.name}`, before: parameter.value, requested: value, confirmed: null, status: "Sending", reason};
      this.entries.unshift(entry);
      this.entries.length = Math.min(this.entries.length, 200);
      this.renderLog();
      return entry;
    }

    finish(entry, result, error) {
      entry.confirmed = result && Number.isFinite(result.effective) ? result.effective : null;
      entry.status = error ? "Unconfirmed" : result.status ?? (result.code === 0 ? "Confirmed" : `Rejected (${result.code})`);
      if (error) entry.reason = [entry.reason, error.message].filter(Boolean).join(" · ");
      this.renderLog();
    }

    async applyWrites(command) {
      const batch = command.kind === "batch";
      const items = [];
      let stopped = "";
      for (const change of batch ? command.changes : [command]) {
        const {group, index, value, expected} = change;
        const row = this.rows.find(r => Number(r.dataset.loop) === group && Number(r.dataset.idx) === index);
        const reason = batch ? `Batch ${command.id.slice(0, 8)} · ${command.reason}` : command.reason;
        const attempts = [];
        const blocked = () => {
          const state = this.getState();
          if (!this.enabled || command.sessionId !== this.sessionId || Date.now() > command.expiresAt ||
              !state.fresh || !state.pidReady || state.busy || (batch && state.deviceStatus?.error))
            stopped ||= "Analysis paused, fault, busy, stale or expired";
          return stopped || ((!row || this.parameter(row).value !== expected) && "Parameter changed or unavailable");
        };
        const skip = blocked();
        let result;
        if (skip) {
          result = {status: "Skipped", reason: skip};
          if (row) {
            const entry = this.record(row, value, "AUTO PID", `${reason} · ${skip}`);
            entry.status = "Skipped";
            this.renderLog();
          }
        } else {
          try {
            result = await this.apply({...change, reason});
            attempts.push(result);
            if (["Rejected", "Readback mismatch"].includes(result.status) &&
                result.effective === expected && !blocked()) {
              result = await this.apply({...change, reason: `Retry 1 · ${reason}`});
              attempts.push(result);
            }
          } catch (error) {
            result = {status: "Unconfirmed", reason: error.message};
            attempts.push(result);
            stopped = error.message;
          }
        }
        items.push({group, index, requested: value, before: expected, ...result, attempts});
      }
      if (!batch) return items[0];
      const count = items.filter(item => ["Confirmed", "Verified"].includes(item.status)).length;
      const status = count === items.length ? (items.every(item => item.status === "Confirmed") ? "Confirmed" : "Verified")
        : count ? "Partial" : stopped ? "Stopped" : "Failed";
      return {status, code: status === "Confirmed" ? 0 : null, items};
    }

    format(value) { return Number.isFinite(value) ? Number(value.toFixed(5)).toString() : "—"; }

    render() {
      if (!this.modal.classList.contains("open")) return;
      const state = this.getState();
      document.getElementById("autoPidStop").disabled = !state.connected;
      document.getElementById("autoPidStatus").textContent = `${state.fresh ? "DEVICE ONLINE" : "DEVICE OFFLINE / STALE"} · ${this.motionProgress || this.message}`;
      const values = document.getElementById("autoPidValues");
      values.replaceChildren();
      for (const [id, group] of this.groups) {
        if (!this.selected.has(id)) continue;
        const card = document.createElement("div");
        card.className = "auto-pid-card";
        const title = document.createElement("h3"); title.textContent = group.name; card.append(title);
        for (const row of group.rows) {
          const parameter = this.parameter(row);
          const line = document.createElement("div"); line.className = "auto-pid-parameter";
          const label = document.createElement("span"); label.textContent = parameter.name;
          const value = document.createElement("strong"); value.textContent = this.format(parameter.value);
          line.append(label, value); card.append(line);
        }
        const note = document.createElement("small"); note.textContent = state.pidReady ? (state.fresh ? "Device-confirmed values" : "Last known values · stale") : "Waiting for device parameters"; card.append(note);
        values.append(card);
      }
    }

    renderLog() {
      const body = document.getElementById("autoPidLog"); body.replaceChildren();
      for (const entry of this.entries) {
        const row = document.createElement("tr");
        for (const value of [`${entry.time} / ${entry.source}`, entry.name, this.format(entry.before), this.format(entry.requested), this.format(entry.confirmed), `${entry.status}${entry.reason ? ` · ${entry.reason}` : ""}`]) {
          const cell = document.createElement("td"); cell.textContent = value; row.append(cell);
        }
        body.append(row);
      }
    }

    async request(path, data) {
      const response = await fetch(`/api/pid/${path}`, {method: "POST", headers: {"Content-Type": "application/json", "Authorization": `Bearer ${this.token}`}, body: JSON.stringify(data), signal: AbortSignal.timeout(2000)});
      if (!response.ok) throw new Error(`Bridge HTTP ${response.status}`);
      return response.json();
    }

    async executeMotion(command) {
      this.motionActive = true;
      this.brakeRequested = false;
      document.getElementById("autoPidBrake").disabled = false;
      const plan = (command.segments ?? [command]).map(s =>
        `Turn ${s.turn}% · ${s.durationMs} ms`).join(" → ");
      const entry = {
        time: new Date().toLocaleTimeString(), source: "ANALYSIS", name: "Mode 5 motion",
        before: null, requested: null, confirmed: null, status: "Sending", reason: `Fixed throttle ${command.throttle}% · ${plan} · ${command.reason}`
      };
      this.entries.unshift(entry);
      this.entries.length = Math.min(this.entries.length, 200);
      this.renderLog();
      let result;
      try {
        result = await this.apply(command);
      } catch (error) {
        result = {status: "Rejected / unconfirmed", reason: error.message};
      } finally {
        this.motionActive = false;
        document.getElementById("autoPidBrake").disabled = true;
        this.motionProgress = "";
      }
      entry.status = result.status;
      if (result.reason) entry.reason += ` · ${result.reason}`;
      this.results.push({id: command.id, ...result});
      this.renderLog();
    }

    async tick(force = false) {
      if (this.busy || (!this.enabled && !force && !this.results.length)) return;
      this.busy = true;
      try {
        if (!this.token) {
          const response = await fetch("/api/pid/bootstrap", {signal: AbortSignal.timeout(2000)});
          if (!response.ok) throw new Error("Bridge unavailable");
          this.token = (await response.json()).token;
        }
        const sentResults = this.results.slice();
        const state = this.getState();
        const data = await this.request("tick", {sessionId: this.sessionId, enabled: this.enabled, ...state,
          motionVersion: 3, busy: state.busy || this.motionActive, motionProgress: this.motionProgress,
          parameters: this.rows.map(row => this.parameter(row)), latest: this.latest, samples: this.samples.splice(0), results: sentResults});
        this.lastBridgeTick = performance.now();
        this.results.splice(0, sentResults.length);
        if (this.enabled) this.message = "Bridge connected · waiting for analyst";
        if (data.command) {
          const command = data.command;
          let result;
          try {
            if (this.motionActive || !this.enabled || command.sessionId !== this.sessionId || Date.now() > command.expiresAt) throw new Error("Analysis busy, paused or request expired");
            if (command.kind === "motion") {
              // Keep telemetry and the bridge heartbeat running during a long drive.
              void this.executeMotion(command);
              return;
            }
            result = await this.applyWrites(command);
          } catch (error) { result = {status: "Rejected / unconfirmed", reason: error.message}; }
          this.results.push({id: command.id, ...result});
        }
      } catch (error) {
        this.token = null;
        this.message = "Bridge unavailable · run python Console/serve.py";
      } finally { this.busy = false; }
    }
  }
  window.ConsoleApp.AutoPIDAnalysis = AutoPIDAnalysis;
})();
