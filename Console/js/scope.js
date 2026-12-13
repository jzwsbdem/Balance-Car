window.ConsoleApp = window.ConsoleApp || {};

window.ConsoleApp.WaveformScope = class WaveformScope {
  constructor(canvas, legendEl, statusEl) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.legendEl = legendEl;
    this.statusEl = statusEl;
    this.activeGroup = "pitch";
    this.isFrozen = false;
    this.maxSamples = 300;
    this.samples = [];
    this.recording = [];
    this.isRecording = false;
    this.recordingFull = false;
    this.isStale = false;
    this.breakOnNextSample = false;
    this.breakOnNextPlot = false;
    this.isRenderScheduled = false;
    this.hiddenChannels = new Set();

    this.groups = {
      pitch: {
        unit: "deg",
        minRange: 10,
        channels: [
          { key: "targetPitchDeg", name: "Target(°)", color: "#ff3b30" },
          { key: "currentPitchDeg", name: "Pitch(°)", color: "#ff8c00" },
          { key: "rollDeg", name: "Roll(°)", color: "#38bdf8" },
          { key: "mahonyRollDeg", name: "Mahony Roll(°)", color: "#c084fc", validKey: "mahonyValid" }
        ]
      },
      filter: {
        unit: "deg",
        minRange: 10,
        channels: [
          { key: "rawPitchDeg", name: "Raw(°)", color: "#38bdf8" },
          { key: "compPitchDeg", name: "Comp(°)", color: "#ff8c00" },
          { key: "kalmanPitchDeg", name: "Kalman(°)", color: "#32d74b", validKey: "kalmanValid" },
          { key: "mahonyPitchDeg", name: "Mahony(°)", color: "#c084fc", validKey: "mahonyValid" }
        ]
      },
      speed: {
        unit: "m/s",
        minRange: 0.2,
        channels: [
          { key: "targetSpeed", name: "Target", color: "#ff3b30" },
          { key: "currentSpeed", name: "Speed", color: "#ff8c00" },
          { key: "leftSpeed", name: "Left", color: "#38bdf8" },
          { key: "rightSpeed", name: "Right", color: "#32d74b" }
        ]
      },
      position: {
        unit: "m",
        minRange: 0.1,
        channels: [
          { key: "targetPos", name: "TargetPos", color: "#ff3b30" },
          { key: "currentPos", name: "CurrentPos", color: "#ff8c00" }
        ]
      },
      duty: {
        unit: "%",
        minRange: 10,
        channels: [
          { key: "balanceDuty", name: "Balance(%)", color: "#ff8c00" },
          { key: "steeringDuty", name: "Steer(%)", color: "#38bdf8" }
        ]
      },
      yaw: {
        unit: "deg",
        minRange: 30,
        channels: [
          { key: "yawDeg", name: "Yaw", color: "#ff8c00" },
          { key: "mahonyYawDeg", name: "Mahony Yaw", color: "#c084fc", validKey: "mahonyValid" }
        ]
      },
      rate: {
        unit: "deg/s",
        minRange: 10,
        channels: [
          { key: "pitchRateDeg", name: "Pitch rate", color: "#ffe082" },
          { key: "filteredPitchRateDeg", name: "Filtered pitch rate", color: "#32d74b", validKey: "pitchRateValid" },
          { key: "yawRateDeg", name: "Yaw rate", color: "#38bdf8" }
        ]
      },
      line: {
        unit: "normalized",
        minRange: 1,
        channels: [{ key: "linePos", name: "Line position", color: "#32d74b" }]
      }
    };

    this.legendEl.addEventListener("click", (e) => {
      const item = e.target.closest(".legend-item[data-ch]");
      if (!item) return;
      const key = item.dataset.ch;
      if (this.hiddenChannels.has(key)) this.hiddenChannels.delete(key);
      else this.hiddenChannels.add(key);
      this.updateLegend();
    });

    this.updateLegend();
  }

  pushSample(sample) {
    const gap = this.breakOnNextSample || sample.missing > 0;
    this.isStale = false;
    this.breakOnNextSample = false;
    const point = { ...sample, gap };
    if (this.isRecording) {
      this.recording.push(point);
      if (this.recording.length >= 90000) {
        this.stopRecording();
        this.recordingFull = true;
      }
    }
    if (!this.isFrozen) {
      this.samples.push(this.breakOnNextPlot ? { ...point, gap: true } : point);
      this.breakOnNextPlot = false;
      if (this.samples.length > this.maxSamples) this.samples.shift();
    } else {
      this.breakOnNextPlot = true;
    }
    this.scheduleRender();
  }

  startRecording() {
    this.recording = [];
    this.recordingFull = false;
    this.isRecording = true;
  }

  stopRecording() {
    this.isRecording = false;
  }

  markStale() {
    this.isStale = true;
    this.breakOnNextSample = true;
    this.scheduleRender();
  }

  clear() {
    this.samples = [];
    this.render();
  }

  setGroup(group) {
    if (!this.groups[group]) return;
    this.activeGroup = group;
    this.updateLegend();
  }

  toggleFreeze() {
    this.isFrozen = !this.isFrozen;
    this.render();
    return this.isFrozen;
  }

  exportCSV() {
    if (!this.recording.length) return;
    const columns = [
      ["t", "device_elapsed_s"], ["deviceTick", "device_tick_ms"], ["seq", "sequence"],
      ["missing", "missing_frames_before"], ["gap", "discontinuity_before"],
      ["mode", "mode_id"], ["phase", "phase_id"], ["error", "error_id"], ["lap", "lap"],
      ["targetPitchDeg", "target_pitch_deg"], ["currentPitchDeg", "pitch_deg"], ["rollDeg", "roll_deg"],
      ["rawPitchDeg", "raw_pitch_deg"], ["compPitchDeg", "comp_pitch_deg"], ["kalmanPitchDeg", "kalman_pitch_deg"],
      ["mahonyRollDeg", "mahony_roll_deg"], ["mahonyPitchDeg", "mahony_pitch_deg"], ["mahonyYawDeg", "mahony_yaw_deg"],
      ["filteredPitchRateDeg", "filtered_pitch_rate_deg_s"],
      ["pitchRateDeg", "pitch_rate_deg_s"], ["yawDeg", "yaw_deg"], ["yawRateDeg", "yaw_rate_deg_s"],
      ["targetSpeed", "target_speed_m_s"], ["currentSpeed", "speed_m_s"],
      ["leftSpeed", "left_speed_m_s"], ["rightSpeed", "right_speed_m_s"],
      ["targetPos", "target_position_m"], ["currentPos", "position_m"],
      ["balanceDuty", "balance_duty_percent"], ["steeringDuty", "steering_duty_percent"],
      ["linePos", "line_position_normalized"]
    ];
    const rows = [columns.map(([, label]) => label).join(",")];
    for (const point of this.recording) {
      rows.push(columns.map(([key]) => {
        const value = point[key];
        if (key === "gap") return value ? 1 : 0;
        return Number.isFinite(value) ? value : "";
      }).join(","));
    }
    const blob = new Blob([rows.join("\n")], { type: "text/csv;charset=utf-8" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = `balance_telemetry_${Date.now()}.csv`;
    a.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  }

  updateLegend() {
    const group = this.groups[this.activeGroup];
    this.legendEl.innerHTML = group.channels
      .map((c) => {
        const cls = this.hiddenChannels.has(c.key) ? "legend-item hidden-ch" : "legend-item";
        return `<span class="${cls}" data-ch="${c.key}" title="Click to toggle channel"><span class="swatch" style="background:${c.color}"></span>${c.name}</span>`;
      })
      .join("");
    this.render();
  }

  scheduleRender() {
    if (this.isRenderScheduled) return;
    this.isRenderScheduled = true;
    requestAnimationFrame(() => {
      this.isRenderScheduled = false;
      this.render();
    });
  }

  render() {
    const rect = this.canvas.getBoundingClientRect();
    const w = Math.max(1, Math.floor(rect.width));
    const h = Math.max(1, Math.floor(rect.height));
    if (this.canvas.width !== w || this.canvas.height !== h) {
      this.canvas.width = w;
      this.canvas.height = h;
    }

    const ctx = this.ctx;
    const group = this.groups[this.activeGroup];
    const channels = group.channels;

    ctx.fillStyle = "#050403";
    ctx.fillRect(0, 0, w, h);


    ctx.strokeStyle = "rgba(255, 140, 0, 0.12)";
    ctx.lineWidth = 1;
    for (let i = 1; i < 10; i++) {
      const x = Math.round((w * i) / 10) + 0.5;
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, h);
      ctx.stroke();
    }
    for (let j = 1; j < 6; j++) {
      const y = Math.round((h * j) / 6) + 0.5;
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(w, y);
      ctx.stroke();
    }


    const midY = Math.round(h / 2) + 0.5;
    ctx.strokeStyle = "rgba(255, 140, 0, 0.35)";
    ctx.beginPath();
    ctx.moveTo(0, midY);
    ctx.lineTo(w, midY);
    ctx.stroke();

    const visibleChannels = channels.filter((ch) => !this.hiddenChannels.has(ch.key));


    let maxAbs = group.minRange;
    for (const s of this.samples) {
      for (const ch of visibleChannels) {
        if (ch.validKey && !s[ch.validKey]) continue;
        const val = s[ch.key];
        if (!Number.isFinite(val)) continue;
        const v = Math.abs(val);
        if (v > maxAbs) maxAbs = v;
      }
    }
    maxAbs *= 1.1;

    const padY = 12;
    const halfH = Math.max(1, h / 2 - padY);


    if (this.samples.length >= 2) {
      const count = this.samples.length;
      const windowSeconds = 6;
      const endTime = this.samples[count - 1].t;
      const startTime = endTime - windowSeconds;

      ctx.lineWidth = 1.6;
      for (const ch of visibleChannels) {
        ctx.strokeStyle = ch.color;
        ctx.beginPath();
        let penDown = false;
        for (let i = 0; i < count; i++) {
          const sample = this.samples[i];
          const val = sample[ch.key];
          if ((ch.validKey && !sample[ch.validKey]) || !Number.isFinite(val)) {
            penDown = false;
            continue;
          }
          const x = (sample.t - startTime) * w / windowSeconds;
          const y = h / 2 - (val / maxAbs) * halfH;
          if (!penDown || sample.gap) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
          penDown = true;
        }
        ctx.stroke();
      }
    }


    ctx.fillStyle = "rgba(255, 179, 71, 0.65)";
    ctx.font = "10px Consolas, monospace";
    ctx.fillText(`MAX +${maxAbs.toFixed(1)} ${group.unit}`, 6, 13);
    ctx.fillText(`ZERO 0`, 6, midY - 3);
    ctx.fillText(`MIN -${maxAbs.toFixed(1)} ${group.unit}`, 6, h - 5);

    ctx.textAlign = "right";
    ctx.fillText("−6 s to latest", w - 6, h - 5);
    ctx.textAlign = "left";

    if (this.statusEl) {
      if (!this.samples.length) {
        this.statusEl.innerHTML = `<span class="scope-standby">${this.isFrozen ? "FROZEN (0 SAMPLES)" : "TELEMETRY STANDBY (AWAITING 0x02)"}</span>`;
      } else {
        const last = this.samples[this.samples.length - 1];
        const freezeTag = this.isFrozen ? `<span class="scope-freeze">[FROZEN]</span>` : "";
        const staleTag = this.isStale ? '<span class="scope-freeze">[STALE]</span>' : "";
        const gapTag = last.missing > 0 ? `<span class="scope-freeze">[MISSED ${last.missing}]</span>` : "";
        const recordTag = this.recordingFull ? '<span class="scope-freeze">[RECORDING LIMIT]</span>' : "";
        const cells = visibleChannels
          .map((c) => {
            const valid = (!c.validKey || last[c.validKey]) && Number.isFinite(last[c.key]);
            const v = valid ? last[c.key].toFixed(2) : "--";
            return `<span class="scope-readout"><span class="scope-rk" style="color:${c.color}">${c.name}:</span><span class="scope-rv">${v}</span></span>`;
          })
          .join("");
        this.statusEl.innerHTML = freezeTag + staleTag + gapTag + recordTag + cells;
      }
    }
  }
};
