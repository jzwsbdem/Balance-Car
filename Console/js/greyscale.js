window.ConsoleApp = window.ConsoleApp || {};

window.ConsoleApp.GreyscalePanel = class GreyscalePanel {
  constructor(barsContainer, els) {
    this.barsContainer = barsContainer;
    this.els = els;
    this.channels = [];
    this.build();
    this.reset();
  }

  build() {
    this.barsContainer.innerHTML = "";
    this.channels = [];
    for (let i = 0; i < 8; i++) {
      const col = document.createElement("div");
      col.className = "gs-ch";

      const valEl = document.createElement("span");
      valEl.className = "gs-val";
      valEl.textContent = "---";

      const track = document.createElement("div");
      track.className = "gs-track";

      const fill = document.createElement("div");
      fill.className = "gs-fill";
      fill.style.height = "0%";
      track.appendChild(fill);

      const digEl = document.createElement("span");
      digEl.className = "gs-dig";
      digEl.textContent = "--";

      const lblEl = document.createElement("span");
      lblEl.className = "gs-lbl";
      lblEl.textContent = `CH${i + 1}`;

      col.appendChild(valEl);
      col.appendChild(track);
      col.appendChild(digEl);
      col.appendChild(lblEl);
      this.barsContainer.appendChild(col);

      this.channels.push({ valEl, fill, digEl });
    }
  }

  reset() {
    for (let i = 0; i < this.channels.length; i++) {
      const ch = this.channels[i];
      ch.valEl.textContent = "---";
      ch.fill.style.height = "0%";
      ch.fill.classList.remove("line");
      ch.digEl.textContent = "--";
      ch.digEl.className = "gs-dig";
    }
    this.els.bus.textContent = "SOFT PF8/PC0 @ 0x4C";
    this.els.state.textContent = "OFFLINE";
    this.els.version.textContent = "--";
    this.els.norm.textContent = "--";
    this.els.digital.textContent = "--";
    this.els.error.textContent = "--";
  }

  update(payload) {
    const digital = payload[8];
    const flags = payload[9];
    const version = payload[10];
    const error = payload[11];
    const address = payload[12] || 0x4C;

    const isInit = (flags & (1 << 0)) !== 0;
    const isValid = (flags & (1 << 1)) !== 0;
    const isNorm = (flags & (1 << 2)) !== 0;

    const addrHex = "0x" + address.toString(16).toUpperCase().padStart(2, "0");
    this.els.bus.textContent = `SOFT PF8/PC0 @ ${addrHex}`;

    if (!isInit) {
      this.els.state.textContent = "NOT INIT";
    } else if (isValid) {
      this.els.state.textContent = "ACTIVE";
    } else {
      this.els.state.textContent = "FAULT";
    }

    if (isInit && version > 0) {
      const major = (version >> 4) & 0x0F;
      const minor = version & 0x0F;
      this.els.version.textContent = `V${major}.${minor} (0x${version.toString(16).toUpperCase().padStart(2, "0")})`;
    } else {
      this.els.version.textContent = "--";
    }

    this.els.norm.textContent = isInit ? (isNorm ? "ON" : "OFF") : "--";
    this.els.digital.textContent = isValid
      ? `0x${digital.toString(16).toUpperCase().padStart(2, "0")} (${digital.toString(2).padStart(8, "0")})`
      : "--";
    this.els.error.textContent = isInit
      ? `0x${error.toString(16).toUpperCase().padStart(2, "0")}`
      : "--";

    for (let i = 0; i < 8; i++) {
      const ch = this.channels[i];
      if (!isValid) {
        ch.valEl.textContent = "---";
        ch.fill.style.height = "0%";
        ch.fill.classList.remove("line");
        ch.digEl.textContent = "--";
        ch.digEl.className = "gs-dig";
        continue;
      }

      const raw = payload[i];
      const pct = Math.max(0, Math.min(100, (raw / 255) * 100));
      const isLine = ((digital >> i) & 1) === 0;

      ch.valEl.textContent = String(raw).padStart(3, "0");
      ch.fill.style.height = `${pct.toFixed(1)}%`;
      ch.fill.classList.toggle("line", isLine);
      ch.digEl.textContent = isLine ? "BLK" : "WHT";
      ch.digEl.className = isLine ? "gs-dig line" : "gs-dig bg";
    }
  }
};
