window.ConsoleApp = window.ConsoleApp || {};

window.ConsoleApp.RemotePad = class RemotePad {
  constructor(els, onSend) {
    this.els = els;
    this.onSend = onSend;
    this.isOpen = false;
    this.throttle = 0;
    this.turn = 0;
    this.keyThr = 0;
    this.keyTurn = 0;
    this.stickThr = 0;
    this.stickTurn = 0;
    this.pressed = new Set();
    this.timer = null;
    this.resetSticks = [];
    this.pending = null;
    this.isSending = false;

    this.bindStick(els.leftPad, els.leftKnob, "y");
    this.bindStick(els.rightPad, els.rightKnob, "x");

    els.hornBtn.addEventListener("click", () => this.triggerHorn());
    this.updateVisuals();
  }

  bindStick(padEl, knobEl, axis) {
    let activeId = null;

    const applyPointer = (clientX, clientY) => {
      const rect = padEl.getBoundingClientRect();
      if (axis === "y") {
        const half = Math.max(1, rect.height * 0.5 - 16);
        const dy = (rect.top + rect.height * 0.5) - clientY;
        const norm = Math.max(-1, Math.min(1, dy / half));
        this.stickThr = Math.round(norm * 100);
      } else {
        const half = Math.max(1, rect.width * 0.5 - 16);
        const dx = clientX - (rect.left + rect.width * 0.5);
        const norm = Math.max(-1, Math.min(1, dx / half));
        this.stickTurn = Math.round(-norm * 100);
      }
      this.recompute();
    };

    padEl.addEventListener("pointerdown", (e) => {
      if (!this.isOpen) return;
      activeId = e.pointerId;
      padEl.setPointerCapture(activeId);
      padEl.classList.add("active");
      applyPointer(e.clientX, e.clientY);
    });

    padEl.addEventListener("pointermove", (e) => {
      if (e.pointerId !== activeId) return;
      applyPointer(e.clientX, e.clientY);
    });

    const release = (e) => {
      if (e.pointerId !== activeId) return;
      activeId = null;
      padEl.classList.remove("active");
      if (axis === "y") this.stickThr = 0;
      else this.stickTurn = 0;
      this.recompute();
      this.sendNow(0);
    };

    padEl.addEventListener("pointerup", release);
    padEl.addEventListener("pointercancel", release);
    padEl.addEventListener("lostpointercapture", release);
    this.resetSticks.push(() => {
      if (activeId === null) return;
      const id = activeId;
      activeId = null;
      padEl.classList.remove("active");
      if (padEl.hasPointerCapture(id)) padEl.releasePointerCapture(id);
    });
  }

  recompute() {
    this.throttle = this.stickThr !== 0 ? this.stickThr : this.keyThr;
    this.turn = this.stickTurn !== 0 ? this.stickTurn : this.keyTurn;
    this.updateVisuals();
  }

  updateVisuals() {
    const thrPct = Math.max(-100, Math.min(100, this.throttle));
    const turnPct = Math.max(-100, Math.min(100, this.turn));

    this.els.leftKnob.style.top = `${50 - thrPct * 0.36}%`;
    this.els.rightKnob.style.left = `${50 - turnPct * 0.36}%`;
    this.els.thrVal.textContent = `${thrPct >= 0 ? "+" : ""}${thrPct}%`;
    this.els.turnVal.textContent = `${turnPct >= 0 ? "+" : ""}${turnPct}%`;
  }

  sendNow(horn = 0) {
    if (!this.onSend) return;
    const t = Math.max(-100, Math.min(100, Math.round(this.throttle)));
    const r = Math.max(-100, Math.min(100, Math.round(this.turn)));
    this.pending = [t, r, horn ? 1 : 0];
    if (!this.isSending) this.flushInput();
  }

  async flushInput() {
    this.isSending = true;
    try {
      while (this.pending) {
        const command = this.pending;
        this.pending = null;
        await this.onSend(...command);
      }
    } finally {
      this.isSending = false;
    }
  }

  triggerHorn() {
    if (!this.isOpen) return;
    this.sendNow(1);
  }

  open() {
    if (this.isOpen) return;
    this.isOpen = true;
    this.resetAxes();
    this.timer = setInterval(() => {
      if (this.isOpen) this.sendNow(0);
    }, 100);
  }

  close() {
    if (!this.isOpen) return;
    this.isOpen = false;
    if (this.timer) {
      clearInterval(this.timer);
      this.timer = null;
    }
    this.resetAxes();
    this.sendNow(0);
  }

  resetAxes() {
    this.resetSticks.forEach((reset) => reset());
    this.stickThr = 0;
    this.stickTurn = 0;
    this.keyThr = 0;
    this.keyTurn = 0;
    this.pressed.clear();
    this.recompute();
  }

  handleKey(code, isDown) {
    if (!this.isOpen) return false;
    const watched = ["KeyW", "KeyS", "KeyA", "KeyD", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "Space"];
    if (!watched.includes(code)) return false;

    if (code === "Space") {
      if (isDown) this.triggerHorn();
      return true;
    }

    if (isDown) this.pressed.add(code);
    else this.pressed.delete(code);

    const fwd = this.pressed.has("KeyW") || this.pressed.has("ArrowUp");
    const back = this.pressed.has("KeyS") || this.pressed.has("ArrowDown");
    const left = this.pressed.has("KeyA") || this.pressed.has("ArrowLeft");
    const right = this.pressed.has("KeyD") || this.pressed.has("ArrowRight");

    this.keyThr = (fwd ? 100 : 0) + (back ? -100 : 0);
    this.keyTurn = (left ? 100 : 0) + (right ? -100 : 0);
    this.recompute();
    this.sendNow(0);
    return true;
  }
};
