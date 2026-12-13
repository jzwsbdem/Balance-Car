window.ConsoleApp = window.ConsoleApp || {};

window.ConsoleApp.OLEDDisplay = class OLEDDisplay {
  constructor(canvas, onRendered) {
    this.width = 128;
    this.height = 64;
    this.pages = 8;
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.onRendered = onRendered;
    this.color = "#ff8c00";
    this.gram = Array.from({ length: this.pages }, () => new Uint8Array(this.width));
    this.isRenderScheduled = false;
    this.clear();
  }

  setColor(color) {
    this.color = color;
    this.render();
  }

  updatePage(page, data) {
    if (page >= this.pages || data.length < this.width) return false;
    this.gram[page].set(data.subarray(0, this.width));
    this.scheduleRender();
    return true;
  }

  clear() {
    for (let p = 0; p < this.pages; p++) this.gram[p].fill(0);
    this.render();
  }

  scheduleRender() {
    if (this.isRenderScheduled) return;
    this.isRenderScheduled = true;
    requestAnimationFrame(() => {
      this.isRenderScheduled = false;
      this.render();
      if (this.onRendered) this.onRendered();
    });
  }

  render() {
    const ctx = this.ctx;
    ctx.fillStyle = "#000000";
    ctx.fillRect(0, 0, this.width, this.height);
    ctx.fillStyle = this.color;

    for (let page = 0; page < this.pages; page++) {
      const rowData = this.gram[page];
      const baseY = page * 8;
      for (let x = 0; x < this.width; x++) {
        const byte = rowData[x];
        if (!byte) continue;
        for (let bit = 0; bit < 8; bit++) {
          if (byte & (1 << bit)) {
            ctx.fillRect(x, baseY + bit, 1, 1);
          }
        }
      }
    }
  }
};
