window.ConsoleApp = window.ConsoleApp || {};

const OLED_MODE_SELECTION_PAGE = 0;
const OLED_MODE_HINTS = ["Balance Hold", "Single Loop", "Figure Eight", "Path Replay", "Remote Control"];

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
    this.menuGram = Array.from({ length: this.pages }, () => new Uint8Array(this.width));
    this.mirrorPages = 0;
    this.menu = null;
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
    this.mirrorPages |= 1 << page;
    this.scheduleRender();
    return true;
  }

  clear() {
    for (let p = 0; p < this.pages; p++) this.gram[p].fill(0);
    this.render();
  }

  resetMirror() {
    this.mirrorPages = 0;
    this.clear();
  }

  showMenu(menu) {
    this.menu = menu;
    if (menu) this.drawMenu(menu);
    this.scheduleRender();
  }

  mirrorDifferences(payload) {
    const hashes = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
    const rows = [];
    this.gram.forEach((bytes, page) => {
      let hash = 2166136261;
      for (const byte of bytes) hash = Math.imul(hash ^ byte, 16777619);
      if ((hash >>> 0) !== hashes.getUint32(1 + page * 4, true)) rows.push(page + 1);
    });
    return rows.length ? [`OLED rows ${rows.join(", ")}`] : [];
  }

  static readMenu(payload, align = false) {
    if (payload.length < 12 || payload[2] > 2 || (payload[2] === 0 && payload[3] >= 5)) return null;
    const decoder = new TextDecoder();
    const lines = [];
    let offset = 4;
    for (let row = 0; row < 8; row++) {
      if (offset >= payload.length) return null;
      const length = payload[offset++];
      if (length > 21 || offset + length > payload.length) return null;
      lines.push(decoder.decode(payload.subarray(offset, offset + length)));
      offset += length;
    }
    const menu = {page: payload[1], kind: payload[2], selected: payload[3], lines};
    if (!align) return offset === payload.length ? menu : null;

    const size = payload.length - offset;
    if (size < 1 || size > 17 || size % 2 === 0 || payload[offset] > 1) return null;
    menu.isEditing = payload[offset++] === 1;
    menu.history = [];
    while (offset < payload.length) {
      menu.history.push([payload[offset], payload[offset + 1]]);
      offset += 2;
    }
    return menu;
  }

  static menuDifferences(shown, device) {
    if (shown.page !== device.page) return [`Page: ${shown.lines[0]} (#${shown.page}) → ${device.lines[0]} (#${device.page})`];
    if (shown.kind !== device.kind) return ["Display type (list, status or popup)"];
    const differences = [];
    if (shown.selected !== device.selected) {
      differences.push(`Selection: ${shown.lines[shown.selected + 2]} → ${device.lines[device.selected + 2]}`);
    }
    const names = device.kind === 0
      ? ["Title", "Subtitle", "Item 1", "Item 2", "Item 3", "Item 4", "Item 5", "Keys"]
      : ["Title", "Row 2", "Row 3", "Row 4", "Row 5", "Row 6", "Row 7", "Keys"];
    device.lines.forEach((line, row) => {
      if (shown.compareRows && !shown.compareRows.includes(row)) return;
      if (device.kind === 0 && row === 1) return;
      if (line !== shown.lines[row]) differences.push(`${names[row]}: ${shown.lines[row] || "—"} → ${line || "—"}`);
    });
    return differences;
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

    const buffer = this.menu ? this.menuGram : this.gram;
    for (let page = 0; page < this.pages; page++) {
      const rowData = buffer[page];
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

  drawMenu({page, kind, selected, lines}) {
    lines.forEach((text, row) => {
      const isSubtitle = kind === 0 && row === 1;
      let line = text;
      if (isSubtitle) line = page === OLED_MODE_SELECTION_PAGE ? OLED_MODE_HINTS[selected] : "";
      const listItem = kind === 0 && row >= 2 && row <= 6;
      const highlighted = listItem && row === selected + 2;
      const popupRow = kind === 2 && row >= 2 && row <= 6;
      const centered = row === 0 || row === 7 || isSubtitle || popupRow;
      const x = centered ? Math.floor((22 - line.length) / 2) * 6 : listItem ? 18 : 0;
      const pixels = this.menuGram[row];
      const mask = highlighted ? 0xff : 0;

      pixels.fill(mask);
      if (popupRow) {
        if (row === 2) pixels.fill(0x01, 5, 123);
        if (row === 6) pixels.fill(0x80, 5, 123);
        pixels[4] = pixels[123] = 0xff;
      }
      if (highlighted) this.drawMenuText(pixels, 6, ">", mask);
      this.drawMenuText(pixels, x, line, mask);
    });
  }

  drawMenuText(pixels, x, text, mask) {
    const font = window.ConsoleApp.OLED_FONT_6X8;
    for (let i = 0; i < text.length && x + 6 <= this.width; i++) {
      const code = text.charCodeAt(i);
      const glyph = ((code >= 32 && code <= 126 ? code : 63) - 32) * 6;
      for (let column = 0; column < 6; column++) pixels[x++] = font[glyph + column] ^ mask;
    }
  }
};

window.ConsoleApp.LocalOLEDMenu = class LocalOLEDMenu {
  constructor(readParameter) {
    this.readParameter = readParameter;
    this.pages = window.ConsoleApp.OLED_MENU;
    this.reset();
  }

  reset() {
    this.page = OLED_MODE_SELECTION_PAGE;
    this.history = [];
    this.indexes = new Array(this.pages.length).fill(0);
    this.edit = null;
  }

  align({page, kind, selected, history, isEditing}) {
    if (kind === 2 || isEditing) return false;
    const current = this.pages[page];
    if (!current || (current.items ? kind !== 0 || selected >= current.items.length : kind !== 1 || selected !== 255)) return false;
    if (history.some(([parent, index]) => !this.pages[parent] || index >= (this.pages[parent].items?.length ?? 1))) return false;

    for (const [parent, index] of history) this.indexes[parent] = index;
    this.history = history.map(([parent]) => parent);
    this.indexes[page] = current.items ? selected : 0;
    this.page = page;
    this.edit = null;
    return true;
  }

  press(key) {
    if (this.edit) {
      if (key === 1 || key === 2) {
        const {value, step, min, max} = this.edit;
        this.edit.value = Math.min(max, Math.max(min, Math.fround(value + (key === 1 ? -step : step))));
      } else {
        this.edit = null;
      }
      return;
    }
    if (key === 4) {
      if (this.history.length) this.page = this.history.pop();
      return;
    }
    const {items} = this.pages[this.page];
    if (!items) return;

    const index = this.indexes[this.page];
    if (key === 1 || key === 2) {
      const step = key === 1 ? 1 : -1;
      this.indexes[this.page] = (index + step + items.length) % items.length;
    } else if (key === 3) {
      const [, target, slot] = items[index];
      if (target === "parameter") {
        const parameter = this.readParameter(slot);
        if (Number.isFinite(parameter?.value)) this.edit = parameter;
      } else if (typeof target === "number") {
        this.history.push(this.page);
        this.page = target;
      }
    }
  }

  view() {
    const {title, items} = this.pages[this.page];
    const lines = [title, "", "", "", "", "", "", ""];
    const compareRows = [0];
    if (items) {
      items.forEach(([label, target, slot], index) => {
        let text = label;
        if (target === "parameter") {
          const parameter = this.edit && index === this.indexes[this.page] ? this.edit : this.readParameter(slot);
          const value = parameter?.value;
          if (Number.isFinite(value) && Math.abs(value) <= 99999) {
            const scaled = Math.fround(value * 1000);
            const rounded = Math.round(Math.abs(scaled)) * Math.sign(scaled);
            text += `:${(rounded / 1000).toFixed(3)}`;
            compareRows.push(index + 2);
          } else {
            text += ": --";
          }
        } else {
          compareRows.push(index + 2);
        }
        lines[index + 2] = text.slice(0, 18);
      });
      for (let row = items.length + 2; row < 7; row++) compareRows.push(row);
      const arrows = this.edit ? "1:-  2:+ " : "1:DN 2:UP";
      lines[7] = `${arrows} 3:OK 4:${this.history.length ? "BK" : "--"}`;
    } else {
      lines[3] = "SEE CONSOLE STATUS";
      lines[7] = "1:-- 2:-- 3:-- 4:BK";
    }
    return {page: this.page, kind: items ? 0 : 1, selected: items ? this.indexes[this.page] : 255, lines, compareRows};
  }
};
