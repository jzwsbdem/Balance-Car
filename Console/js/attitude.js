window.ConsoleApp = window.ConsoleApp || {};

window.ConsoleApp.Attitude2DHUD = class Attitude2DHUD {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.pitchDeg = 0;
    this.render();
  }

  setPitch(pitchDeg) {
    this.pitchDeg = pitchDeg;
    this.render();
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
    const cx = w / 2;
    const cy = h * 0.82;
    const r = Math.min(w * 0.42, h * 0.7);

    ctx.fillStyle = "#050403";
    ctx.fillRect(0, 0, w, h);


    ctx.strokeStyle = "rgba(255, 59, 48, 0.45)";
    ctx.lineWidth = 1;
    for (const deg of [-30, 30]) {
      const rad = (deg * Math.PI) / 180;
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(cx + Math.sin(rad) * r, cy - Math.cos(rad) * r);
      ctx.stroke();
    }


    ctx.strokeStyle = "rgba(255, 140, 0, 0.35)";
    for (const deg of [-5, 5]) {
      const rad = (deg * Math.PI) / 180;
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(cx + Math.sin(rad) * r, cy - Math.cos(rad) * r);
      ctx.stroke();
    }


    ctx.strokeStyle = "rgba(255, 140, 0, 0.4)";
    ctx.beginPath();
    ctx.arc(cx, cy, r, -Math.PI * 0.82, -Math.PI * 0.18);
    ctx.stroke();


    const pRad = (this.pitchDeg * Math.PI) / 180;
    ctx.strokeStyle = "#ff8c00";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx + Math.sin(pRad) * r, cy - Math.cos(pRad) * r);
    ctx.stroke();

    ctx.fillStyle = "#ffb347";
    ctx.fillRect(cx - 3, cy - 3, 6, 6);

    ctx.fillStyle = "rgba(255, 179, 71, 0.65)";
    ctx.font = "10px Consolas, monospace";
    ctx.fillText("2D PITCH", 6, 13);
  }
};

window.ConsoleApp.Attitude3DHUD = class Attitude3DHUD {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.pitchDeg = 0;
    this.rollDeg = 0;
    this.yawDeg = 0;
    this.render();
  }

  setAttitude(pitchDeg, rollDeg, yawDeg = 0) {
    this.pitchDeg = pitchDeg;
    this.rollDeg = rollDeg;
    this.yawDeg = yawDeg;
    this.render();
  }

  rotatePoint(p, pitchRad, rollRad, yawRad = 0) {
    const cp = Math.cos(pitchRad);
    const sp = Math.sin(pitchRad);
    const cr = Math.cos(rollRad);
    const sr = Math.sin(rollRad);

    const x1 = p[0] * cr - p[1] * sr;
    const y1 = p[0] * sr + p[1] * cr;
    const z1 = p[2];

    const x2 = x1;
    const y2 = y1 * cp - z1 * sp;
    const z2 = y1 * sp + z1 * cp;

    const cy = Math.cos(0.42 + yawRad);
    const sy = Math.sin(0.42 + yawRad);
    const x3 = x2 * cy + z2 * sy;
    const y3 = y2;
    const z3 = -x2 * sy + z2 * cy;

    const ce = Math.cos(0.38);
    const se = Math.sin(0.38);
    const x4 = x3;
    const y4 = y3 * ce - z3 * se;
    const z4 = y3 * se + z3 * ce;

    return [x4, y4, z4];
  }

  project(p, cx, cy, scale) {
    const camDist = 4.2;
    const f = scale / (camDist - p[2]);
    return [cx + p[0] * f, cy - p[1] * f, p[2]];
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
    const cx = w * 0.5;
    const cy = h * 0.52;
    const scale = Math.min(w, h) * 1.45;
    const pitchRad = (this.pitchDeg * Math.PI) / 180;
    const rollRad = (this.rollDeg * Math.PI) / 180;
    const yawRad = (this.yawDeg * Math.PI) / 180;

    ctx.fillStyle = "#050403";
    ctx.fillRect(0, 0, w, h);


    ctx.strokeStyle = "rgba(255, 140, 0, 0.12)";
    ctx.lineWidth = 1;
    for (let g = -1.2; g <= 1.21; g += 0.4) {
      const a = this.project(this.rotatePoint([g, -0.55, -1.2], 0, 0), cx, cy, scale);
      const b = this.project(this.rotatePoint([g, -0.55, 1.2], 0, 0), cx, cy, scale);
      ctx.beginPath();
      ctx.moveTo(a[0], a[1]);
      ctx.lineTo(b[0], b[1]);
      ctx.stroke();

      const c = this.project(this.rotatePoint([-1.2, -0.55, g], 0, 0), cx, cy, scale);
      const d = this.project(this.rotatePoint([1.2, -0.55, g], 0, 0), cx, cy, scale);
      ctx.beginPath();
      ctx.moveTo(c[0], c[1]);
      ctx.lineTo(d[0], d[1]);
      ctx.stroke();
    }


    const bx = 0.82;
    const by = 0.11;
    const bz = 0.56;
    const vertsLocal = [
      [-bx, -by, -bz], [bx, -by, -bz], [bx, by, -bz], [-bx, by, -bz],
      [-bx, -by,  bz], [bx, -by,  bz], [bx, by,  bz], [-bx, by,  bz]
    ];
    const verts = vertsLocal.map((v) => this.project(this.rotatePoint(v, pitchRad, rollRad, yawRad), cx, cy, scale));

    const faces = [
      { idx: [0, 1, 2, 3], fill: "rgba(255, 140, 0, 0.14)" },
      { idx: [4, 5, 6, 7], fill: "rgba(255, 140, 0, 0.22)" },
      { idx: [0, 1, 5, 4], fill: "rgba(180, 90, 0, 0.16)" },
      { idx: [3, 2, 6, 7], fill: "rgba(255, 165, 40, 0.28)", isTop: true },
      { idx: [0, 3, 7, 4], fill: "rgba(255, 120, 0, 0.16)" },
      { idx: [1, 2, 6, 5], fill: "rgba(255, 120, 0, 0.20)" }
    ];

    faces.sort((a, b) => {
      const za = a.idx.reduce((s, i) => s + verts[i][2], 0) / 4;
      const zb = b.idx.reduce((s, i) => s + verts[i][2], 0) / 4;
      return za - zb;
    });

    for (const f of faces) {
      ctx.beginPath();
      f.idx.forEach((vi, k) => {
        if (k === 0) ctx.moveTo(verts[vi][0], verts[vi][1]);
        else ctx.lineTo(verts[vi][0], verts[vi][1]);
      });
      ctx.closePath();
      ctx.fillStyle = f.fill;
      ctx.fill();
      ctx.strokeStyle = f.isTop ? "#ffb347" : "rgba(255, 140, 0, 0.75)";
      ctx.lineWidth = f.isTop ? 1.5 : 1;
      ctx.stroke();

      if (f.isTop) {
        const chipPts = [
          [-0.22, by + 0.01, -0.22],
          [0.22, by + 0.01, -0.22],
          [0.22, by + 0.01, 0.22],
          [-0.22, by + 0.01, 0.22]
        ].map((v) => this.project(this.rotatePoint(v, pitchRad, rollRad, yawRad), cx, cy, scale));

        ctx.beginPath();
        chipPts.forEach((pt, k) => (k === 0 ? ctx.moveTo(pt[0], pt[1]) : ctx.lineTo(pt[0], pt[1])));
        ctx.closePath();
        ctx.fillStyle = "rgba(10, 8, 6, 0.85)";
        ctx.fill();
        ctx.strokeStyle = "#ffd28a";
        ctx.lineWidth = 1;
        ctx.stroke();

        const arrowTail = this.project(this.rotatePoint([0, by + 0.01, 0.25], pitchRad, rollRad, yawRad), cx, cy, scale);
        const arrowTip = this.project(this.rotatePoint([0, by + 0.01, 0.50], pitchRad, rollRad, yawRad), cx, cy, scale);
        ctx.strokeStyle = "#ff3b30";
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(arrowTail[0], arrowTail[1]);
        ctx.lineTo(arrowTip[0], arrowTip[1]);
        ctx.stroke();
      }
    }

    const origin = this.project(this.rotatePoint([0, 0, 0], pitchRad, rollRad, yawRad), cx, cy, scale);
    const axes = [
      { vec: [1.1, 0, 0], color: "#ff5e00", label: "X" },
      { vec: [0, 0.75, 0], color: "#32d74b", label: "Z" },
      { vec: [0, 0, 0.95], color: "#38bdf8", label: "Y" }
    ];
    ctx.font = "10px Consolas, monospace";
    for (const ax of axes) {
      const tip = this.project(this.rotatePoint(ax.vec, pitchRad, rollRad, yawRad), cx, cy, scale);
      ctx.strokeStyle = ax.color;
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.moveTo(origin[0], origin[1]);
      ctx.lineTo(tip[0], tip[1]);
      ctx.stroke();
      ctx.fillStyle = ax.color;
      ctx.fillText(ax.label, tip[0] + 3, tip[1] + 3);
    }

    ctx.fillStyle = "rgba(255, 179, 71, 0.65)";
    ctx.fillText(`P:${this.pitchDeg.toFixed(1)}°  R:${this.rollDeg.toFixed(1)}°  Y:${this.yawDeg.toFixed(1)}°`, 6, 13);
  }
};
