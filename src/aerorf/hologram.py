"""Standalone offline + SSE-live 3D Mission Control Hologram Console v3 (zero CDN deps)."""
import json
from pathlib import Path

from .physics import WALL_MATERIALS


def write_hologram_html(
    out_path: Path,
    drones: list,
    targets: list,
    physics_wifi: dict,
    physics_mmwave: dict,
    mission_frames: list = None,
    vitals: dict = None,
    pose_metrics: dict = None,
    uwb_metrics: dict = None,
) -> Path:
    """Export an orbitable 3D tactical dashboard with SSE live mode, wall selector, UWB & link budget."""
    payload = json.dumps({
        "drones": drones,
        "targets": targets,
        "wifi": physics_wifi,
        "mmwave": physics_mmwave,
        "walls": WALL_MATERIALS,
        "frames": mission_frames or [{"phase": "SCANNING_RF", "progress": 1.0, "drones": drones}],
        "vitals": vitals or {},
        "pose": pose_metrics or {},
        "uwb": uwb_metrics or {},
    })

    html = f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>AeroRF-Swarm v3 — Live 3D Mission Control & RF Hologram</title>
<style>
  * {{ box-sizing: border-box; }}
  body {{ margin: 0; font-family: system-ui, -apple-system, sans-serif; background: #030712; color: #e2e8f0; display: flex; height: 100vh; overflow: hidden; }}
  #view {{ flex: 1; position: relative; display: flex; flex-direction: column; }}
  canvas#c {{ flex: 1; width: 100%; display: block; cursor: grab; }}
  canvas#c:active {{ cursor: grabbing; }}
  #hud {{ position: absolute; top: 14px; left: 16px; pointer-events: none; }}
  #hud h1 {{ margin: 0; font-size: 1.02rem; letter-spacing: 0.08em; color: #38bdf8; }}
  #hud p {{ margin: 3px 0 0; font-size: 0.74rem; color: #94a3b8; }}
  .pills {{ display: flex; gap: 6px; margin-top: 6px; }}
  .pill {{ display: inline-block; padding: 3px 10px; border-radius: 99px; font-size: 0.70rem; font-weight: 700; background: rgba(14,165,233,0.18); border: 1px solid #38bdf8; color: #7dd3fc; }}
  .pill.live {{ border-color: #22c55e; color: #86efac; background: rgba(34,197,94,0.15); }}
  #timeline {{ background: #081020; border-top: 1px solid #1e293b; padding: 9px 14px; display: flex; align-items: center; gap: 8px; font-size: 0.76rem; flex-wrap: wrap; }}
  #timeline button {{ background: #0ea5e9; border: none; color: #04101f; font-weight: 700; padding: 5px 10px; border-radius: 6px; cursor: pointer; font-size: 0.74rem; }}
  #timeline button.alt {{ background: #1e293b; color: #e2e8f0; }}
  #timeline input[type=range] {{ flex: 1; min-width: 120px; accent-color: #38bdf8; }}
  aside {{ width: 364px; background: #081020; border-left: 1px solid #1e293b; padding: 13px; overflow-y: auto; font-size: 0.79rem; }}
  .card {{ background: #0f172a; border: 1px solid #1e293b; border-radius: 10px; padding: 10px 11px; margin-bottom: 9px; }}
  .card h2 {{ margin: 0 0 6px; font-size: 0.74rem; text-transform: uppercase; letter-spacing: 0.06em; color: #38bdf8; display: flex; justify-content: space-between; align-items: center; }}
  .row {{ display: flex; justify-content: space-between; margin: 3px 0; gap: 8px; }}
  .k {{ color: #94a3b8; }} .v {{ font-weight: 600; color: #f8fafc; }}
  .warn {{ color: #fbbf24; }} .ok {{ color: #4ade80; }} .bad {{ color: #f87171; }}
  .badge {{ display: inline-block; padding: 2px 8px; border-radius: 99px; font-size: 0.66rem; background: #1e293b; color: #fbbf24; margin-top: 4px; }}
  canvas.spec {{ width: 100%; height: 64px; background: #060b16; border-radius: 6px; margin-top: 5px; display: block; }}
  select {{ background: #1e293b; color: #e2e8f0; border: 1px solid #334155; border-radius: 5px; padding: 2px 6px; font-size: 0.72rem; }}
</style>
</head>
<body>
<div id="view">
  <canvas id="c"></canvas>
  <div id="hud">
    <h1>AERORF-SWARM v3 · MISSION CONTROL</h1>
    <p>Drag orbit · Scroll zoom · Keys: Space=Play/Pause · W=Walls · R=Reset</p>
    <div class="pills">
      <span id="phase-pill" class="pill">SCANNING_RF</span>
      <span id="stream-pill" class="pill">OFFLINE TWIN</span>
    </div>
  </div>
  <div id="timeline">
    <button id="playBtn">Pause</button>
    <input id="scrubber" type="range" min="0" max="1" value="0">
    <span id="frameLbl">1/1</span>
    <button id="wallBtn" class="alt">Walls: ON</button>
    <button id="camIso" class="alt">ISO</button>
    <button id="camTop" class="alt">TOP</button>
    <button id="camSide" class="alt">SIDE</button>
  </div>
</div>
<aside id="panel"></aside>
<script>
const DATA = {payload};
const canvas = document.getElementById('c');
const ctx = canvas.getContext('2d');
const scrubber = document.getElementById('scrubber');
const phasePill = document.getElementById('phase-pill');
const streamPill = document.getElementById('stream-pill');
const frameLbl = document.getElementById('frameLbl');
const playBtn = document.getElementById('playBtn');
const wallBtn = document.getElementById('wallBtn');

scrubber.max = Math.max(0, DATA.frames.length - 1);
let frameIdx = Math.min(Math.floor(DATA.frames.length * 0.65), DATA.frames.length - 1);
scrubber.value = frameIdx;
let playing = true, showWalls = true, yaw = 0.62, pitch = 0.44, zoom = 26;
let dragging = false, lx = 0, ly = 0, t = 0, tick = 0;
let liveTargets = null, selectedWall = DATA.wifi.wall_material || 'drywall';

function resize() {{
  canvas.width = canvas.clientWidth * devicePixelRatio;
  canvas.height = canvas.clientHeight * devicePixelRatio;
  ctx.setTransform(devicePixelRatio, 0, 0, devicePixelRatio, 0, 0);
}}
window.addEventListener('resize', resize);
resize();

canvas.addEventListener('mousedown', e => {{ dragging = true; lx = e.clientX; ly = e.clientY; }});
window.addEventListener('mouseup', () => dragging = false);
window.addEventListener('mousemove', e => {{
  if (!dragging) return;
  yaw += (e.clientX - lx) * 0.008;
  pitch = Math.max(0.06, Math.min(1.50, pitch + (e.clientY - ly) * 0.008));
  lx = e.clientX; ly = e.clientY;
}});
canvas.addEventListener('wheel', e => {{
  e.preventDefault();
  zoom = Math.max(10, Math.min(62, zoom - e.deltaY * 0.02));
}}, {{ passive: false }});

playBtn.onclick = () => {{ playing = !playing; playBtn.textContent = playing ? 'Pause' : 'Play'; }};
wallBtn.onclick = () => {{ showWalls = !showWalls; wallBtn.textContent = showWalls ? 'Walls: ON' : 'Walls: OFF'; }};
scrubber.oninput = () => {{ frameIdx = Number(scrubber.value); }};
document.getElementById('camIso').onclick = () => {{ yaw = 0.62; pitch = 0.44; zoom = 26; }};
document.getElementById('camTop').onclick = () => {{ yaw = 0.0; pitch = 1.48; zoom = 28; }};
document.getElementById('camSide').onclick = () => {{ yaw = 0.0; pitch = 0.14; zoom = 28; }};
window.addEventListener('keydown', e => {{
  if (e.code === 'Space') {{ e.preventDefault(); playBtn.click(); }}
  else if (e.key === 'w' || e.key === 'W') wallBtn.click();
  else if (e.key === 'r' || e.key === 'R') document.getElementById('camIso').click();
}});

// Auto-connect to live SSE stream when served via `aerorf serve`
if (location.protocol.startsWith('http')) {{
  try {{
    const es = new EventSource('/events');
    es.onmessage = ev => {{
      const msg = JSON.parse(ev.data);
      liveTargets = msg.targets;
      streamPill.textContent = `LIVE SSE · #${{msg.tick}} · UDP ${{msg.udp_packets}}`;
      streamPill.className = 'pill live';
    }};
    es.onerror = () => {{ streamPill.textContent = 'OFFLINE TWIN'; streamPill.className = 'pill'; }};
  }} catch (_) {{}}
}}

function proj(x, y, z) {{
  const cy = Math.cos(yaw), sy = Math.sin(yaw);
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const rx = x * cy - y * sy;
  const ry = x * sy + y * cy;
  const rz = z - 1.2;
  const py = ry * sp + rz * cp;
  const depth = 26 + (ry * cp - rz * sp);
  const s = (zoom * 14) / Math.max(4, depth);
  return [canvas.clientWidth / 2 + rx * s, canvas.clientHeight / 2 - py * s, s];
}}

function line3(a, b, col, w = 1, dash = []) {{
  const pa = proj(a[0], a[1], a[2]), pb = proj(b[0], b[1], b[2]);
  ctx.save(); ctx.strokeStyle = col; ctx.lineWidth = w; ctx.setLineDash(dash);
  ctx.beginPath(); ctx.moveTo(pa[0], pa[1]); ctx.lineTo(pb[0], pb[1]); ctx.stroke(); ctx.restore();
}}

function poly3(pts, fill, stroke) {{
  ctx.save(); ctx.beginPath();
  pts.forEach((p, idx) => {{
    const sp = proj(p[0], p[1], p[2]);
    if (idx === 0) ctx.moveTo(sp[0], sp[1]); else ctx.lineTo(sp[0], sp[1]);
  }});
  ctx.closePath(); ctx.fillStyle = fill; ctx.fill();
  ctx.strokeStyle = stroke; ctx.lineWidth = 1.2; ctx.stroke(); ctx.restore();
}}

function drawSkeleton(cx, cy, cz, pose, breath, sway, col) {{
  const b = breath * 0.032;
  let J;
  if (pose === 'crouched') {{
    J = {{
      head:[cx,cy+0.12,cz+1.02], neck:[cx,cy+0.08,cz+0.86],
      lS:[cx-0.21,cy+0.06,cz+0.80], rS:[cx+0.21,cy+0.06,cz+0.80],
      lE:[cx-0.25,cy+0.22,cz+0.60], rE:[cx+0.25,cy+0.22,cz+0.60],
      lW:[cx-0.21,cy+0.34,cz+0.48], rW:[cx+0.21,cy+0.34,cz+0.48],
      chest:[cx,cy+0.08+b,cz+0.68], pelvis:[cx,cy-0.02,cz+0.48],
      lH:[cx-0.12,cy,cz+0.46], rH:[cx+0.12,cy,cz+0.46],
      lK:[cx-0.14,cy+0.25,cz+0.34], rK:[cx+0.14,cy+0.25,cz+0.34],
      lA:[cx-0.13,cy+0.08,cz+0.04], rA:[cx+0.13,cy+0.08,cz+0.04],
    }};
  }} else {{
    const st = sway * 0.14;
    J = {{
      head:[cx,cy,cz+1.66], neck:[cx,cy,cz+1.44],
      lS:[cx-0.21,cy,cz+1.38], rS:[cx+0.21,cy,cz+1.38],
      lE:[cx-0.29,cy+st*0.5,cz+1.09], rE:[cx+0.29,cy-st*0.5,cz+1.09],
      lW:[cx-0.31,cy+st,cz+0.82], rW:[cx+0.31,cy-st,cz+0.82],
      chest:[cx,cy+b,cz+1.18], pelvis:[cx,cy,cz+0.90],
      lH:[cx-0.12,cy,cz+0.88], rH:[cx+0.12,cy,cz+0.88],
      lK:[cx-0.13,cy-st*0.6,cz+0.46], rK:[cx+0.13,cy+st*0.6,cz+0.46],
      lA:[cx-0.13,cy-st,cz+0.04], rA:[cx+0.13,cy+st,cz+0.04],
    }};
  }}
  poly3([J.lS, J.rS, J.rH, J.lH], 'rgba(34,211,238,0.16)', 'rgba(56,189,248,0.38)');
  const bones = [['head','neck'],['neck','chest'],['chest','pelvis'],['neck','lS'],['lS','lE'],['lE','lW'],
                 ['neck','rS'],['rS','rE'],['rE','rW'],['pelvis','lH'],['lH','lK'],['lK','lA'],
                 ['pelvis','rH'],['rH','rK'],['rK','rA'],['lS','rS'],['lH','rH']];
  bones.forEach(([u, v]) => line3(J[u], J[v], col, 2.2));
  Object.values(J).forEach(pt => {{
    const p = proj(pt[0], pt[1], pt[2]);
    ctx.fillStyle = '#e0f2fe'; ctx.beginPath(); ctx.arc(p[0], p[1], Math.max(1.8, p[2] * 0.028), 0, Math.PI * 2); ctx.fill();
  }});
  const hp = proj(J.head[0], J.head[1], J.head[2]);
  ctx.strokeStyle = col; ctx.lineWidth = 1.6;
  ctx.beginPath(); ctx.arc(hp[0], hp[1], Math.max(5, hp[2] * 0.105), 0, Math.PI * 2); ctx.stroke();
}}

function drawSpectrum(id, pairs, color, peakLabel) {{
  const sc = document.getElementById(id);
  if (!sc || !pairs || !pairs.length) return;
  const sctx = sc.getContext('2d');
  const w = sc.width = 316, h = sc.height = 64;
  const maxP = Math.max(...pairs.map(p => p[1]), 1e-6);
  sctx.clearRect(0, 0, w, h);
  sctx.strokeStyle = color; sctx.lineWidth = 1.8;
  sctx.beginPath();
  pairs.forEach((p, i) => {{
    const x = (i / (pairs.length - 1)) * (w - 16) + 8;
    const y = h - 12 - (p[1] / maxP) * (h - 24);
    if (i === 0) sctx.moveTo(x, y); else sctx.lineTo(x, y);
  }});
  sctx.stroke();
  sctx.fillStyle = '#94a3b8'; sctx.font = '10px system-ui';
  sctx.fillText(peakLabel, 8, 12);
}}

function calcWallSnr(matKey) {{
  const m = DATA.walls[matKey] || DATA.walls.drywall;
  const loss5_2w = m.loss_5ghz_db * 2;
  const loss60_2w = m.loss_60ghz_db * 2;
  const base5 = DATA.wifi.link_budget.snr_db + DATA.wifi.wall_loss_two_way_db;
  const base60 = DATA.mmwave.link_budget.snr_db + DATA.mmwave.wall_loss_two_way_db;
  return {{
    label: m.label,
    loss5: loss5_2w, snr5: (base5 - loss5_2w).toFixed(1),
    loss60: loss60_2w, snr60: (base60 - loss60_2w).toFixed(1),
  }};
}}

function renderPanel() {{
  const v = DATA.vitals, pm = DATA.pose, uwb = DATA.uwb;
  const ws = calcWallSnr(selectedWall);
  const wOpts = Object.entries(DATA.walls).map(([k, val]) =>
    `<option value="${{k}}" ${{k === selectedWall ? 'selected' : ''}}>${{val.label}}</option>`).join('');
  document.getElementById('panel').innerHTML = `
    <div class="card">
      <h2>Truth & Safety Scope</h2>
      <div>Real multistatic Huber-LM solver, UWB anchor self-cal, Kalman tracker, Goertzel DSP & ridge baseline. Optical-quality bodies from raw Wi-Fi alone are impossible — real builds need <strong>perched nodes + UWB + mmWave/RGB-D</strong>.</div>
      <span class="badge">SAR / RESEARCH ONLY</span>
    </div>
    <div class="card">
      <h2>Tracked Targets (${{DATA.targets.length}})</h2>
      ${{DATA.targets.map(tg => `
        <div class="row"><span class="k">${{tg.name}} (${{tg.pose}})</span><span class="v ok">${{(tg.error_m*100).toFixed(1)}} cm err</span></div>
        <div class="row"><span class="k">GDOP / Outliers</span><span class="v">${{tg.solve.gdop}} · ${{tg.solve.outliers_downweighted || 0}} rejected</span></div>
      `).join('')}}
    </div>
    <div class="card">
      <h2>UWB Anchor Self-Calibration</h2>
      <div class="row"><span class="k">RMS Range Error</span><span class="v ok">${{uwb.rms_range_error_m ?? '--'}} m</span></div>
      <div class="row"><span class="k">Mean 3D Anchor Error</span><span class="v ok">${{uwb.mean_anchor_error_cm ?? '--'}} cm</span></div>
      <div class="row"><span class="k">Edges Used</span><span class="v">${{uwb.edges_used ?? '--'}} pairs</span></div>
    </div>
    <div class="card">
      <h2>Vital-Sign DSP (Goertzel)</h2>
      <div class="row"><span class="k">Breathing</span><span class="v ok">${{v.breath_bpm ?? '--'}} BPM (SNR ${{v.breath_snr_db ?? '--'}} dB)</span></div>
      <div class="row"><span class="k">Heart Rate</span><span class="v">${{v.heart_bpm ?? '--'}} BPM (SNR ${{v.heart_snr_db ?? '--'}} dB)</span></div>
      <canvas id="specB" class="spec"></canvas>
      <canvas id="specH" class="spec"></canvas>
    </div>
    <div class="card">
      <h2>Wall & Link Budget <select id="wallSel">${{wOpts}}</select></h2>
      <div class="row"><span class="k">Wi-Fi 5.2G 2-Way Loss</span><span class="v warn">${{ws.loss5}} dB</span></div>
      <div class="row"><span class="k">Wi-Fi 5.2G Est. SNR</span><span class="v ${{Number(ws.snr5) >= 10 ? 'ok' : 'bad'}}">${{ws.snr5}} dB</span></div>
      <div class="row"><span class="k">mmWave 60G 2-Way Loss</span><span class="v warn">${{ws.loss60}} dB</span></div>
      <div class="row"><span class="k">mmWave 60G Est. SNR</span><span class="v ${{Number(ws.snr60) >= 10 ? 'ok' : 'bad'}}">${{ws.snr60}} dB</span></div>
    </div>
    <div class="card">
      <h2>AI Pose Baseline (Synthetic Split)</h2>
      <div class="row"><span class="k">Val MPJPE / PCK@20</span><span class="v ok">${{pm.mpjpe_cm ?? '--'}} cm · ${{pm.pck_at_20cm_pct ?? '--'}}%</span></div>
    </div>
    <div style="font-size:0.70rem;color:#64748b;">Author: Muhammad Zeeshan · MIT License</div>
  `;
  document.getElementById('wallSel').onchange = e => {{ selectedWall = e.target.value; renderPanel(); }};
  drawSpectrum('specB', v.spectrum_breath, '#22d3ee', `Breath — peak ${{v.breath_bpm ?? '--'}} BPM`);
  drawSpectrum('specH', v.spectrum_heart, '#f472b6', `Cardiac — peak ${{v.heart_bpm ?? '--'}} BPM`);
}}
renderPanel();

function render() {{
  t += 0.045; tick++;
  if (playing && tick % 6 === 0 && DATA.frames.length > 1) {{
    frameIdx = (frameIdx + 1) % DATA.frames.length;
    scrubber.value = frameIdx;
  }}
  const fr = DATA.frames[frameIdx];
  phasePill.textContent = fr.phase;
  frameLbl.textContent = `${{frameIdx + 1}}/${{DATA.frames.length}}`;
  const activeRf = fr.phase === 'SCANNING_RF' || fr.phase === 'TRACKING_TARGETS' || fr.phase === 'CALIBRATING_UWB';
  const pulse = (t * 0.6) % 1.0;

  ctx.clearRect(0, 0, canvas.clientWidth, canvas.clientHeight);
  for (let i = -14; i <= 14; i += 2) {{
    line3([i, -14, 0], [i, 14, 0], 'rgba(56,189,248,0.09)', 1);
    line3([-14, i, 0], [14, i, 0], 'rgba(56,189,248,0.09)', 1);
  }}
  if (showWalls) {{
    const w = 4.2, h = 3.0;
    const walls = [
      [[-w,-w,0],[w,-w,0],[w,-w,h],[-w,-w,h]],
      [[w,-w,0],[w,w,0],[w,w,h],[w,-w,h]],
      [[w,w,0],[-w,w,0],[-w,w,h],[w,w,h]],
      [[-w,w,0],[-w,-w,0],[-w,-w,h],[-w,w,h]],
    ];
    walls.forEach(p => poly3(p, 'rgba(56,189,248,0.045)', 'rgba(56,189,248,0.28)'));
  }}

  const drawList = liveTargets || (fr.phase === 'SCANNING_RF' || fr.phase === 'TRACKING_TARGETS' ? DATA.targets : []);
  const breath = Math.sin(t * 1.45), sway = Math.sin(t * 0.9);
  drawList.forEach((tg, idx) => {{
    const e = tg.kalman_pos || tg.solve.estimated_xyz;
    const col = idx === 0 ? '#22d3ee' : '#a78bfa';
    if (activeRf || liveTargets) {{
      fr.drones.forEach(d => {{
        line3(d.pos, [e[0], e[1], e[2]], idx === 0 ? 'rgba(34,211,238,0.18)' : 'rgba(167,139,250,0.14)', 1, [4, 5]);
        // Traveling RF wave packet dot along bistatic ray
        const px = d.pos[0] + (e[0] - d.pos[0]) * pulse;
        const py = d.pos[1] + (e[1] - d.pos[1]) * pulse;
        const pz = d.pos[2] + (e[2] - d.pos[2]) * pulse;
        const pp = proj(px, py, pz);
        ctx.fillStyle = col; ctx.beginPath(); ctx.arc(pp[0], pp[1], 1.8, 0, Math.PI * 2); ctx.fill();
      }});
    }}
    if (tg.trail && tg.trail.length > 1) {{
      for (let k = 1; k < tg.trail.length; k++) line3(tg.trail[k - 1], tg.trail[k], col, 1.4);
    }}
    const p = proj(e[0], e[1], e[2]);
    ctx.strokeStyle = 'rgba(251,191,36,0.52)'; ctx.lineWidth = 1.2;
    ctx.beginPath(); ctx.arc(p[0], p[1], Math.max(9, tg.solve.uncertainty_radius_m * p[2] * 3.8), 0, Math.PI * 2); ctx.stroke();
    drawSkeleton(e[0], e[1], 0.0, tg.pose || 'standing', breath, sway, col);
    const lbl = proj(e[0], e[1], tg.pose === 'crouched' ? 1.45 : 2.02);
    ctx.fillStyle = col; ctx.font = 'bold 11px system-ui';
    const errTxt = tg.error_m != null ? `${{(tg.error_m*100).toFixed(1)}}cm` : `${{(tg.speed_mps||0).toFixed(2)}}m/s`;
    ctx.fillText(`${{tg.name}} · ${{errTxt}}`, lbl[0] - 46, lbl[1]);
  }});

  fr.drones.forEach(d => {{
    const airborne = (d.mode === 'climb' || d.mode === 'transit' || d.mode === 'perching' || d.mode === 'rtl');
    line3([d.pos[0], d.pos[1], 0], d.pos, 'rgba(148,163,184,0.22)', 1, [2, 3]);
    const p = proj(d.pos[0], d.pos[1], d.pos[2]);
    if (airborne) {{
      ctx.strokeStyle = 'rgba(56,189,248,0.55)'; ctx.lineWidth = 1.4;
      ctx.beginPath(); ctx.arc(p[0], p[1], 10 + Math.sin(t * 8) * 1.5, 0, Math.PI * 2); ctx.stroke();
    }}
    ctx.fillStyle = d.role === 'TX/RX' ? '#f97316' : (airborne ? '#38bdf8' : '#4ade80');
    ctx.beginPath(); ctx.arc(p[0], p[1], 6, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = '#f8fafc'; ctx.font = 'bold 10px system-ui';
    ctx.fillText(d.id, p[0] + 9, p[1] + 3);
  }});
  requestAnimationFrame(render);
}}
render();
</script>
</body>
</html>
"""
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(html, encoding="utf-8")
    return p
