(() => {
  const canvas = document.getElementById('tactical-canvas');
  const ctx = canvas.getContext('2d');
  const chartCanvas = document.getElementById('chart-canvas');
  const cctx = chartCanvas.getContext('2d');

  const els = {
    connDot: document.getElementById('conn-dot'),
    preset: document.getElementById('preset-select'),
    playPause: document.getElementById('btn-play-pause'),
    speed: document.getElementById('btn-speed'),
    reset: document.getElementById('btn-reset'),
    toolButtons: document.querySelectorAll('.tool-btn'),
    toolHint: document.getElementById('tool-hint'),
    chkLinks: document.getElementById('chk-links'),
    chkPaths: document.getElementById('chk-paths'),
    chkEkf: document.getElementById('chk-ekf'),
    jammerList: document.getElementById('jammer-list'),
    uavTbody: document.getElementById('uav-tbody'),
    mTime: document.getElementById('m-time'),
    mTickMs: document.getElementById('m-tickms'),
    mUavs: document.getElementById('m-uavs'),
    mTasks: document.getElementById('m-tasks'),
    mDenied: document.getElementById('m-denied'),
    mSpoof: document.getElementById('m-spoof'),
    mCol: document.getElementById('m-col'),
    mErr: document.getElementById('m-err')
  };

  let state = null;
  let paused = false;
  let speedIdx = 0;
  const speeds = [1, 2, 4, 8];
  let activeTool = 'inspect';
  let pulsePhase = 0;
  let uiFrameCount = 0;

  const historyErr = [];
  const historyLinks = [];
  const MAX_HIST = 140;

  const TOOL_HINTS = {
    inspect: 'Haritadaki unsurları izleyin. Üstten senaryo değiştirebilir veya sol araçlarla canlı EW tehdidi ekleyebilirsiniz.',
    rf_jam: 'Haritada herhangi bir noktaya tıklayarak RF Haberleşme Karıştırıcı (RF Jammer) yerleştirin.',
    gps_jam: 'Haritada bir noktaya tıklayarak GPS Sinyal Kesici (GPS Jammer) yerleştirin ve INS sürüklenmesini izleyin.',
    spoof: 'Haritada bir noktaya tıklayarak GPS Spoofer yerleştirin — EKF Mahalanobis kapısının alarmını izleyin.',
    task: 'Haritada bir noktaya tıklayarak yeni yüksek öncelikli ISR keşif hedefi ekleyin.',
    kill: 'Bir İHA üzerine tıklayarak onu devre dışı bırakın (LOST) ve sürünün görevi otonom devralmasını izleyin.'
  };

  function escHtml(v) {
    return String(v)
      .replace(/&/g, '&amp;')
      .replace(/</g, '&lt;')
      .replace(/>/g, '&gt;')
      .replace(/"/g, '&quot;')
      .replace(/'/g, '&#39;');
  }

  async function sendCmd(cmd) {
    try {
      await fetch('/api/command', {
        method: 'POST',
        headers: {
          'Content-Type': 'application/json',
          'X-Requested-With': 'fetch'
        },
        body: JSON.stringify({ cmd })
      });
    } catch (e) {
      console.error('Command error:', e);
    }
  }

  // Toolbar handlers
  els.preset.addEventListener('change', () => {
    historyErr.length = 0;
    historyLinks.length = 0;
    sendCmd(`PRESET ${els.preset.value}`);
  });

  els.playPause.addEventListener('click', () => {
    paused = !paused;
    els.playPause.textContent = paused ? 'Devam Et' : 'Duraklat';
    sendCmd(paused ? 'PAUSE' : 'RESUME');
  });

  els.speed.addEventListener('click', () => {
    speedIdx = (speedIdx + 1) % speeds.length;
    const mult = speeds[speedIdx];
    els.speed.textContent = `Hız: ${mult}x`;
    sendCmd(`SPEED ${mult}`);
  });

  els.reset.addEventListener('click', () => {
    historyErr.length = 0;
    historyLinks.length = 0;
    sendCmd('RESET');
  });

  els.toolButtons.forEach((btn) => {
    btn.addEventListener('click', () => {
      els.toolButtons.forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      activeTool = btn.dataset.tool;
      els.toolHint.textContent = TOOL_HINTS[activeTool] || '';
    });
  });

  // Canvas interaction
  canvas.addEventListener('click', (ev) => {
    if (!state || !state.world) return;
    const rect = canvas.getBoundingClientRect();
    const wx = ((ev.clientX - rect.left) / rect.width) * state.world.w;
    const wy = ((ev.clientY - rect.top) / rect.height) * state.world.h;

    if (activeTool === 'rf_jam') {
      sendCmd(`ADD_JAMMER RF ${wx.toFixed(1)} ${wy.toFixed(1)} 190`);
    } else if (activeTool === 'gps_jam') {
      sendCmd(`ADD_JAMMER GPS ${wx.toFixed(1)} ${wy.toFixed(1)} 175`);
    } else if (activeTool === 'spoof') {
      sendCmd(`ADD_JAMMER SPOOF ${wx.toFixed(1)} ${wy.toFixed(1)} 165`);
    } else if (activeTool === 'task') {
      sendCmd(`ADD_TASK ${wx.toFixed(1)} ${wy.toFixed(1)} 4.5`);
    } else if (activeTool === 'kill') {
      // Find nearest active UAV within 40m
      let bestId = -1;
      let bestD = 45;
      for (const u of state.uavs) {
        if (u.st === 'LOST') continue;
        const d = Math.hypot(u.x - wx, u.y - wy);
        if (d < bestD) {
          bestD = d;
          bestId = u.id;
        }
      }
      if (bestId !== -1) {
        sendCmd(`KILL_UAV ${bestId}`);
      }
    }
  });

  function updateSidebarPanels(s) {
    // Metrics HUD
    const m = s.metrics;
    els.mTime.textContent = `${m.sim_time_s.toFixed(1)}s`;
    els.mTickMs.textContent = `${m.step_ms.toFixed(2)} ms`;
    els.mUavs.textContent = `${m.active_uavs} / ${m.lost_uavs}`;
    els.mTasks.textContent = `${m.completed_tasks} / ${m.total_tasks}`;
    els.mDenied.textContent = `${m.gps_denied}`;
    els.mSpoof.textContent = `${m.spoof_alerts}`;
    els.mCol.textContent = `${m.collisions}`;
    els.mCol.className = m.collisions > 0 ? 'red' : 'green';
    els.mErr.textContent = `${m.avg_nav_err.toFixed(1)} m`;

    historyErr.push(m.avg_nav_err);
    historyLinks.push(m.comm_links);
    if (historyErr.length > MAX_HIST) historyErr.shift();
    if (historyLinks.length > MAX_HIST) historyLinks.shift();
    renderChart();

    // Update lists at ~4Hz to keep DOM snappy
    uiFrameCount++;
    if (uiFrameCount % 4 !== 0) return;

    // Jammers list (strictly escaped + CSP-safe data attributes, no inline onclick)
    els.jammerList.innerHTML = s.jammers.map((j) => {
      const color = j.type === 'RF_JAMMER' ? '#f5b638' : (j.type === 'GPS_JAMMER' ? '#b86bff' : '#ff4d5e');
      const idNum = Number(j.id) || 0;
      return `
        <div class="jammer-item" style="border-left: 3px solid ${color}; opacity:${j.on ? 1 : 0.45}">
          <div>
            <strong>${escHtml(j.lbl)}</strong><br/>
            <span style="color:#7f97b5">${escHtml(j.type)} · R=${Number(j.r)}m</span>
          </div>
          <div class="jammer-actions">
            <button class="mini-btn" data-action="toggle-jammer" data-id="${idNum}">${j.on ? 'Kapat' : 'Aç'}</button>
            <button class="mini-btn del" data-action="remove-jammer" data-id="${idNum}">Sil</button>
          </div>
        </div>`;
    }).join('') || '<div class="hint">Aktif EW karıştırıcı yok.</div>';

    // UAV Table (show up to 30 rows in stress mode)
    const slice = s.uavs.slice(0, 30);
    els.uavTbody.innerHTML = slice.map((u) => {
      const idNum = Number(u.id) || 0;
      const navBadge = u.st === 'LOST'
        ? '<span class="red">LOST</span>'
        : u.spoof
          ? '<span class="red">SPOOF!</span>'
          : u.gps_d
            ? '<span class="amber">INS</span>'
            : '<span class="green">GPS</span>';
      const snrCls = u.snr < 4 ? 'red' : (u.snr < 10 ? 'amber' : 'green');
      return `
        <tr style="opacity:${u.st === 'LOST' ? 0.45 : 1}">
          <td>${escHtml(u.cs)}</td>
          <td>${escHtml(u.st)}</td>
          <td>${Number(u.bat).toFixed(0)}%</td>
          <td class="${snrCls}">${Number(u.snr).toFixed(0)}dB</td>
          <td>${navBadge}</td>
          <td>${u.st === 'LOST' ? '-' : `<button class="mini-btn del" data-action="kill-uav" data-id="${idNum}">X</button>`}</td>
        </tr>`;
    }).join('');
  }

  // CSP-safe delegated click listeners (zero inline onclick handlers)
  els.jammerList.addEventListener('click', (ev) => {
    const btn = ev.target.closest('button[data-action]');
    if (!btn) return;
    const id = Number(btn.dataset.id);
    if (!Number.isInteger(id) || id < 0) return;
    if (btn.dataset.action === 'toggle-jammer') sendCmd(`TOGGLE_JAMMER ${id}`);
    else if (btn.dataset.action === 'remove-jammer') sendCmd(`REMOVE_JAMMER ${id}`);
  });

  els.uavTbody.addEventListener('click', (ev) => {
    const btn = ev.target.closest('button[data-action="kill-uav"]');
    if (!btn) return;
    const id = Number(btn.dataset.id);
    if (Number.isInteger(id) && id > 0) sendCmd(`KILL_UAV ${id}`);
  });

  function renderChart() {
    const w = chartCanvas.width;
    const h = chartCanvas.height;
    cctx.clearRect(0, 0, w, h);

    // Subtle grid
    cctx.strokeStyle = 'rgba(255,255,255,0.06)';
    cctx.lineWidth = 1;
    for (let y = 20; y < h; y += 25) {
      cctx.beginPath();
      cctx.moveTo(0, y);
      cctx.lineTo(w, y);
      cctx.stroke();
    }

    if (historyErr.length < 2) return;

    const maxErr = Math.max(15, ...historyErr);
    cctx.strokeStyle = '#f5b638';
    cctx.lineWidth = 1.8;
    cctx.beginPath();
    historyErr.forEach((v, i) => {
      const x = (i / (MAX_HIST - 1)) * w;
      const y = h - 8 - (v / maxErr) * (h - 22);
      if (i === 0) cctx.moveTo(x, y);
      else cctx.lineTo(x, y);
    });
    cctx.stroke();

    const maxLinks = Math.max(10, ...historyLinks);
    cctx.strokeStyle = '#38e8ff';
    cctx.lineWidth = 1.5;
    cctx.beginPath();
    historyLinks.forEach((v, i) => {
      const x = (i / (MAX_HIST - 1)) * w;
      const y = h - 8 - (v / maxLinks) * (h - 22);
      if (i === 0) cctx.moveTo(x, y);
      else cctx.lineTo(x, y);
    });
    cctx.stroke();

    cctx.font = '10px Consolas, monospace';
    cctx.fillStyle = '#f5b638';
    cctx.fillText(`EKF Hata (max ${maxErr.toFixed(1)}m)`, 6, 12);
    cctx.fillStyle = '#38e8ff';
    cctx.fillText(`RF Link (${historyLinks[historyLinks.length - 1]})`, w - 102, 12);
  }

  function renderMap() {
    requestAnimationFrame(renderMap);
    pulsePhase += 0.04;
    if (!state || !state.world) return;

    const W = canvas.width;
    const H = canvas.height;
    const sx = W / state.world.w;
    const sy = H / state.world.h;

    // Tactical radar background
    ctx.fillStyle = '#060c14';
    ctx.fillRect(0, 0, W, H);

    // Coordinate Grid (every 100m)
    ctx.strokeStyle = 'rgba(56, 232, 255, 0.06)';
    ctx.lineWidth = 1;
    ctx.font = '10px Consolas, monospace';
    ctx.fillStyle = 'rgba(127, 151, 181, 0.45)';
    for (let gx = 0; gx <= state.world.w; gx += 100) {
      const px = gx * sx;
      ctx.beginPath();
      ctx.moveTo(px, 0);
      ctx.lineTo(px, H);
      ctx.stroke();
      if (gx > 0) ctx.fillText(`${gx}m`, px + 3, 12);
    }
    for (let gy = 0; gy <= state.world.h; gy += 100) {
      const py = gy * sy;
      ctx.beginPath();
      ctx.moveTo(0, py);
      ctx.lineTo(W, py);
      ctx.stroke();
      if (gy > 0) ctx.fillText(`${gy}m`, 4, py - 3);
    }

    // 1. Electronic Warfare Jammer Envelopes
    for (const j of state.jammers) {
      if (!j.on) continue;
      const jx = j.x * sx;
      const jy = j.y * sy;
      const jr = j.r * sx;

      let rgb = '245, 182, 56';
      if (j.type === 'GPS_JAMMER') rgb = '184, 107, 255';
      else if (j.type === 'GPS_SPOOFER') rgb = '255, 77, 94';

      const grad = ctx.createRadialGradient(jx, jy, 4, jx, jy, jr);
      grad.addColorStop(0, `rgba(${rgb}, 0.28)`);
      grad.addColorStop(0.75, `rgba(${rgb}, 0.10)`);
      grad.addColorStop(1, `rgba(${rgb}, 0.0)`);
      ctx.fillStyle = grad;
      ctx.beginPath();
      ctx.arc(jx, jy, jr, 0, Math.PI * 2);
      ctx.fill();

      // Animated jamming pulse ring
      const pulseR = ((pulsePhase * 45) % jr);
      ctx.strokeStyle = `rgba(${rgb}, ${0.45 * (1 - pulseR / jr)})`;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.arc(jx, jy, pulseR, 0, Math.PI * 2);
      ctx.stroke();

      ctx.strokeStyle = `rgba(${rgb}, 0.55)`;
      ctx.setLineDash([6, 4]);
      ctx.beginPath();
      ctx.arc(jx, jy, jr, 0, Math.PI * 2);
      ctx.stroke();
      ctx.setLineDash([]);

      // Emitter icon
      ctx.fillStyle = `rgb(${rgb})`;
      ctx.beginPath();
      ctx.arc(jx, jy, 5, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillText(j.lbl, jx + 8, jy + 4);
    }

    // 2. No-Fly Zones (SAM coverage)
    for (const z of state.nfz) {
      const zx = z.x * sx;
      const zy = z.y * sy;
      const zr = z.r * sx;
      ctx.fillStyle = 'rgba(255, 50, 70, 0.14)';
      ctx.strokeStyle = 'rgba(255, 77, 94, 0.85)';
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      ctx.arc(zx, zy, zr, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = '#ff7b88';
      ctx.fillText(z.lbl, zx - 26, zy + 4);
    }

    // Build UAV lookup for RF mesh links
    const uavById = new Map();
    for (const u of state.uavs) uavById.set(u.id, u);

    // 3. RF Mesh Links
    if (els.chkLinks.checked) {
      for (const l of state.links) {
        const a = uavById.get(l.a);
        const b = uavById.get(l.b);
        if (!a || !b) continue;
        const strong = l.snr > 10;
        ctx.strokeStyle = strong ? 'rgba(48, 232, 141, 0.25)' : 'rgba(245, 182, 56, 0.35)';
        ctx.lineWidth = strong ? 1.1 : 1.0;
        ctx.beginPath();
        ctx.moveTo(a.x * sx, a.y * sy);
        ctx.lineTo(b.x * sx, b.y * sy);
        ctx.stroke();
      }
    }

    // 4. ISR Tasks / Targets
    for (const t of state.tasks) {
      const tx = t.x * sx;
      const ty = t.y * sy;
      const done = t.st === 'COMPLETED';
      const prog = t.st === 'IN_PROGRESS';

      ctx.strokeStyle = done ? '#30e88d' : (prog ? '#38e8ff' : '#f5b638');
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.arc(tx, ty, 11, 0, Math.PI * 2);
      ctx.stroke();

      if (t.pct > 0 && !done) {
        ctx.strokeStyle = '#30e88d';
        ctx.lineWidth = 3;
        ctx.beginPath();
        ctx.arc(tx, ty, 15, -Math.PI / 2, -Math.PI / 2 + (Math.PI * 2 * t.pct / 100));
        ctx.stroke();
      }

      // Crosshair diamond
      ctx.fillStyle = done ? '#30e88d' : '#f5b638';
      ctx.beginPath();
      ctx.moveTo(tx, ty - 5);
      ctx.lineTo(tx + 5, ty);
      ctx.lineTo(tx, ty + 5);
      ctx.lineTo(tx - 5, ty);
      ctx.closePath();
      ctx.fill();

      ctx.fillStyle = done ? '#7df2b8' : '#dce9f9';
      ctx.fillText(`${t.lbl}${done ? ' ✓' : ''}`, tx + 14, ty - 4);
    }

    // 5. UAV Planned A* Paths, EKF Ghosts & Physical Aircraft Symbols
    const compact = state.uavs.length > 25;
    for (const u of state.uavs) {
      const ux = u.x * sx;
      const uy = u.y * sy;

      if (u.st === 'LOST') {
        ctx.strokeStyle = '#ff4d5e';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(ux - 6, uy - 6); ctx.lineTo(ux + 6, uy + 6);
        ctx.moveTo(ux + 6, uy - 6); ctx.lineTo(ux - 6, uy + 6);
        ctx.stroke();
        if (!compact) {
          ctx.fillStyle = '#ff6b79';
          ctx.fillText(`${u.cs} [LOST]`, ux + 9, uy + 4);
        }
        continue;
      }

      // A* planned route
      if (els.chkPaths.checked && !compact && u.path && u.path.length > 0) {
        ctx.strokeStyle = 'rgba(56, 232, 255, 0.30)';
        ctx.setLineDash([4, 4]);
        ctx.lineWidth = 1.1;
        ctx.beginPath();
        ctx.moveTo(ux, uy);
        for (const wp of u.path) {
          ctx.lineTo(wp[0] * sx, wp[1] * sy);
        }
        ctx.stroke();
        ctx.setLineDash([]);
      }

      // EKF Estimated Ghost Position & Uncertainty Circle (visible when drifted)
      if (els.chkEkf.checked && !compact) {
        const ex = u.ex * sx;
        const ey = u.ey * sy;
        const drift = Math.hypot(u.x - u.ex, u.y - u.ey);
        if (drift > 4.0 || u.gps_d) {
          ctx.strokeStyle = u.spoof ? 'rgba(255, 77, 94, 0.7)' : 'rgba(245, 182, 56, 0.55)';
          ctx.setLineDash([3, 3]);
          ctx.lineWidth = 1.2;
          ctx.beginPath();
          ctx.arc(ex, ey, Math.min(48, Math.max(8, u.cov * sx)), 0, Math.PI * 2);
          ctx.stroke();
          ctx.beginPath();
          ctx.moveTo(ux, uy);
          ctx.lineTo(ex, ey);
          ctx.stroke();
          ctx.setLineDash([]);
        }
      }

      // Aircraft Chevron Icon
      ctx.save();
      ctx.translate(ux, uy);
      ctx.rotate(u.hdg);
      const sz = compact ? 5.5 : 9.5;
      ctx.fillStyle = u.spoof ? '#ff4d5e' : (u.gps_d ? '#f5b638' : '#38e8ff');
      ctx.beginPath();
      ctx.moveTo(sz, 0);
      ctx.lineTo(-sz * 0.8, -sz * 0.65);
      ctx.lineTo(-sz * 0.35, 0);
      ctx.lineTo(-sz * 0.8, sz * 0.65);
      ctx.closePath();
      ctx.fill();
      ctx.restore();

      if (!compact) {
        ctx.fillStyle = u.spoof ? '#ff7b88' : (u.gps_d ? '#ffd275' : '#cceeff');
        const tag = u.spoof ? ' [SPOOF!]' : (u.gps_d ? ' [INS]' : '');
        ctx.fillText(`${u.cs}${tag}`, ux + 11, uy - 6);
      }
    }
  }

  // Connect to live SSE telemetry stream from Node <-> C++20 bridge
  function connectStream() {
    const es = new EventSource('/api/stream');
    es.onopen = () => {
      els.connDot.style.background = '#30e88d';
    };
    es.onmessage = (ev) => {
      try {
        state = JSON.parse(ev.data);
        updateSidebarPanels(state);
      } catch (e) {
        // Ignore partial frames
      }
    };
    es.onerror = () => {
      els.connDot.style.background = '#ff4d5e';
    };
  }

  connectStream();
  requestAnimationFrame(renderMap);
})();
