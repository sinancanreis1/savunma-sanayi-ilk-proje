(() => {
  const rpmCanvas = document.getElementById('dial-rpm');
  const spdCanvas = document.getElementById('dial-spd');
  const rctx = rpmCanvas.getContext('2d');
  const sctx = spdCanvas.getContext('2d');

  const els = {
    connDot: document.getElementById('conn-dot'),
    lampSafety: document.getElementById('lamp-safety'),
    lampMil: document.getElementById('lamp-mil'),
    lampAmber: document.getElementById('lamp-amber'),
    lampRed: document.getElementById('lamp-red'),
    lampTcu: document.getElementById('lamp-tcu'),
    btnReset: document.getElementById('btn-reset'),
    rngThr: document.getElementById('rng-thr'),
    rngBrk: document.getElementById('rng-brk'),
    rngGrd: document.getElementById('rng-grd'),
    lblThr: document.getElementById('lbl-thr'),
    lblBrk: document.getElementById('lbl-brk'),
    lblGrd: document.getElementById('lbl-grd'),
    mLoad: document.getElementById('m-load'),
    mFrames: document.getElementById('m-frames'),
    mStep: document.getElementById('m-step'),
    vGear: document.getElementById('v-gear'),
    vTorque: document.getElementById('v-torque'),
    vCoolant: document.getElementById('v-coolant'),
    vOil: document.getElementById('v-oil'),
    vBatt: document.getElementById('v-batt'),
    canTbody: document.getElementById('can-tbody'),
    dtcList: document.getElementById('dtc-list'),
    udsSess: document.getElementById('uds-sess'),
    udsSec: document.getElementById('uds-sec'),
    udsLog: document.getElementById('uds-log'),
    udsInput: document.getElementById('uds-input'),
    btnUdsSend: document.getElementById('btn-uds-send'),
    btnAutoKey: document.getElementById('btn-auto-key')
  };

  let state = null;
  let lastSuggestedKeyCmd = null;
  let domCounter = 0;

  function escHtml(v) {
    return String(v)
      .replace(/&/g, '&amp;')
      .replace(/</g, '&lt;')
      .replace(/>/g, '&gt;')
      .replace(/"/g, '&quot;')
      .replace(/'/g, '&#39;');
  }

  // Authorized off-board diagnostic tester key calculation (ECU server never leaks the key)
  function computeTesterKeyHex(seed) {
    const mixed = (seed ^ 0xA5C3) & 0xFFFF;
    const rotated = (((mixed << 5) | (mixed >>> 11)) & 0xFFFF);
    const key = (rotated + 0x1357) & 0xFFFF;
    const hi = ((key >>> 8) & 0xFF).toString(16).toUpperCase().padStart(2, '0');
    const lo = (key & 0xFF).toString(16).toUpperCase().padStart(2, '0');
    return `27 02 ${hi} ${lo}`;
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
      console.error(e);
    }
  }

  els.rngThr.addEventListener('input', () => {
    els.lblThr.textContent = `${els.rngThr.value}%`;
    sendCmd(`THROTTLE ${els.rngThr.value}`);
  });
  els.rngBrk.addEventListener('input', () => {
    els.lblBrk.textContent = `${els.rngBrk.value}%`;
    sendCmd(`BRAKE ${els.rngBrk.value}`);
  });
  els.rngGrd.addEventListener('input', () => {
    els.lblGrd.textContent = `${els.rngGrd.value}%`;
    sendCmd(`GRADE ${els.rngGrd.value}`);
  });

  els.btnReset.addEventListener('click', () => {
    els.rngThr.value = 25; els.lblThr.textContent = '25%';
    els.rngBrk.value = 0;  els.lblBrk.textContent = '0%';
    els.rngGrd.value = 0;  els.lblGrd.textContent = '0%';
    sendCmd('RESET');
  });

  document.querySelectorAll('.fault-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      const fault = btn.dataset.fault;
      const next = !btn.classList.contains('active');
      sendCmd(`FAULT ${fault} ${next ? 1 : 0}`);
    });
  });

  document.querySelectorAll('.q-btn[data-uds]').forEach((btn) => {
    btn.addEventListener('click', () => sendCmd(`UDS ${btn.dataset.uds}`));
  });

  els.btnAutoKey.addEventListener('click', () => {
    if (lastSuggestedKeyCmd) {
      sendCmd(`UDS ${lastSuggestedKeyCmd}`);
    } else {
      sendCmd('UDS 27 01');
    }
  });

  els.btnUdsSend.addEventListener('click', () => {
    const val = els.udsInput.value.trim();
    if (val) {
      sendCmd(`UDS ${val}`);
      els.udsInput.value = '';
    }
  });
  els.udsInput.addEventListener('keydown', (e) => {
    if (e.key === 'Enter') els.btnUdsSend.click();
  });

  function drawDial(ctx, w, h, val, maxVal, unit, dangerFrom) {
    ctx.clearRect(0, 0, w, h);
    const cx = w / 2;
    const cy = h * 0.58;
    const r = 72;
    const startA = Math.PI * 0.78;
    const endA = Math.PI * 2.22;
    const ratio = Math.max(0, Math.min(1, val / maxVal));
    const curA = startA + (endA - startA) * ratio;

    // Background arc
    ctx.lineWidth = 10;
    ctx.strokeStyle = '#192736';
    ctx.beginPath();
    ctx.arc(cx, cy, r, startA, endA);
    ctx.stroke();

    // Danger arc segment
    const dStart = startA + (endA - startA) * (dangerFrom / maxVal);
    ctx.strokeStyle = 'rgba(255, 75, 92, 0.35)';
    ctx.beginPath();
    ctx.arc(cx, cy, r, dStart, endA);
    ctx.stroke();

    // Active arc
    ctx.strokeStyle = val >= dangerFrom ? '#ff4b5c' : '#4de08a';
    ctx.beginPath();
    ctx.arc(cx, cy, r, startA, curA);
    ctx.stroke();

    // Needle
    ctx.strokeStyle = '#e8f5ff';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx + Math.cos(curA) * (r - 12), cy + Math.sin(curA) * (r - 12));
    ctx.stroke();

    ctx.fillStyle = '#4de08a';
    ctx.beginPath();
    ctx.arc(cx, cy, 5, 0, Math.PI * 2);
    ctx.fill();

    // Digital readout
    ctx.fillStyle = '#ffffff';
    ctx.font = 'bold 22px Consolas, monospace';
    ctx.textAlign = 'center';
    ctx.fillText(Math.round(val).toString(), cx, cy + 36);
    ctx.fillStyle = '#7f95ab';
    ctx.font = '11px Consolas, monospace';
    ctx.fillText(unit, cx, cy + 52);
  }

  function updateUI(s) {
    // Lamps
    els.lampSafety.textContent = s.safety;
    els.lampSafety.className = 'lamp ' + (s.safety === 'NORMAL' ? 'ok' : (s.safety === 'LIMP_HOME' ? 'amber-on' : 'red-on'));
    els.lampMil.className = 'lamp' + (s.veh.mil ? ' amber-on' : '');
    els.lampAmber.className = 'lamp' + (s.veh.amber ? ' amber-on' : '');
    els.lampRed.className = 'lamp' + (s.veh.red ? ' red-on' : '');
    els.lampTcu.textContent = s.veh.tcu_timeout ? 'TCU HB: LOST' : 'TCU HB: OK';
    els.lampTcu.className = 'lamp ' + (s.veh.tcu_timeout ? 'red-on' : 'ok');

    // Fault buttons sync
    document.getElementById('flt-COOLING').classList.toggle('active', s.faults.cooling);
    document.getElementById('flt-OIL').classList.toggle('active', s.faults.oil);
    document.getElementById('flt-TCU_CAN').classList.toggle('active', s.faults.tcu_can);
    document.getElementById('flt-ALT').classList.toggle('active', s.faults.alt);
    document.getElementById('flt-FIRE').classList.toggle('active', s.faults.fire);

    // Dials & digital readouts
    drawDial(rctx, rpmCanvas.width, rpmCanvas.height, s.veh.rpm, 2500, 'RPM', 2100);
    drawDial(sctx, spdCanvas.width, spdCanvas.height, s.veh.speed, 80, 'km/h', 65);

    els.vGear.textContent = `G${s.veh.gear}`;
    els.vTorque.textContent = `${s.veh.torque}%`;
    els.vCoolant.textContent = `${s.veh.coolant.toFixed(1)} °C`;
    els.vCoolant.className = s.veh.coolant >= 105 ? 'red' : (s.veh.coolant >= 96 ? 'amber' : 'green');
    els.vOil.textContent = `${s.veh.oil_kpa.toFixed(0)} kPa`;
    els.vOil.className = s.veh.oil_kpa <= 130 ? 'red' : 'green';
    els.vBatt.textContent = `${s.veh.batt_v.toFixed(1)}V / ${s.veh.alt_v.toFixed(1)}V`;
    els.vBatt.className = s.veh.batt_v < 23.5 ? 'amber' : 'green';

    els.mLoad.textContent = `${s.bus.load_pct.toFixed(1)}%`;
    els.mFrames.textContent = `${s.bus.total_frames}`;
    els.mStep.textContent = `${s.step_ms.toFixed(3)} ms`;

    // UDS status
    els.udsSess.textContent = s.uds.session === 3 ? 'EXTENDED (0x03)' : 'DEFAULT (0x01)';
    els.udsSec.textContent = s.uds.unlocked ? 'AÇIK (LEVEL 1)' : 'KİLİTLİ';
    els.udsSec.className = s.uds.unlocked ? 'green' : 'amber';

    // Throttle DOM table updates slightly for smooth readability
    domCounter++;
    if (domCounter % 3 !== 0) return;

    // CAN Bus Sniffer table (strictly escaped)
    const frames = [...s.bus.frames].reverse();
    els.canTbody.innerHTML = frames.map((f) => {
      const cls = f.pgn === 65226 ? 'red' : (f.pgn === 61444 ? 'green' : '');
      return `<tr class="${cls}">
        <td>${Number(f.ts)}</td>
        <td>${escHtml(f.id)}</td>
        <td>${Number(f.pgn)}</td>
        <td>0x${Number(f.sa).toString(16).toUpperCase().padStart(2, '0')}</td>
        <td>${escHtml(f.name)}</td>
        <td>${escHtml(f.data)}</td>
      </tr>`;
    }).join('');

    // DTC list
    if (s.uds.dtcs.length === 0) {
      els.dtcList.innerHTML = '<div class="hint">Aktif arıza kaydı yok.</div>';
    } else {
      els.dtcList.innerHTML = s.uds.dtcs.map((d) => `
        <div class="dtc-item">
          <strong>DTC ${escHtml(d.code)}</strong> · ${d.active ? '<span class="red">ACTIVE</span>' : '<span class="amber">STORED</span>'}<br/>
          SPN: ${Number(d.spn)} | FMI: ${Number(d.fmi)} | Tekrar: ${Number(d.oc)}
        </div>
      `).join('');
    }

    // UDS log + compute key locally on diagnostic tester from raw 67 01 seed response
    if (s.uds.log.length > 0) {
      const latest = s.uds.log[s.uds.log.length - 1];
      const seedMatch = String(latest.resp).match(/^67 01 ([0-9A-F]{2}) ([0-9A-F]{2})$/);
      if (seedMatch) {
        const seedVal = (parseInt(seedMatch[1], 16) << 8) | parseInt(seedMatch[2], 16);
        lastSuggestedKeyCmd = seedVal === 0 ? null : computeTesterKeyHex(seedVal);
      }

      els.udsLog.innerHTML = [...s.uds.log].reverse().map((l) => {
        const isNeg = String(l.resp).startsWith('7F');
        return `<div class="uds-entry">
          <div style="color:#7f95ab">[${Number(l.ts)}ms] TX → <strong style="color:#3ad4ff">${escHtml(l.req)}</strong></div>
          <div>RX ← <strong class="${isNeg ? 'red' : 'green'}">${escHtml(l.resp)}</strong></div>
          <div style="color:#dce8f5;margin-top:2px">${escHtml(l.text)}</div>
        </div>`;
      }).join('');
    }
  }

  const es = new EventSource('/api/stream');
  es.onopen = () => { els.connDot.style.background = '#4de08a'; };
  es.onerror = () => { els.connDot.style.background = '#ff4b5c'; };
  es.onmessage = (ev) => {
    try {
      state = JSON.parse(ev.data);
      updateUI(state);
    } catch (_) {}
  };
})();
