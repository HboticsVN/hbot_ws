(function () {
  'use strict';

  const LITE_CHANNELS = ['basic', 'diagnostics'];
  const LIVE_CHANNELS = ['basic', 'diagnostics', 'diag_live', 'scan_bin'];

  // Start in lightweight Lite mode (burst GenericSubscription probes, NO continuous 200Hz IMU or radar)
  const ws = new HbotWsClient(LITE_CHANNELS);

  const connDot = document.getElementById('conn-dot');
  const rttPill = document.getElementById('rtt-pill');
  const batPill = document.getElementById('bat-pill');
  const sysPill = document.getElementById('sys-pill');
  const btnLiveToggle = document.getElementById('btn-live-toggle');
  const diagModeBadge = document.getElementById('diag-mode-badge');
  const probeModeSub = document.getElementById('probe-mode-sub');
  const liveCards = document.querySelectorAll('.live-only');

  const radarCanvas = document.getElementById('radar-canvas');
  const radarCtx = radarCanvas.getContext('2d');
  const btnRadarRange = document.getElementById('btn-radar-range');
  const btnResetDist = document.getElementById('btn-reset-dist');

  const rangeSteps = [2, 4, 8];
  let rangeIdx = 1;
  let liveEnabled = false;
  let latestScan = null;
  let distZeroOffset = 0;
  let lastRawDist = 0;

  function setStatusBadge(el, status) {
    if (!el) return;
    el.className = 'badge';
    if (status === 'ok') {
      el.classList.add('badge-ok');
      el.textContent = 'OK';
    } else if (status === 'stale') {
      el.classList.add('badge-stale');
      el.textContent = 'STALE';
    } else {
      el.classList.add('badge-missing');
      el.textContent = 'NO DATA';
    }
  }

  function setAngleBar(el, deg) {
    if (!el) return;
    const clamped = Math.max(-180, Math.min(180, deg));
    const pct = (Math.abs(clamped) / 180) * 50;
    if (clamped >= 0) {
      el.style.left = '50%';
      el.style.width = `${pct}%`;
    } else {
      el.style.left = `${50 - pct}%`;
      el.style.width = `${pct}%`;
    }
  }

  function applyLiveModeUi() {
    btnLiveToggle.textContent = liveEnabled ? 'Live Details: ON' : 'Live Details: OFF';
    btnLiveToggle.classList.toggle('btn-primary', liveEnabled);
    diagModeBadge.textContent = liveEnabled ? 'LIVE' : 'LITE';
    diagModeBadge.className = 'badge ' + (liveEnabled ? 'badge-ok' : 'badge-info');
    probeModeSub.textContent = liveEnabled
      ? 'Live mode: full /imu (200Hz), /scan radar & telemetry active'
      : 'Lite mode: burst Hz probe every 3s (low CPU)';

    liveCards.forEach((c) => c.classList.toggle('hidden', !liveEnabled));
    ws.setChannels(liveEnabled ? LIVE_CHANNELS : LITE_CHANNELS);

    if (liveEnabled) {
      requestAnimationFrame(resizeRadar);
    } else {
      latestScan = null;
    }
  }

  btnLiveToggle.addEventListener('click', () => {
    liveEnabled = !liveEnabled;
    applyLiveModeUi();
  });

  function resizeRadar() {
    if (!liveEnabled) return;
    const rect = radarCanvas.parentElement.getBoundingClientRect();
    if (rect.width < 10) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    radarCanvas.width = Math.round(rect.width * dpr);
    radarCanvas.height = Math.round(rect.height * dpr);
    radarCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
    drawRadar();
  }

  function drawRadar() {
    if (!liveEnabled) return;
    const rect = radarCanvas.parentElement.getBoundingClientRect();
    const w = rect.width;
    const h = rect.height;
    if (w < 10 || h < 10) return;
    const cx = w / 2;
    const cy = h / 2;
    const maxR = Math.min(w, h) * 0.44;
    const maxMeters = rangeSteps[rangeIdx];

    radarCtx.clearRect(0, 0, w, h);

    const rings = 4;
    radarCtx.font = '10px monospace';
    radarCtx.fillStyle = 'rgba(148, 163, 184, 0.7)';
    radarCtx.textAlign = 'left';
    for (let i = 1; i <= rings; i++) {
      const r = (maxR * i) / rings;
      radarCtx.beginPath();
      radarCtx.arc(cx, cy, r, 0, Math.PI * 2);
      radarCtx.strokeStyle = 'rgba(148, 163, 184, 0.16)';
      radarCtx.lineWidth = 1;
      radarCtx.stroke();
      const m = ((maxMeters * i) / rings).toFixed(1);
      radarCtx.fillText(`${m}m`, cx + 4, cy - r + 11);
    }

    radarCtx.beginPath();
    radarCtx.moveTo(cx - maxR, cy);
    radarCtx.lineTo(cx + maxR, cy);
    radarCtx.moveTo(cx, cy - maxR);
    radarCtx.lineTo(cx, cy + maxR);
    radarCtx.strokeStyle = 'rgba(148, 163, 184, 0.14)';
    radarCtx.stroke();

    radarCtx.beginPath();
    radarCtx.moveTo(cx, cy - 10);
    radarCtx.lineTo(cx - 6, cy + 6);
    radarCtx.lineTo(cx + 6, cy + 6);
    radarCtx.closePath();
    radarCtx.fillStyle = '#22d3ee';
    radarCtx.fill();

    if (!latestScan || !latestScan.ranges) {
      radarCtx.fillStyle = 'rgba(148, 163, 184, 0.55)';
      radarCtx.textAlign = 'center';
      radarCtx.font = '12px sans-serif';
      radarCtx.fillText('Waiting for /scan...', cx, cy + 28);
      return;
    }

    const { angle_min, angle_increment, range_min, range_max, ranges } = latestScan;
    const pxPerMeter = maxR / maxMeters;
    radarCtx.fillStyle = '#f43f5e';

    for (let i = 0; i < ranges.length; i++) {
      const dist = ranges[i];
      if (!dist || dist < range_min || dist > range_max || dist > maxMeters) continue;
      const a = angle_min + i * angle_increment;
      const rx = dist * Math.cos(a);
      const ry = dist * Math.sin(a);
      const px = cx - ry * pxPerMeter;
      const py = cy - rx * pxPerMeter;
      radarCtx.fillRect(px - 1.5, py - 1.5, 3, 3);
    }
  }

  btnRadarRange.addEventListener('click', () => {
    rangeIdx = (rangeIdx + 1) % rangeSteps.length;
    btnRadarRange.textContent = `Range: ${rangeSteps[rangeIdx]}m`;
    drawRadar();
  });

  btnResetDist.addEventListener('click', () => {
    distZeroOffset = lastRawDist;
    document.getElementById('odom-dist').textContent = '0.000 m';
  });

  window.addEventListener('resize', resizeRadar);

  ws.on('connect', () => connDot.classList.add('online'));
  ws.on('disconnect', () => connDot.classList.remove('online'));

  ws.on('rtt', ({ rttMs, connected }) => {
    if (!connected || rttMs === null) {
      rttPill.className = 'pill bad';
      rttPill.textContent = 'RTT: OFF';
    } else {
      rttPill.className = rttMs > 150 ? 'pill bad' : (rttMs > 80 ? 'pill warn' : 'pill ok');
      rttPill.textContent = `RTT: ${rttMs}ms`;
    }
  });

  ws.on('scan_binary', (scan) => {
    if (!liveEnabled) return;
    latestScan = scan;
    drawRadar();
  });

  ws.on('diagnostics_snapshot', (d) => {
    const s = d.scan || {};
    const imu = d.imu || {};
    const o = d.odom || {};
    const ow = d.odom_wheel || {};
    const bat = d.battery || {};
    const ctrl = d.control || {};

    // --- 1. Always-on Lightweight Health & Hz Table ---
    setStatusBadge(document.getElementById('tbl-scan-st'), s.status);
    document.getElementById('tbl-scan-hz').textContent = `${(s.hz || 0).toFixed(1)} Hz`;
    document.getElementById('tbl-scan-info').textContent = liveEnabled
      ? `${s.valid_rays || 0}/${s.total_rays || 0} rays`
      : 'Burst probe';

    setStatusBadge(document.getElementById('tbl-imu-st'), imu.status);
    document.getElementById('tbl-imu-hz').textContent = `${(imu.hz || 0).toFixed(1)} Hz`;
    document.getElementById('tbl-imu-info').textContent = liveEnabled
      ? `yaw ${(imu.yaw_deg || 0).toFixed(1)}°`
      : 'Burst probe';

    setStatusBadge(document.getElementById('tbl-odom-st'), o.status);
    document.getElementById('tbl-odom-hz').textContent = `${(o.hz || 0).toFixed(1)} Hz`;
    document.getElementById('tbl-odom-info').textContent = `vx ${(o.vx || 0).toFixed(2)} | wz ${(o.wz || 0).toFixed(2)}`;

    setStatusBadge(document.getElementById('tbl-odomw-st'), ow.status);
    document.getElementById('tbl-odomw-hz').textContent = `${(ow.hz || 0).toFixed(1)} Hz`;
    document.getElementById('tbl-odomw-info').textContent = liveEnabled ? 'Live' : 'Burst probe';

    const pct = Math.round(bat.percent || 0);
    const v = (bat.voltage || 0).toFixed(2);
    setStatusBadge(document.getElementById('tbl-bat-st'), bat.status);
    document.getElementById('tbl-bat-hz').textContent = bat.status === 'ok' ? '1.0 Hz' : '0.0 Hz';
    document.getElementById('tbl-bat-info').textContent = `${pct}% (${v} V)`;

    batPill.textContent = `BAT: ${pct}%`;
    batPill.className = pct > 40 ? 'pill ok' : (pct > 20 ? 'pill warn' : 'pill bad');

    const updateCmdRow = (prefix, c) => {
      c = c || {};
      setStatusBadge(document.getElementById(`cmd-${prefix}-st`), c.status);
      document.getElementById(`cmd-${prefix}-hz`).textContent = `${(c.hz || 0).toFixed(1)} Hz`;
      document.getElementById(`cmd-${prefix}-val`).textContent = liveEnabled
        ? `${(c.vx || 0).toFixed(2)} / ${(c.wz || 0).toFixed(2)}`
        : (c.status === 'ok' ? 'active' : 'idle');
    };
    updateCmdRow('teleop', ctrl.teleop_topic);
    updateCmdRow('nav', ctrl.nav_topic);
    updateCmdRow('final', ctrl.final_topic);

    // --- 2. TF Tree ---
    const tfList = d.tf || [];
    const okCount = tfList.filter((t) => t.ok).length;
    document.getElementById('tf-summary').textContent = `${okCount} / ${tfList.length} OK`;
    const tbody = document.getElementById('tf-tbody');
    tbody.innerHTML = '';
    tfList.forEach((t) => {
      const tr = document.createElement('tr');
      tr.innerHTML = `
        <td>${t.parent} &rarr; ${t.child}</td>
        <td><span class="badge ${t.ok ? 'badge-ok' : 'badge-missing'}">${t.ok ? 'OK' : 'MISS'}</span></td>
        <td>${t.ok ? `${t.x.toFixed(2)}, ${t.y.toFixed(2)}, ${t.z.toFixed(2)}` : '--'}</td>
        <td>${t.ok ? `${t.yaw_deg.toFixed(1)}°` : '--'}</td>
      `;
      tbody.appendChild(tr);
    });

    // --- 3. System & Power ---
    const estopBadge = document.getElementById('estop-badge');
    if (ctrl.estop_active) {
      estopBadge.className = 'badge badge-missing';
      estopBadge.textContent = 'E-STOP';
    } else {
      estopBadge.className = 'badge badge-ok';
      estopBadge.textContent = 'READY';
    }
    document.getElementById('ctrl-lease').textContent = ctrl.lease_active
      ? `#${ctrl.owner_id} (${ctrl.last_rx_age_ms}ms)`
      : 'Idle';

    const sys = d.system || {};
    const tempStr = sys.cpu_temp_c >= 0 ? `${sys.cpu_temp_c.toFixed(1)}°C` : 'N/A';
    sysPill.textContent = `CPU: ${Math.round(sys.cpu || 0)}% | TEMP: ${tempStr}`;
    document.getElementById('sys-ip').textContent = `IP: ${sys.ip || '--'} (${sys.wifi_interface || ''})`;
    document.getElementById('sys-mode').textContent = (sys.workflow_mode || 'idle').toUpperCase();
    document.getElementById('sys-cpu').textContent = `${(sys.cpu || 0).toFixed(1)}%`;
    document.getElementById('sys-ram').textContent = `${(sys.ram || 0).toFixed(1)}% (${sys.ram_used_mb || 0}MB)`;
    document.getElementById('sys-temp').textContent = tempStr;
    document.getElementById('sys-disk').textContent = `${(sys.disk || 0).toFixed(1)}%`;
    document.getElementById('sys-ws').textContent = String(sys.ws_clients || 0);
    document.getElementById('sys-wmode').textContent = (sys.wifi_mode || 'sta').toUpperCase();
    document.getElementById('sys-ssid').textContent = sys.ssid || 'Disconnected';
    document.getElementById('sys-sig').textContent = `${sys.signal || 0}%`;

    // --- 4. Live Details Cards (only updated when Live Details is ON) ---
    if (!liveEnabled) return;

    setStatusBadge(document.getElementById('scan-status'), s.status);
    document.getElementById('scan-frame').textContent = `frame: ${s.frame_id || '--'}`;
    document.getElementById('scan-hz').textContent = `${(s.hz || 0).toFixed(1)} Hz`;
    document.getElementById('scan-age').textContent = s.age_ms >= 0 ? `${s.age_ms} ms` : '--';
    document.getElementById('scan-rays').textContent = `${s.valid_rays || 0} / ${s.total_rays || 0}`;
    document.getElementById('scan-minmax').textContent = `${(s.min_range || 0).toFixed(2)} / ${(s.max_range || 0).toFixed(2)} m`;

    setStatusBadge(document.getElementById('imu-status'), imu.status);
    document.getElementById('imu-frame').textContent = `frame: ${imu.frame_id || '--'}`;
    document.getElementById('imu-hz').textContent = `${(imu.hz || 0).toFixed(1)} Hz`;
    document.getElementById('imu-age').textContent = imu.age_ms >= 0 ? `${imu.age_ms} ms` : '--';
    document.getElementById('imu-roll').textContent = `${(imu.roll_deg || 0).toFixed(1)}°`;
    document.getElementById('imu-pitch').textContent = `${(imu.pitch_deg || 0).toFixed(1)}°`;
    document.getElementById('imu-yaw').textContent = `${(imu.yaw_deg || 0).toFixed(1)}°`;
    setAngleBar(document.getElementById('bar-roll'), imu.roll_deg || 0);
    setAngleBar(document.getElementById('bar-pitch'), imu.pitch_deg || 0);
    setAngleBar(document.getElementById('bar-yaw'), imu.yaw_deg || 0);
    document.getElementById('imu-gx').textContent = (imu.gx || 0).toFixed(3);
    document.getElementById('imu-gy').textContent = (imu.gy || 0).toFixed(3);
    document.getElementById('imu-gz').textContent = (imu.gz || 0).toFixed(3);
    document.getElementById('imu-ax').textContent = (imu.ax || 0).toFixed(3);
    document.getElementById('imu-ay').textContent = (imu.ay || 0).toFixed(3);
    document.getElementById('imu-az').textContent = (imu.az || 0).toFixed(3);

    setStatusBadge(document.getElementById('odom-status'), o.status);
    document.getElementById('odom-frames').textContent =
      o.frame_id ? `${o.frame_id} -> ${o.child_frame_id}` : 'frame: --';
    document.getElementById('odom-hz').textContent = `${(o.hz || 0).toFixed(1)} Hz`;
    document.getElementById('odom-age').textContent = o.age_ms >= 0 ? `${o.age_ms} ms` : '--';
    lastRawDist = o.distance || 0;
    document.getElementById('odom-dist').textContent = `${Math.max(0, lastRawDist - distZeroOffset).toFixed(3)} m`;
    document.getElementById('odom-x').textContent = `${(o.x || 0).toFixed(3)} m`;
    document.getElementById('odom-y').textContent = `${(o.y || 0).toFixed(3)} m`;
    document.getElementById('odom-yaw').textContent = `${(o.yaw_deg || 0).toFixed(1)}°`;
    document.getElementById('odom-vx').textContent = `${(o.vx || 0).toFixed(3)} m/s`;
    document.getElementById('odom-wz').textContent = `${(o.wz || 0).toFixed(3)} r/s`;
    document.getElementById('odom-wheel-hz').textContent =
      ow.status === 'ok' ? `${(ow.hz || 0).toFixed(1)} Hz` : (ow.status || 'n/a');
  });

  ws.connect();
})();
