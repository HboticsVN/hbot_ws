(function () {
  'use strict';

  const HEARTBEAT_MS = 100;
  const CMD_THROTTLE_MS = 40;
  const RTT_WARN_MS = 150;
  const DEADZONE = 0.06;

  // Lightweight channel subscription: NO /map, NO /scan, NO /imu
  const ws = new HbotWsClient(['basic', 'teleop']);

  const connDot = document.getElementById('conn-dot');
  const rttPill = document.getElementById('rtt-pill');
  const batPill = document.getElementById('bat-pill');
  const btnStickMode = document.getElementById('btn-stick-mode');
  const btnEstop = document.getElementById('btn-estop');
  const safetyBanner = document.getElementById('safety-banner');
  const cmdVxEl = document.getElementById('cmd-vx');
  const cmdWzEl = document.getElementById('cmd-wz');
  const odomVxEl = document.getElementById('odom-vx');
  const odomWzEl = document.getElementById('odom-wz');
  const linkStateEl = document.getElementById('link-state');

  const singleView = document.getElementById('single-stick-view');
  const dualView = document.getElementById('dual-stick-view');
  const linearSlider = document.getElementById('linear-slider');
  const angularSlider = document.getElementById('angular-slider');
  const linearVal = document.getElementById('linear-val');
  const angularVal = document.getElementById('angular-val');

  let estopActive = false;
  let dualMode = localStorage.getItem('hbot_manual_mode') === 'dual';
  let maxLinear = parseFloat(localStorage.getItem('hbot_max_linear') || linearSlider.value);
  let maxAngular = parseFloat(localStorage.getItem('hbot_max_angular') || angularSlider.value);

  linearSlider.value = maxLinear.toFixed(2);
  angularSlider.value = maxAngular.toFixed(2);
  linearVal.textContent = `${maxLinear.toFixed(2)} m/s`;
  angularVal.textContent = `${maxAngular.toFixed(2)} rad/s`;

  let currentCmd = { x: 0, z: 0 };
  let isDriving = false;
  let lastCmdSentMs = 0;
  let heartbeatTimer = null;
  let lastRttMs = null;

  function updateBanner() {
    if (!ws.connected) {
      safetyBanner.className = 'safety-banner danger';
      safetyBanner.textContent = 'DISCONNECTED — Backend auto-stops robot within 300ms';
      return;
    }
    if (estopActive) {
      safetyBanner.className = 'safety-banner danger';
      safetyBanner.textContent = 'EMERGENCY STOP ACTIVE — Motors Locked';
      return;
    }
    if (lastRttMs !== null && lastRttMs > RTT_WARN_MS) {
      safetyBanner.className = 'safety-banner warn';
      safetyBanner.textContent = `HIGH LATENCY (${lastRttMs} ms > ${RTT_WARN_MS} ms) — Drive with caution`;
      return;
    }
    safetyBanner.className = 'safety-banner hidden';
  }

  function applyEstopUi(active) {
    estopActive = active;
    btnEstop.classList.toggle('active', active);
    btnEstop.textContent = active ? 'STOPPED' : 'E-STOP';
    if (active) {
      stopDriving(false);
    }
    updateBanner();
  }

  // Heartbeat keeps active backend lease alive while joystick is held steady
  function startHeartbeat() {
    if (heartbeatTimer) return;
    heartbeatTimer = setInterval(() => {
      if (isDriving && ws.connected && !estopActive) {
        ws.send({ type: 'hb', t: Date.now() });
      }
    }, HEARTBEAT_MS);
  }

  function stopHeartbeat() {
    if (heartbeatTimer) {
      clearInterval(heartbeatTimer);
      heartbeatTimer = null;
    }
  }

  function publishCommand(vx, wz, force = false) {
    currentCmd.x = vx;
    currentCmd.z = wz;
    cmdVxEl.textContent = `${vx.toFixed(2)} m/s`;
    cmdWzEl.textContent = `${wz.toFixed(2)} rad/s`;

    if (estopActive || !ws.connected) {
      return;
    }

    const isZero = Math.abs(vx) < 1e-3 && Math.abs(wz) < 1e-3;
    if (isZero) {
      if (isDriving || force) {
        isDriving = false;
        stopHeartbeat();
        ws.send({ type: 'teleop_stop' });
      }
      return;
    }

    const now = performance.now();
    if (!isDriving) {
      isDriving = true;
      startHeartbeat();
      force = true;
    }
    if (force || now - lastCmdSentMs >= CMD_THROTTLE_MS) {
      lastCmdSentMs = now;
      ws.send({
        type: 'teleop',
        x: Number(vx.toFixed(3)),
        z: Number(wz.toFixed(3)),
        t: Date.now()
      });
    }
  }

  function stopDriving(sendStop = true) {
    singleStick.reset();
    leftStick.reset();
    rightStick.reset();
    currentCmd = { x: 0, z: 0 };
    cmdVxEl.textContent = '0.00 m/s';
    cmdWzEl.textContent = '0.00 rad/s';
    isDriving = false;
    stopHeartbeat();
    if (sendStop && ws.connected) {
      ws.send({ type: 'teleop_stop' });
    }
  }

  // Multi-touch Pointer-based Joystick Canvas component
  class VirtualStick {
    constructor(zoneEl, canvasEl, mode, onChange) {
      this.zone = zoneEl;
      this.canvas = canvasEl;
      this.ctx = canvasEl.getContext('2d');
      this.mode = mode; // 'both' | 'vertical' | 'horizontal'
      this.onChange = onChange;
      this.pointerId = null;
      this.nx = 0; // -1..1
      this.ny = 0; // -1..1 (up is negative screen Y -> positive forward)
      this.w = 200;
      this.h = 200;
      this.radius = 70;

      this.bindEvents();
      this.resize();
    }

    resize() {
      const rect = this.zone.getBoundingClientRect();
      if (rect.width < 10 || rect.height < 10) return;
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      this.w = rect.width;
      this.h = rect.height;
      this.canvas.width = Math.round(this.w * dpr);
      this.canvas.height = Math.round(this.h * dpr);
      this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      this.radius = Math.max(40, Math.min(this.w, this.h) * 0.36);
      this.draw();
    }

    reset() {
      this.pointerId = null;
      this.nx = 0;
      this.ny = 0;
      this.draw();
    }

    bindEvents() {
      this.canvas.addEventListener('pointerdown', (e) => {
        if (this.pointerId !== null || estopActive) return;
        e.preventDefault();
        this.pointerId = e.pointerId;
        this.canvas.setPointerCapture(e.pointerId);
        this.updateFromEvent(e);
      });

      this.canvas.addEventListener('pointermove', (e) => {
        if (e.pointerId !== this.pointerId) return;
        e.preventDefault();
        this.updateFromEvent(e);
      });

      const release = (e) => {
        if (e.pointerId !== this.pointerId) return;
        e.preventDefault();
        this.pointerId = null;
        this.nx = 0;
        this.ny = 0;
        this.draw();
        this.onChange(0, 0, true);
      };

      this.canvas.addEventListener('pointerup', release);
      this.canvas.addEventListener('pointercancel', release);
    }

    updateFromEvent(e) {
      const rect = this.canvas.getBoundingClientRect();
      const cx = this.w / 2;
      const cy = this.h / 2;
      let dx = (e.clientX - rect.left) - cx;
      let dy = (e.clientY - rect.top) - cy;

      if (this.mode === 'vertical') dx = 0;
      if (this.mode === 'horizontal') dy = 0;

      const dist = Math.hypot(dx, dy);
      if (dist > this.radius) {
        const scale = this.radius / dist;
        dx *= scale;
        dy *= scale;
      }

      let nx = dx / this.radius;
      let ny = dy / this.radius;

      // Apply deadzone
      if (Math.hypot(nx, ny) < DEADZONE) {
        nx = 0;
        ny = 0;
      }

      this.nx = nx;
      this.ny = ny;
      this.draw();
      this.onChange(this.nx, this.ny, false);
    }

    draw() {
      const ctx = this.ctx;
      const cx = this.w / 2;
      const cy = this.h / 2;
      const r = this.radius;

      ctx.clearRect(0, 0, this.w, this.h);

      if (this.mode === 'both') {
        // Outer & inner rings
        ctx.beginPath();
        ctx.arc(cx, cy, r, 0, Math.PI * 2);
        ctx.strokeStyle = 'rgba(34, 211, 238, 0.22)';
        ctx.lineWidth = 3;
        ctx.stroke();

        ctx.beginPath();
        ctx.arc(cx, cy, r * 0.5, 0, Math.PI * 2);
        ctx.strokeStyle = 'rgba(148, 163, 184, 0.12)';
        ctx.lineWidth = 1;
        ctx.stroke();

        // Crosshair
        ctx.beginPath();
        ctx.moveTo(cx - r, cy);
        ctx.lineTo(cx + r, cy);
        ctx.moveTo(cx, cy - r);
        ctx.lineTo(cx, cy + r);
        ctx.strokeStyle = 'rgba(148, 163, 184, 0.14)';
        ctx.stroke();
      } else if (this.mode === 'vertical') {
        ctx.beginPath();
        ctx.roundRect(cx - 26, cy - r, 52, r * 2, 26);
        ctx.fillStyle = 'rgba(15, 23, 42, 0.9)';
        ctx.strokeStyle = 'rgba(34, 211, 238, 0.28)';
        ctx.lineWidth = 2;
        ctx.fill();
        ctx.stroke();

        ctx.beginPath();
        ctx.moveTo(cx - 20, cy);
        ctx.lineTo(cx + 20, cy);
        ctx.strokeStyle = 'rgba(148, 163, 184, 0.35)';
        ctx.stroke();
      } else {
        ctx.beginPath();
        ctx.roundRect(cx - r, cy - 26, r * 2, 52, 26);
        ctx.fillStyle = 'rgba(15, 23, 42, 0.9)';
        ctx.strokeStyle = 'rgba(34, 211, 238, 0.28)';
        ctx.lineWidth = 2;
        ctx.fill();
        ctx.stroke();

        ctx.beginPath();
        ctx.moveTo(cx, cy - 20);
        ctx.lineTo(cx, cy + 20);
        ctx.strokeStyle = 'rgba(148, 163, 184, 0.35)';
        ctx.stroke();
      }

      const kx = cx + this.nx * r;
      const ky = cy + this.ny * r;

      if (this.pointerId !== null) {
        ctx.beginPath();
        ctx.moveTo(cx, cy);
        ctx.lineTo(kx, ky);
        ctx.strokeStyle = 'rgba(34, 211, 238, 0.55)';
        ctx.lineWidth = 4;
        ctx.stroke();
      }

      const knobR = Math.max(24, Math.min(34, r * 0.3));
      ctx.beginPath();
      ctx.arc(kx, ky, knobR, 0, Math.PI * 2);
      const grad = ctx.createRadialGradient(kx - 5, ky - 5, 2, kx, ky, knobR);
      if (estopActive) {
        grad.addColorStop(0, '#fecaca');
        grad.addColorStop(1, '#dc2626');
      } else {
        grad.addColorStop(0, '#ffffff');
        grad.addColorStop(0.3, '#22d3ee');
        grad.addColorStop(1, '#0284c7');
      }
      ctx.fillStyle = grad;
      ctx.shadowColor = estopActive ? '#ef4444' : '#22d3ee';
      ctx.shadowBlur = this.pointerId !== null ? 16 : 6;
      ctx.fill();
      ctx.shadowBlur = 0;
    }
  }

  let dualLinearNorm = 0;
  let dualAngularNorm = 0;

  const singleStick = new VirtualStick(
    document.getElementById('zone-single'),
    document.getElementById('canvas-single'),
    'both',
    (nx, ny, force) => {
      publishCommand(-ny * maxLinear, -nx * maxAngular, force);
    }
  );

  const leftStick = new VirtualStick(
    document.getElementById('zone-left'),
    document.getElementById('canvas-left'),
    'vertical',
    (_nx, ny, force) => {
      dualLinearNorm = -ny;
      publishCommand(dualLinearNorm * maxLinear, dualAngularNorm * maxAngular, force);
    }
  );

  const rightStick = new VirtualStick(
    document.getElementById('zone-right'),
    document.getElementById('canvas-right'),
    'horizontal',
    (nx, _ny, force) => {
      dualAngularNorm = -nx;
      publishCommand(dualLinearNorm * maxLinear, dualAngularNorm * maxAngular, force);
    }
  );

  function applyStickMode() {
    stopDriving(true);
    dualLinearNorm = 0;
    dualAngularNorm = 0;
    if (dualMode) {
      singleView.classList.add('hidden');
      dualView.classList.remove('hidden');
      btnStickMode.textContent = '2-Stick RC';
    } else {
      dualView.classList.add('hidden');
      singleView.classList.remove('hidden');
      btnStickMode.textContent = '1-Stick';
    }
    requestAnimationFrame(resizeAllSticks);
  }

  function resizeAllSticks() {
    singleStick.resize();
    leftStick.resize();
    rightStick.resize();
  }

  btnStickMode.addEventListener('click', () => {
    dualMode = !dualMode;
    localStorage.setItem('hbot_manual_mode', dualMode ? 'dual' : 'single');
    applyStickMode();
  });

  linearSlider.addEventListener('input', (e) => {
    maxLinear = parseFloat(e.target.value);
    linearVal.textContent = `${maxLinear.toFixed(2)} m/s`;
    localStorage.setItem('hbot_max_linear', maxLinear.toFixed(2));
  });

  angularSlider.addEventListener('input', (e) => {
    maxAngular = parseFloat(e.target.value);
    angularVal.textContent = `${maxAngular.toFixed(2)} rad/s`;
    localStorage.setItem('hbot_max_angular', maxAngular.toFixed(2));
  });

  btnEstop.addEventListener('click', () => {
    const next = !estopActive;
    ws.send({ type: 'estop_toggle', active: next });
    applyEstopUi(next);
  });

  // Safety stop on tab hide, phone lock, or window blur
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) stopDriving(true);
  });
  window.addEventListener('blur', () => stopDriving(true));
  window.addEventListener('pagehide', () => stopDriving(true));
  window.addEventListener('resize', resizeAllSticks);

  // WebSocket event bindings
  ws.on('connect', () => {
    connDot.classList.add('online');
    linkStateEl.textContent = 'ONLINE';
    linkStateEl.style.color = 'var(--green)';
    updateBanner();
  });

  ws.on('disconnect', () => {
    connDot.classList.remove('online');
    linkStateEl.textContent = 'OFFLINE';
    linkStateEl.style.color = 'var(--red)';
    stopDriving(false);
    updateBanner();
  });

  ws.on('rtt', ({ rttMs, connected }) => {
    lastRttMs = rttMs;
    if (!connected || rttMs === null) {
      rttPill.className = 'pill bad';
      rttPill.textContent = 'RTT: OFF';
    } else if (rttMs > RTT_WARN_MS) {
      rttPill.className = 'pill bad';
      rttPill.textContent = `RTT: ${rttMs}ms`;
    } else if (rttMs > 80) {
      rttPill.className = 'pill warn';
      rttPill.textContent = `RTT: ${rttMs}ms`;
    } else {
      rttPill.className = 'pill ok';
      rttPill.textContent = `RTT: ${rttMs}ms`;
    }
    updateBanner();
  });

  ws.on('battery_status', (d) => {
    const pct = Math.round(d.percent || 0);
    batPill.textContent = `BAT: ${pct}% (${(d.voltage || 0).toFixed(1)}V)`;
    batPill.className = pct > 40 ? 'pill ok' : (pct > 20 ? 'pill warn' : 'pill bad');
  });

  ws.on('odom_status', (d) => {
    odomVxEl.textContent = `${(d.vx || 0).toFixed(2)} m/s`;
    odomWzEl.textContent = `${(d.wz || 0).toFixed(2)} rad/s`;
  });

  ws.on('estop_status', (d) => {
    applyEstopUi(Boolean(d.active));
  });

  ws.on('mode_status', (d) => {
    if (typeof d.estop_active === 'boolean') {
      applyEstopUi(d.estop_active);
    }
  });

  ws.on('teleop_timeout', (d) => {
    showToast(d.message || 'Heartbeat timeout — robot stopped', 'warn');
    stopDriving(false);
  });

  ws.on('teleop_rejected', (d) => {
    showToast(d.message || 'Another controller is driving', 'warn');
  });

  applyStickMode();
  ws.connect();
})();
