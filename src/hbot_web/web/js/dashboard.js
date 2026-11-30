(function () {
  'use strict';

  const HEARTBEAT_MS = 100;
  const CMD_THROTTLE_MS = 50;

  const ws = new HbotWsClient(['basic', 'teleop', 'map', 'system']);

  // Header & status elements
  const connDot = document.getElementById('conn-dot');
  const ipPill = document.getElementById('ip-pill');
  const sysPill = document.getElementById('sys-pill');
  const batPill = document.getElementById('bat-pill');
  const wifiPill = document.getElementById('wifi-pill');
  const rttPill = document.getElementById('rtt-pill');

  // Map workspace elements
  const mapWorkspace = document.getElementById('map-workspace');
  const mapCanvas = document.getElementById('map-canvas');
  const mapCtx = mapCanvas.getContext('2d');
  const workflowBadge = document.getElementById('workflow-mode');
  const activeMapLabel = document.getElementById('active-map-label');
  const btnPoseEstimate = document.getElementById('btn-pose-estimate');
  const btnNavGoal = document.getElementById('btn-nav-goal');
  const btnEstop = document.getElementById('btn-estop');

  // Robot tab elements
  const odomVxEl = document.getElementById('odom-vx');
  const odomWzEl = document.getElementById('odom-wz');
  const poseXEl = document.getElementById('pose-x');
  const poseYEl = document.getElementById('pose-y');
  const poseYawEl = document.getElementById('pose-yaw');
  const poseSrcEl = document.getElementById('pose-src');

  // State
  let estopActive = false;
  let currentWorkflowMode = 'idle';
  let activeRunningMapName = null;
  let modeSwitchPending = false;
  let modeSwitchTimeout = null;
  let mapsCatalog = [];
  let selectedMapId = null;

  const btnModeMapping = document.getElementById('btn-mode-mapping');
  const btnModeNav = document.getElementById('btn-mode-nav');
  const btnModeIdle = document.getElementById('btn-mode-idle');

  function updateModeButtonsUi() {
    [btnModeMapping, btnModeNav, btnModeIdle].forEach((b) => {
      b.classList.remove('mode-running', 'mode-mapping', 'mode-navigation', 'mode-idle');
    });

    if (modeSwitchPending) {
      btnModeMapping.disabled = true;
      btnModeNav.disabled = true;
      btnModeIdle.disabled = true;
      return;
    }

    const selectedMap = mapsCatalog.find((m) => m.id === selectedMapId);
    const sameNavMap =
      currentWorkflowMode === 'navigation' &&
      (!selectedMap || !activeRunningMapName || selectedMap.name === activeRunningMapName);

    btnModeMapping.disabled = currentWorkflowMode === 'mapping';
    btnModeNav.disabled = sameNavMap;
    btnModeIdle.disabled = currentWorkflowMode === 'idle';

    if (currentWorkflowMode === 'mapping') {
      btnModeMapping.classList.add('mode-running', 'mode-mapping');
    } else if (currentWorkflowMode === 'navigation') {
      btnModeNav.classList.add('mode-running', 'mode-navigation');
    } else {
      btnModeIdle.classList.add('mode-running', 'mode-idle');
    }
  }

  function requestSwitchMode(payload) {
    if (modeSwitchPending) return;
    modeSwitchPending = true;
    updateModeButtonsUi();
    ws.send({ type: 'switch_mode', ...payload });
    clearTimeout(modeSwitchTimeout);
    modeSwitchTimeout = setTimeout(() => {
      modeSwitchPending = false;
      updateModeButtonsUi();
    }, 5000);
  }

  // Map & overlay state (with cached offscreen canvas for OccupancyGrid)
  let mapMeta = null;
  let cachedMapCanvas = null;
  let laserScan = null;
  let planPoints = [];
  let robotPose = { x: 0, y: 0, yaw: 0 };
  let laserPose = { x: 0.08, y: 0, yaw: Math.PI };
  let hasTfPose = false;

  // Pose estimate / Goal drag state
  let poseEstimateMode = false;
  let goalSetMode = false;
  let dragPointerId = null;
  let dragStart = null;
  let dragEnd = null;
  let mapDrawPending = false;

  function scheduleMapDraw() {
    if (mapDrawPending) return;
    mapDrawPending = true;
    requestAnimationFrame(() => {
      mapDrawPending = false;
      drawMap();
    });
  }

  function rebuildMapOffscreen(info, gridInt8) {
    const w = info.width;
    const h = info.height;
    if (!w || !h) return;

    const off = document.createElement('canvas');
    off.width = w;
    off.height = h;
    const octx = off.getContext('2d');
    const img = octx.createImageData(w, h);
    const dst = img.data;

    for (let y = 0; y < h; y++) {
      const rosRow = (h - 1 - y) * w;
      const imgRow = y * w * 4;
      for (let x = 0; x < w; x++) {
        const val = gridInt8[rosRow + x];
        const idx = imgRow + x * 4;
        if (val === 0) {
          dst[idx] = 240; dst[idx + 1] = 244; dst[idx + 2] = 248; dst[idx + 3] = 255;
        } else if (val >= 50) {
          dst[idx] = 15; dst[idx + 1] = 23; dst[idx + 2] = 42; dst[idx + 3] = 255;
        } else {
          dst[idx] = 100; dst[idx + 1] = 116; dst[idx + 2] = 139; dst[idx + 3] = 255;
        }
      }
    }
    octx.putImageData(img, 0, 0);
    cachedMapCanvas = off;
  }

  function getMapTransform() {
    if (!mapMeta) return null;
    const mapW = mapMeta.width;
    const mapH = mapMeta.height;
    const scale = Math.min(mapCanvas.width / mapW, mapCanvas.height / mapH);
    const offsetX = (mapCanvas.width - mapW * scale) / 2;
    const offsetY = (mapCanvas.height - mapH * scale) / 2;
    return { mapW, mapH, scale, offsetX, offsetY };
  }

  function drawMap() {
    mapCtx.clearRect(0, 0, mapCanvas.width, mapCanvas.height);

    if (!mapMeta || !cachedMapCanvas) {
      mapCtx.fillStyle = '#0b101d';
      mapCtx.fillRect(0, 0, mapCanvas.width, mapCanvas.height);
      mapCtx.fillStyle = 'rgba(148, 163, 184, 0.55)';
      mapCtx.font = '14px sans-serif';
      mapCtx.textAlign = 'center';
      mapCtx.fillText('Waiting for OccupancyGrid (/map)...', mapCanvas.width / 2, mapCanvas.height / 2);
      return;
    }

    const tf = getMapTransform();
    mapCtx.imageSmoothingEnabled = false;
    mapCtx.drawImage(cachedMapCanvas, tf.offsetX, tf.offsetY, tf.mapW * tf.scale, tf.mapH * tf.scale);

    const worldToPixel = (wx, wy) => {
      const rx = (wx - mapMeta.origin.x) / mapMeta.resolution;
      const ry = (wy - mapMeta.origin.y) / mapMeta.resolution;
      return {
        x: tf.offsetX + rx * tf.scale,
        y: tf.offsetY + (tf.mapH - ry) * tf.scale
      };
    };

    // LaserScan overlay
    if (laserScan && laserScan.ranges) {
      mapCtx.fillStyle = '#f43f5e';
      const { angle_min, angle_increment, range_min, range_max, ranges } = laserScan;
      for (let i = 0; i < ranges.length; i++) {
        const r = ranges[i];
        if (!r || r < range_min || r > range_max) continue;
        const a = laserPose.yaw + angle_min + i * angle_increment;
        const p = worldToPixel(laserPose.x + r * Math.cos(a), laserPose.y + r * Math.sin(a));
        mapCtx.fillRect(p.x - 1.8, p.y - 1.8, 3.6, 3.6);
      }
    }

    // Global plan overlay
    if (planPoints.length > 1) {
      mapCtx.beginPath();
      for (let i = 0; i < planPoints.length; i++) {
        const p = worldToPixel(planPoints[i].x, planPoints[i].y);
        if (i === 0) mapCtx.moveTo(p.x, p.y);
        else mapCtx.lineTo(p.x, p.y);
      }
      mapCtx.strokeStyle = '#f59e0b';
      mapCtx.lineWidth = 3;
      mapCtx.stroke();
    }

    // Robot arrow
    const rp = worldToPixel(robotPose.x, robotPose.y);
    mapCtx.save();
    mapCtx.translate(rp.x, rp.y);
    mapCtx.rotate(-robotPose.yaw + Math.PI / 2);
    mapCtx.beginPath();
    mapCtx.moveTo(0, -10);
    mapCtx.lineTo(-7, 7);
    mapCtx.lineTo(0, 3);
    mapCtx.lineTo(7, 7);
    mapCtx.closePath();
    mapCtx.fillStyle = '#22d3ee';
    mapCtx.strokeStyle = '#020617';
    mapCtx.lineWidth = 2;
    mapCtx.fill();
    mapCtx.stroke();
    mapCtx.restore();

    // Drag arrow for Pose Estimate / Set Goal
    if ((poseEstimateMode || goalSetMode) && dragStart && dragEnd) {
      const color = goalSetMode ? '#f59e0b' : '#22c55e';
      mapCtx.beginPath();
      mapCtx.moveTo(dragStart.x, dragStart.y);
      mapCtx.lineTo(dragEnd.x, dragEnd.y);
      mapCtx.strokeStyle = color;
      mapCtx.lineWidth = 3;
      mapCtx.stroke();

      const ang = Math.atan2(dragEnd.y - dragStart.y, dragEnd.x - dragStart.x);
      mapCtx.beginPath();
      mapCtx.moveTo(dragEnd.x, dragEnd.y);
      mapCtx.lineTo(dragEnd.x - 12 * Math.cos(ang - Math.PI / 6), dragEnd.y - 12 * Math.sin(ang - Math.PI / 6));
      mapCtx.lineTo(dragEnd.x - 12 * Math.cos(ang + Math.PI / 6), dragEnd.y - 12 * Math.sin(ang + Math.PI / 6));
      mapCtx.closePath();
      mapCtx.fillStyle = color;
      mapCtx.fill();
    }
  }

  function resizeMapCanvas() {
    const parent = mapCanvas.parentElement;
    if (!parent) return;
    mapCanvas.width = parent.clientWidth;
    mapCanvas.height = parent.clientHeight;
    scheduleMapDraw();
  }
  window.addEventListener('resize', resizeMapCanvas);
  setTimeout(resizeMapCanvas, 100);

  // Pose Estimate & Nav Goal tools (Pointer Events: mouse + touch)
  btnPoseEstimate.addEventListener('click', () => {
    if (!mapMeta) {
      showToast('Wait for /map before setting Pose Estimate.', 'error');
      return;
    }
    poseEstimateMode = !poseEstimateMode;
    goalSetMode = false;
    btnNavGoal.classList.remove('tool-active');
    btnPoseEstimate.classList.toggle('tool-active', poseEstimateMode);
    if (poseEstimateMode) showToast('Click & drag on map to set 2D Pose Estimate', 'info');
  });

  btnNavGoal.addEventListener('click', () => {
    if (!goalSetMode && currentWorkflowMode !== 'navigation') {
      showToast('Switch to Navigation mode before setting a goal.', 'error');
      return;
    }
    if (!mapMeta) {
      showToast('Wait for /map before setting Nav Goal.', 'error');
      return;
    }
    goalSetMode = !goalSetMode;
    poseEstimateMode = false;
    btnPoseEstimate.classList.remove('tool-active');
    btnNavGoal.classList.toggle('tool-active', goalSetMode);
    if (goalSetMode) showToast('Click & drag on map to set Navigation Goal', 'info');
  });

  mapCanvas.addEventListener('pointerdown', (e) => {
    if ((!poseEstimateMode && !goalSetMode) || !mapMeta) return;
    e.preventDefault();
    const rect = mapCanvas.getBoundingClientRect();
    dragPointerId = e.pointerId;
    mapCanvas.setPointerCapture(e.pointerId);
    dragStart = { x: e.clientX - rect.left, y: e.clientY - rect.top };
    dragEnd = { ...dragStart };
  });

  mapCanvas.addEventListener('pointermove', (e) => {
    if (e.pointerId !== dragPointerId || !dragStart) return;
    const rect = mapCanvas.getBoundingClientRect();
    dragEnd = { x: e.clientX - rect.left, y: e.clientY - rect.top };
    scheduleMapDraw();
  });

  mapCanvas.addEventListener('pointerup', (e) => {
    if (e.pointerId !== dragPointerId || !dragStart || !dragEnd || !mapMeta) return;
    dragPointerId = null;

    const dx = dragEnd.x - dragStart.x;
    const dy = dragEnd.y - dragStart.y;
    const yaw = Math.hypot(dx, dy) < 5 ? 0.0 : Math.atan2(-dy, dx);

    const tf = getMapTransform();
    const imgX = (dragStart.x - tf.offsetX) / tf.scale;
    const imgY = tf.mapH - (dragStart.y - tf.offsetY) / tf.scale;
    const wx = mapMeta.origin.x + imgX * mapMeta.resolution;
    const wy = mapMeta.origin.y + imgY * mapMeta.resolution;

    if (goalSetMode) {
      ws.send({ type: 'goal_pose_cmd', x: wx, y: wy, yaw });
      showToast(`Nav Goal: (${wx.toFixed(2)}, ${wy.toFixed(2)}, yaw=${yaw.toFixed(2)})`, 'success');
    } else if (poseEstimateMode) {
      ws.send({ type: 'initialpose_cmd', x: wx, y: wy, yaw });
      showToast(`Initial Pose: (${wx.toFixed(2)}, ${wy.toFixed(2)}, yaw=${yaw.toFixed(2)})`, 'success');
    }

    poseEstimateMode = false;
    goalSetMode = false;
    btnPoseEstimate.classList.remove('tool-active');
    btnNavGoal.classList.remove('tool-active');
    dragStart = null;
    dragEnd = null;
    scheduleMapDraw();
  });

  // --- Compact Teleop (Joystick + WASD + Heartbeat) ---
  const joyZone = document.getElementById('joystick-zone');
  const joyCanvas = document.getElementById('joystick-canvas');
  const joyCtx = joyCanvas.getContext('2d');
  const joyHint = document.getElementById('joy-hint');
  const linearSlider = document.getElementById('linear-limit');
  const angularSlider = document.getElementById('angular-limit');
  const linearVal = document.getElementById('linear-limit-val');
  const angularVal = document.getElementById('angular-limit-val');

  let maxLinear = parseFloat(linearSlider.value);
  let maxAngular = parseFloat(angularSlider.value);
  let joyPointerId = null;
  let joyNx = 0;
  let joyNy = 0;
  let activeKeys = {};
  let isDriving = false;
  let hbTimer = null;
  let lastCmdTime = 0;

  linearSlider.addEventListener('input', (e) => {
    maxLinear = parseFloat(e.target.value);
    linearVal.textContent = maxLinear.toFixed(2);
  });

  angularSlider.addEventListener('input', (e) => {
    maxAngular = parseFloat(e.target.value);
    angularVal.textContent = maxAngular.toFixed(1);
  });

  function startHb() {
    if (hbTimer) return;
    hbTimer = setInterval(() => {
      if (isDriving && ws.connected && !estopActive) {
        ws.send({ type: 'hb', t: Date.now() });
      }
    }, HEARTBEAT_MS);
  }

  function stopHb() {
    if (hbTimer) {
      clearInterval(hbTimer);
      hbTimer = null;
    }
  }

  function sendTeleop(vx, wz, force = false) {
    if (estopActive || !ws.connected) return;
    const isZero = Math.abs(vx) < 1e-3 && Math.abs(wz) < 1e-3;
    if (isZero) {
      if (isDriving || force) {
        isDriving = false;
        stopHb();
        ws.send({ type: 'teleop_stop' });
      }
      joyHint.textContent = 'DRIVE / WASD';
      return;
    }
    joyHint.textContent = `L:${vx.toFixed(2)} A:${wz.toFixed(2)}`;
    const now = performance.now();
    if (!isDriving) {
      isDriving = true;
      startHb();
      force = true;
    }
    if (force || now - lastCmdTime >= CMD_THROTTLE_MS) {
      lastCmdTime = now;
      ws.send({ type: 'teleop', x: Number(vx.toFixed(3)), z: Number(wz.toFixed(3)), t: Date.now() });
    }
  }

  function drawJoy() {
    const w = joyCanvas.width;
    const h = joyCanvas.height;
    const cx = w / 2;
    const cy = h / 2 - 4;
    const r = Math.min(w, h) * 0.36;

    joyCtx.clearRect(0, 0, w, h);
    joyCtx.beginPath();
    joyCtx.arc(cx, cy, r, 0, Math.PI * 2);
    joyCtx.strokeStyle = 'rgba(34, 211, 238, 0.25)';
    joyCtx.lineWidth = 2;
    joyCtx.stroke();

    const kx = cx + joyNx * r;
    const ky = cy + joyNy * r;
    joyCtx.beginPath();
    joyCtx.arc(kx, ky, 15, 0, Math.PI * 2);
    joyCtx.fillStyle = estopActive ? '#ef4444' : '#22d3ee';
    joyCtx.fill();
  }

  function resizeJoy() {
    joyCanvas.width = joyZone.clientWidth || 152;
    joyCanvas.height = joyZone.clientHeight || 126;
    drawJoy();
  }
  setTimeout(resizeJoy, 120);

  joyCanvas.addEventListener('pointerdown', (e) => {
    if (estopActive) return;
    e.preventDefault();
    joyPointerId = e.pointerId;
    joyCanvas.setPointerCapture(e.pointerId);
    handleJoyMove(e);
  });

  joyCanvas.addEventListener('pointermove', (e) => {
    if (e.pointerId !== joyPointerId) return;
    e.preventDefault();
    handleJoyMove(e);
  });

  function handleJoyMove(e) {
    const rect = joyCanvas.getBoundingClientRect();
    const cx = joyCanvas.width / 2;
    const cy = joyCanvas.height / 2 - 4;
    const r = Math.min(joyCanvas.width, joyCanvas.height) * 0.36;
    let dx = (e.clientX - rect.left) - cx;
    let dy = (e.clientY - rect.top) - cy;
    const d = Math.hypot(dx, dy);
    if (d > r) {
      dx = (dx / d) * r;
      dy = (dy / d) * r;
    }
    joyNx = dx / r;
    joyNy = dy / r;
    drawJoy();
    sendTeleop(-joyNy * maxLinear, -joyNx * maxAngular, false);
  }

  const releaseJoy = (e) => {
    if (e.pointerId !== joyPointerId) return;
    joyPointerId = null;
    joyNx = 0;
    joyNy = 0;
    drawJoy();
    sendTeleop(0, 0, true);
  };
  joyCanvas.addEventListener('pointerup', releaseJoy);
  joyCanvas.addEventListener('pointercancel', releaseJoy);

  // Keyboard teleop — IGNORE when typing inside any input / textarea!
  function isInputFocused(target) {
    if (!target) return false;
    const tag = target.tagName;
    return tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || target.isContentEditable;
  }

  function updateKeyboardCmd() {
    if (joyPointerId !== null) return;
    let vx = 0;
    let wz = 0;
    if (activeKeys.w) vx += maxLinear;
    if (activeKeys.s) vx -= maxLinear;
    if (activeKeys.a) wz += maxAngular;
    if (activeKeys.d) wz -= maxAngular;
    sendTeleop(vx, wz, true);
  }

  window.addEventListener('keydown', (e) => {
    if (isInputFocused(e.target)) return;
    const k = e.key.toLowerCase();
    if (k === ' ') {
      e.preventDefault();
      activeKeys = {};
      sendTeleop(0, 0, true);
    } else if (['w', 'a', 's', 'd'].includes(k)) {
      if (!activeKeys[k]) {
        activeKeys[k] = true;
        updateKeyboardCmd();
      }
    }
  });

  window.addEventListener('keyup', (e) => {
    if (isInputFocused(e.target)) return;
    const k = e.key.toLowerCase();
    if (['w', 'a', 's', 'd'].includes(k) && activeKeys[k]) {
      delete activeKeys[k];
      updateKeyboardCmd();
    }
  });

  window.addEventListener('blur', () => {
    activeKeys = {};
    joyPointerId = null;
    joyNx = 0;
    joyNy = 0;
    drawJoy();
    sendTeleop(0, 0, true);
  });

  // E-Stop
  function applyEstop(active) {
    estopActive = active;
    btnEstop.classList.toggle('active', active);
    btnEstop.textContent = active ? 'STOPPED' : 'E-STOP';
    mapWorkspace.classList.toggle('estop-frame', active);
    if (active) {
      isDriving = false;
      stopHb();
      joyNx = 0;
      joyNy = 0;
    }
    drawJoy();
  }

  btnEstop.addEventListener('click', () => {
    const next = !estopActive;
    ws.send({ type: 'estop_toggle', active: next });
    applyEstop(next);
    showToast(next ? 'EMERGENCY STOP ENGAGED' : 'Emergency Stop released', next ? 'error' : 'success');
  });

  // --- Tabs ---
  document.querySelectorAll('.tab-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('.tab-btn').forEach((b) => b.classList.remove('active'));
      document.querySelectorAll('.tab-pane').forEach((p) => p.classList.remove('active'));
      btn.classList.add('active');
      const id = btn.dataset.tab;
      document.getElementById(id).classList.add('active');
      if (id === 'map-tab') {
        ws.send({ type: 'list_maps' });
        ws.send({ type: 'get_mode_status' });
      }
    });
  });

  // --- Maps Workflow ---
  btnModeMapping.addEventListener('click', () => {
    if (currentWorkflowMode === 'mapping') return;
    requestSwitchMode({ mode: 'mapping' });
  });
  btnModeNav.addEventListener('click', () => {
    if (!selectedMapId) {
      showToast('Select a saved map first.', 'error');
      return;
    }
    const selectedMap = mapsCatalog.find((m) => m.id === selectedMapId);
    if (currentWorkflowMode === 'navigation' && selectedMap && selectedMap.name === activeRunningMapName) {
      return;
    }
    requestSwitchMode({ mode: 'navigation', map_id: selectedMapId });
  });
  btnModeIdle.addEventListener('click', () => {
    if (currentWorkflowMode === 'idle') return;
    requestSwitchMode({ mode: 'idle' });
  });
  document.getElementById('btn-refresh-maps').addEventListener('click', () => {
    ws.send({ type: 'list_maps' });
  });
  document.getElementById('btn-save-map-execute').addEventListener('click', () => {
    const inp = document.getElementById('map-save-name-input');
    const name = inp.value.trim();
    if (!name) {
      showToast('Enter a valid map name.', 'error');
      return;
    }
    ws.send({ type: 'save_map', name });
    showToast(`Saving map '${name}'...`, 'info');
    inp.value = '';
  });

  // --- WebSocket Handlers ---
  ws.on('connect', () => {
    connDot.classList.add('online');
    ws.send({ type: 'list_maps' });
    ws.send({ type: 'get_mode_status' });
  });

  ws.on('disconnect', () => {
    connDot.classList.remove('online');
    isDriving = false;
    stopHb();
  });

  ws.on('rtt', ({ rttMs, connected }) => {
    if (!connected || rttMs === null) {
      rttPill.className = 'pill bad';
      rttPill.textContent = 'RTT: OFF';
    } else {
      rttPill.className = rttMs > 150 ? 'pill bad' : (rttMs > 80 ? 'pill warn' : 'pill ok');
      rttPill.textContent = `RTT: ${rttMs}ms`;
    }
  });

  ws.on('battery_status', (d) => {
    const pct = Math.round(d.percent || 0);
    batPill.textContent = `BAT: ${pct}% (${(d.voltage || 0).toFixed(1)}V)`;
    batPill.className = pct > 40 ? 'pill ok' : (pct > 20 ? 'pill warn' : 'pill bad');
  });

  ws.on('system_status', (d) => {
    ipPill.textContent = `IP: ${d.ip || '--'}`;
    sysPill.textContent = `CPU: ${Math.round(d.cpu || 0)}% | RAM: ${Math.round(d.ram || 0)}%`;
    if (d.wifi_mode === 'ap') {
      wifiPill.className = 'pill warn';
      wifiPill.textContent = `AP: ${d.ssid || 'hbot_ap'}`;
    } else {
      wifiPill.className = d.ssid ? 'pill ok' : 'pill';
      wifiPill.textContent = `STA: ${d.ssid || 'Disconnected'}`;
    }
  });

  // Single unified odom_status handler (fixes duplicate overwrite bug)
  ws.on('odom_status', (d) => {
    odomVxEl.textContent = (d.vx || 0).toFixed(2);
    odomWzEl.textContent = (d.wz || 0).toFixed(2);
    if (!hasTfPose && currentWorkflowMode !== 'navigation') {
      robotPose = { x: d.x || 0, y: d.y || 0, yaw: d.yaw || 0 };
      laserPose = {
        x: robotPose.x + 0.08 * Math.cos(robotPose.yaw),
        y: robotPose.y + 0.08 * Math.sin(robotPose.yaw),
        yaw: robotPose.yaw + Math.PI
      };
      poseXEl.textContent = `${robotPose.x.toFixed(2)} m`;
      poseYEl.textContent = `${robotPose.y.toFixed(2)} m`;
      poseYawEl.textContent = `${robotPose.yaw.toFixed(2)} rad`;
      poseSrcEl.textContent = '(odom)';
      scheduleMapDraw();
    }
  });

  ws.on('map_pose_status', (d) => {
    hasTfPose = true;
    robotPose = { x: d.x, y: d.y, yaw: d.yaw };
    if (typeof d.laser_x === 'number') {
      laserPose = { x: d.laser_x, y: d.laser_y, yaw: d.laser_yaw };
    } else {
      laserPose = {
        x: d.x + 0.08 * Math.cos(d.yaw),
        y: d.y + 0.08 * Math.sin(d.yaw),
        yaw: d.yaw + Math.PI
      };
    }
    poseXEl.textContent = `${d.x.toFixed(2)} m`;
    poseYEl.textContent = `${d.y.toFixed(2)} m`;
    poseYawEl.textContent = `${d.yaw.toFixed(2)} rad`;
    poseSrcEl.textContent = `(tf:${d.frame || 'map'})`;
    scheduleMapDraw();
  });

  ws.on('amcl_pose_status', (d) => {
    if (hasTfPose || currentWorkflowMode !== 'navigation') return;
    robotPose = { x: d.x, y: d.y, yaw: d.yaw };
    poseXEl.textContent = `${d.x.toFixed(2)} m`;
    poseYEl.textContent = `${d.y.toFixed(2)} m`;
    poseYawEl.textContent = `${d.yaw.toFixed(2)} rad`;
    poseSrcEl.textContent = '(amcl)';
    scheduleMapDraw();
  });

  ws.on('map_binary', ({ info, data }) => {
    mapMeta = info;
    rebuildMapOffscreen(info, data);
    scheduleMapDraw();
  });

  ws.on('scan_binary', (scan) => {
    laserScan = scan;
    scheduleMapDraw();
  });

  ws.on('plan_status', (d) => {
    planPoints = d.points || [];
    scheduleMapDraw();
  });

  ws.on('estop_status', (d) => applyEstop(Boolean(d.active)));

  ws.on('mode_status', (d) => {
    modeSwitchPending = false;
    clearTimeout(modeSwitchTimeout);
    currentWorkflowMode = d.mode || 'idle';
    activeRunningMapName = d.active_map || null;
    workflowBadge.textContent = currentWorkflowMode.toUpperCase();
    workflowBadge.className = 'badge ' + (
      currentWorkflowMode === 'mapping' ? 'badge-ok'
        : currentWorkflowMode === 'navigation' ? 'badge-info' : 'badge-stale'
    );
    activeMapLabel.textContent = d.active_map ? `Map: ${d.active_map}` : 'No Map Loaded';
    document.getElementById('save-map-section').classList.toggle('hidden', currentWorkflowMode !== 'mapping');
    if (typeof d.estop_active === 'boolean') {
      applyEstop(d.estop_active);
    }
    if (currentWorkflowMode !== 'navigation') {
      planPoints = [];
      goalSetMode = false;
      btnNavGoal.classList.remove('tool-active');
    }
    updateModeButtonsUi();
    if (d.message) showToast(d.message, d.success === false ? 'error' : 'info');
  });

  ws.on('maps_list', (d) => {
    const maps = d.maps || [];
    mapsCatalog = maps;
    const list = document.getElementById('saved-maps-list');
    list.innerHTML = '';
    if (!maps.length) {
      list.innerHTML = '<div class="placeholder">No saved maps yet.</div>';
      updateModeButtonsUi();
      return;
    }
    maps.forEach((m) => {
      if (m.is_active && !selectedMapId) selectedMapId = m.id;
      const row = document.createElement('div');
      row.className = 'list-item' + (selectedMapId === m.id ? ' selected' : '');
      row.innerHTML = `
        <div>
          <strong>${m.name}</strong>
          <div class="meta">${m.created_at || ''}</div>
        </div>
        <button class="btn btn-sm btn-danger">Del</button>
      `;
      row.addEventListener('click', (e) => {
        if (e.target.closest('button')) return;
        selectedMapId = m.id;
        list.querySelectorAll('.list-item').forEach((el) => el.classList.remove('selected'));
        row.classList.add('selected');
        updateModeButtonsUi();
        showToast(`Selected map: ${m.name}`, 'info');
      });
      row.querySelector('button').addEventListener('click', (e) => {
        e.stopPropagation();
        if (confirm(`Delete map "${m.name}"?`)) {
          ws.send({ type: 'delete_map', id: m.id });
        }
      });
      list.appendChild(row);
    });
    updateModeButtonsUi();
  });

  ws.on('save_map_response', (d) => showToast(d.message, d.success ? 'success' : 'error'));
  ws.on('delete_map_response', (d) => showToast(d.message, d.success ? 'success' : 'error'));
  ws.on('teleop_timeout', (d) => showToast(d.message, 'warn'));

  updateModeButtonsUi();
  ws.connect();
})();
