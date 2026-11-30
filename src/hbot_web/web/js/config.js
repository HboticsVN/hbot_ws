(function () {
  'use strict';

  // Only subscribe to basic, wifi, and system (NO /map, NO /scan, NO /imu, NO TF!)
  const ws = new HbotWsClient(['basic', 'wifi', 'system']);

  const connDot = document.getElementById('conn-dot');
  const ipPill = document.getElementById('ip-pill');
  const wifiPill = document.getElementById('wifi-pill');
  const batPill = document.getElementById('bat-pill');
  const rttPill = document.getElementById('rtt-pill');

  const wifiModeToggle = document.getElementById('wifi-mode-toggle');
  const lblSta = document.getElementById('lbl-sta');
  const lblAp = document.getElementById('lbl-ap');
  const wifiStaBanner = document.getElementById('wifi-sta-banner');
  const wifiApBanner = document.getElementById('wifi-ap-banner');
  const btnScanWifi = document.getElementById('btn-scan-wifi');
  const wifiNetworksList = document.getElementById('wifi-networks-list');
  const wifiSavedList = document.getElementById('wifi-saved-list');

  const passwordModal = document.getElementById('password-modal');
  const modalSsidGroup = document.getElementById('modal-ssid-group');
  const modalSsidText = document.getElementById('modal-ssid-text');
  const modalSsidName = document.getElementById('modal-ssid-name');
  const wifiSsidInput = document.getElementById('wifi-ssid-input');
  const wifiPasswordInput = document.getElementById('wifi-password-input');

  let isManualWifi = false;
  let chosenSsid = '';

  function triggerWifiScan() {
    btnScanWifi.disabled = true;
    btnScanWifi.textContent = 'Scanning...';
    ws.send({ type: 'wifi_scan' });
  }

  btnScanWifi.addEventListener('click', triggerWifiScan);
  document.getElementById('btn-refresh-saved').addEventListener('click', () => {
    ws.send({ type: 'wifi_saved_connections' });
  });

  wifiModeToggle.addEventListener('change', (e) => {
    const mode = e.target.checked ? 'ap' : 'sta';
    showToast(`Switching Wi-Fi to ${mode.toUpperCase()}...`, 'info');
    ws.send({ type: 'wifi_set_mode', mode });
  });

  document.getElementById('btn-manual-wifi').addEventListener('click', () => {
    isManualWifi = true;
    modalSsidGroup.classList.remove('hidden');
    modalSsidText.classList.add('hidden');
    wifiSsidInput.value = '';
    wifiPasswordInput.value = '';
    passwordModal.classList.remove('hidden');
    wifiSsidInput.focus();
  });

  document.getElementById('close-modal').addEventListener('click', () => passwordModal.classList.add('hidden'));
  document.getElementById('btn-cancel-connect').addEventListener('click', () => passwordModal.classList.add('hidden'));

  document.getElementById('btn-confirm-connect').addEventListener('click', () => {
    const ssid = isManualWifi ? wifiSsidInput.value.trim() : chosenSsid;
    if (!ssid) {
      showToast('SSID is required', 'error');
      return;
    }
    passwordModal.classList.add('hidden');
    showToast(`Connecting to ${ssid}...`, 'info');
    ws.send({ type: 'wifi_connect', ssid, password: wifiPasswordInput.value });
  });

  wifiPasswordInput.addEventListener('keydown', (e) => {
    if (e.key === 'Enter') document.getElementById('btn-confirm-connect').click();
  });

  // --- WebSocket Handlers ---
  ws.on('connect', () => {
    connDot.classList.add('online');
    ws.send({ type: 'wifi_saved_connections' });
    triggerWifiScan();
  });

  ws.on('disconnect', () => {
    connDot.classList.remove('online');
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
    batPill.textContent = `BAT: ${pct}%`;
    batPill.className = pct > 40 ? 'pill ok' : (pct > 20 ? 'pill warn' : 'pill bad');
  });

  ws.on('system_status', (d) => {
    const ip = d.ip || '--';
    ipPill.textContent = `IP: ${ip}`;
    document.getElementById('cfg-iface').textContent = `Interface: ${d.wifi_interface || 'wlan0'}`;
    document.getElementById('net-ip').textContent = ip;
    document.getElementById('net-signal').textContent = `${d.signal || 0}%`;
    document.getElementById('net-speed').textContent =
      `${(d.tx_speed || 0).toFixed(1)} / ${(d.rx_speed || 0).toFixed(1)} KB/s`;
    document.getElementById('net-sys').textContent =
      `${Math.round(d.cpu || 0)}% / ${Math.round(d.ram || 0)}%`;

    if (d.wifi_mode === 'ap') {
      wifiPill.className = 'pill warn';
      wifiPill.textContent = `AP: ${d.ssid || 'hbot_ap'}`;
      wifiModeToggle.checked = true;
      lblAp.classList.add('active');
      lblSta.classList.remove('active');
      wifiStaBanner.classList.add('hidden');
      wifiApBanner.classList.remove('hidden');
      document.getElementById('ap-ssid-val').textContent = d.ssid || 'hbot_ap';
      document.getElementById('ap-ip-val').textContent = ip;
    } else {
      const ssid = d.ssid || 'Disconnected';
      wifiPill.className = d.ssid ? 'pill ok' : 'pill';
      wifiPill.textContent = `STA: ${ssid}`;
      wifiModeToggle.checked = false;
      lblSta.classList.add('active');
      lblAp.classList.remove('active');
      wifiStaBanner.classList.remove('hidden');
      wifiApBanner.classList.add('hidden');
      document.getElementById('sta-ssid-val').textContent = ssid;
    }
  });

  ws.on('wifi_scan_results', (d) => {
    btnScanWifi.disabled = false;
    btnScanWifi.textContent = 'Scan';
    const nets = d.networks || [];
    wifiNetworksList.innerHTML = '';
    if (!nets.length) {
      wifiNetworksList.innerHTML = '<div class="placeholder">No Wi-Fi networks found.</div>';
      return;
    }
    nets.forEach((n) => {
      const secured = n.security && !n.security.includes('Open');
      const row = document.createElement('div');
      row.className = 'list-item';
      row.innerHTML = `
        <div>
          <strong>${n.ssid}</strong>
          <div class="meta">${secured ? n.security : 'Open'}</div>
        </div>
        <span class="signal-pill">${n.signal}%</span>
      `;
      row.addEventListener('click', () => {
        chosenSsid = n.ssid;
        if (secured) {
          isManualWifi = false;
          modalSsidGroup.classList.add('hidden');
          modalSsidText.classList.remove('hidden');
          modalSsidName.textContent = n.ssid;
          wifiPasswordInput.value = '';
          passwordModal.classList.remove('hidden');
          wifiPasswordInput.focus();
        } else {
          showToast(`Connecting to ${n.ssid}...`, 'info');
          ws.send({ type: 'wifi_connect', ssid: n.ssid });
        }
      });
      wifiNetworksList.appendChild(row);
    });
  });

  ws.on('wifi_saved_connections_list', (d) => {
    const conns = d.connections || [];
    wifiSavedList.innerHTML = '';
    if (!conns.length) {
      wifiSavedList.innerHTML = '<div class="placeholder">No saved networks.</div>';
      return;
    }
    conns.forEach((c) => {
      const row = document.createElement('div');
      row.className = 'list-item';
      row.innerHTML = `
        <strong>${c.name}</strong>
        <div class="item-actions">
          <button class="btn btn-sm btn-primary btn-conn">Connect</button>
          <button class="btn btn-sm btn-danger btn-del">Forget</button>
        </div>
      `;
      row.querySelector('.btn-conn').addEventListener('click', (e) => {
        e.stopPropagation();
        showToast(`Connecting to ${c.name}...`, 'info');
        ws.send({ type: 'wifi_connect_saved', uuid: c.uuid, name: c.name });
      });
      row.querySelector('.btn-del').addEventListener('click', (e) => {
        e.stopPropagation();
        if (confirm(`Forget network "${c.name}"?`)) {
          ws.send({ type: 'wifi_delete_saved', uuid: c.uuid, name: c.name });
        }
      });
      wifiSavedList.appendChild(row);
    });
  });

  ws.on('wifi_connect_response', (d) => showToast(d.message, d.success ? 'success' : 'error'));
  ws.on('wifi_delete_response', (d) => showToast(d.message, d.success ? 'success' : 'error'));
  ws.on('wifi_mode_response', (d) => {
    showToast(d.message, d.success ? 'success' : 'error');
    if (!d.success) wifiModeToggle.checked = !wifiModeToggle.checked;
  });

  ws.connect();
})();
