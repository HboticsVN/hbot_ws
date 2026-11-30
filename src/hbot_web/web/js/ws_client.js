// Offline-ready Native WebSocket client for hbot_web (C++ Boost.Beast backend).
// Handles automatic reconnect, channel subscriptions, JSON messages,
// binary /map (0x01) & /scan (0x02) frames, and real-time RTT tracking.

(function (global) {
  'use strict';

  const BIN_MAGIC_MAP = 0x01;
  const BIN_MAGIC_SCAN = 0x02;

  function showToast(message, type = 'info', durationMs = 3500) {
    let container = document.getElementById('toast-container');
    if (!container) {
      container = document.createElement('div');
      container.id = 'toast-container';
      container.className = 'toast-container';
      document.body.appendChild(container);
    }
    const toast = document.createElement('div');
    toast.className = `toast toast-${type}`;
    toast.textContent = message;
    container.appendChild(toast);
    setTimeout(() => {
      toast.style.opacity = '0';
      toast.style.transform = 'translateY(12px)';
      setTimeout(() => toast.remove(), 260);
    }, durationMs);
  }

  class HbotWsClient {
    constructor(channels = ['basic']) {
      this.channels = channels;
      this.ws = null;
      this.connected = false;
      this.closing = false;
      this.handlers = new Map();
      this.rttMs = null;
      this.reconnectTimer = null;
      this.pingTimer = null;
      this.lastPongTime = 0;
      this.deadmanTimeoutMs = 300;
      this.clientId = null;

      // Immediately close socket when navigating away (prevents mobile bfcache from
      // keeping old /diagnostics subscriptions alive on the Raspberry Pi!)
      window.addEventListener('pagehide', () => this.disconnect());
      window.addEventListener('beforeunload', () => this.disconnect());
      window.addEventListener('pageshow', (e) => {
        if (e.persisted) {
          this.closing = false;
          this.connect();
        }
      });
    }

    setChannels(channels) {
      this.channels = channels;
      if (this.connected) {
        this.send({ type: 'subscribe', channels: this.channels });
      }
    }

    disconnect() {
      this.closing = true;
      this.stopIdlePing();
      if (this.reconnectTimer) {
        clearTimeout(this.reconnectTimer);
        this.reconnectTimer = null;
      }
      if (this.ws) {
        try {
          this.ws.close(1000, 'page_leave');
        } catch {}
        this.ws = null;
      }
      this.connected = false;
    }

    on(event, fn) {
      if (!this.handlers.has(event)) {
        this.handlers.set(event, []);
      }
      this.handlers.get(event).push(fn);
      return this;
    }

    emitLocal(event, payload) {
      const list = this.handlers.get(event);
      if (!list) return;
      for (const fn of list) {
        try {
          fn(payload);
        } catch (err) {
          console.error('[HbotWsClient] handler error for', event, err);
        }
      }
    }

    connect() {
      if (this.ws && (this.ws.readyState === WebSocket.OPEN || this.ws.readyState === WebSocket.CONNECTING)) {
        return;
      }
      const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
      const url = `${proto}//${location.host}/ws`;
      const ws = new WebSocket(url);
      ws.binaryType = 'arraybuffer';
      this.ws = ws;

      ws.onopen = () => {
        this.connected = true;
        this.lastPongTime = performance.now();
        this.send({ type: 'subscribe', channels: this.channels });
        this.emitLocal('connect', {});
        this.startIdlePing();
      };

      ws.onclose = () => {
        const wasConnected = this.connected;
        this.connected = false;
        this.rttMs = null;
        this.stopIdlePing();
        if (wasConnected) {
          this.emitLocal('disconnect', {});
        }
        this.emitLocal('rtt', { rttMs: null, connected: false });
        if (!this.closing) {
          this.scheduleReconnect();
        }
      };

      ws.onerror = () => {
        // onclose will handle cleanup and reconnect
      };

      ws.onmessage = (ev) => {
        if (typeof ev.data === 'string') {
          this.handleText(ev.data);
        } else if (ev.data instanceof ArrayBuffer) {
          this.handleBinary(ev.data);
        }
      };
    }

    scheduleReconnect() {
      if (this.reconnectTimer) return;
      this.reconnectTimer = setTimeout(() => {
        this.reconnectTimer = null;
        this.connect();
      }, 1000);
    }

    startIdlePing() {
      this.stopIdlePing();
      this.pingTimer = setInterval(() => {
        if (this.connected) {
          this.send({ type: 'ping', t: Date.now() });
        }
      }, 1000);
    }

    stopIdlePing() {
      if (this.pingTimer) {
        clearInterval(this.pingTimer);
        this.pingTimer = null;
      }
    }

    send(obj) {
      if (!this.ws || this.ws.readyState !== WebSocket.OPEN) {
        return false;
      }
      this.ws.send(JSON.stringify(obj));
      return true;
    }

    handleText(raw) {
      let msg;
      try {
        msg = JSON.parse(raw);
      } catch {
        return;
      }
      if (!msg || !msg.type) return;

      if (msg.type === 'welcome') {
        this.clientId = msg.client_id;
        if (msg.deadman_timeout_ms) {
          this.deadmanTimeoutMs = msg.deadman_timeout_ms;
        }
      } else if (msg.type === 'pong') {
        this.lastPongTime = performance.now();
        if (typeof msg.t === 'number') {
          const rtt = Math.max(0, Date.now() - msg.t);
          this.rttMs = rtt;
          this.emitLocal('rtt', { rttMs: rtt, connected: true });
        }
      }

      this.emitLocal(msg.type, msg);
    }

    handleBinary(buf) {
      if (buf.byteLength < 4) return;
      const view = new DataView(buf);
      const magic = view.getUint8(0);

      if (magic === BIN_MAGIC_MAP && buf.byteLength >= 28) {
        const width = view.getUint32(4, true);
        const height = view.getUint32(8, true);
        const resolution = view.getFloat32(12, true);
        const originX = view.getFloat32(16, true);
        const originY = view.getFloat32(20, true);
        const originYaw = view.getFloat32(24, true);
        const expected = 28 + width * height;
        if (buf.byteLength < expected) return;
        const data = new Int8Array(buf, 28, width * height);
        this.emitLocal('map_binary', {
          info: {
            width,
            height,
            resolution,
            origin: { x: originX, y: originY, yaw: originYaw }
          },
          data
        });
      } else if (magic === BIN_MAGIC_SCAN && buf.byteLength >= 24) {
        const angleMin = view.getFloat32(4, true);
        const angleIncrement = view.getFloat32(8, true);
        const rangeMin = view.getFloat32(12, true);
        const rangeMax = view.getFloat32(16, true);
        const count = view.getUint32(20, true);
        const expected = 24 + count * 4;
        if (buf.byteLength < expected) return;
        const ranges = new Float32Array(buf, 24, count);
        this.emitLocal('scan_binary', {
          angle_min: angleMin,
          angle_increment: angleIncrement,
          range_min: rangeMin,
          range_max: rangeMax,
          ranges
        });
      }
    }
  }

  global.HbotWsClient = HbotWsClient;
  global.showToast = showToast;
})(window);
