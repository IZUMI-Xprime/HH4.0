/* Modular Hand Control Deck — frontend logic.
 * Pure browser JavaScript, no framework or external assets.
 * The backend WebSocket (/ws/dashboard) is the only command channel.
 */
(() => {
  "use strict";

  const $ = (sel, root = document) => root.querySelector(sel);
  const $$ = (sel, root = document) => Array.from(root.querySelectorAll(sel));
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
  const round = (v, n = 2) => Number(Number(v).toFixed(n));
  const fmt = (v, n = 1) => (Number.isFinite(Number(v)) ? Number(v).toFixed(n) : "—");
  const FINGER_LABELS = ["THUMB", "INDEX", "MIDDLE", "RING", "LITTLE"];
  const SAFE_NAME_RE = /^[A-Za-z0-9_-]{1,23}$/;
  const BUILTIN_NAMES = new Set(["open_hand", "closed_fist", "pointing", "peace", "thumbs_up", "pinch"]);
  const HEALTH_LABELS = {
    persistent_overload: "overload",
    unusual_idle_current: "unusual idle current",
    high_movement_current: "high move current",
    possible_disconnected_actuator: "possible disconnected actuator",
  };

  const state = {
    ws: null,
    wsConnected: false,
    wsRetry: 900,
    nextRequestId: 1,
    pending: new Map(),
    hello: null,
    config: null,
    telemetry: null,
    health: null,
    device: {
      connected: false,
      simulated: false,
      description: "connecting",
      mode: "simulate",
      serial_port: "COM5",
      baud: 115200,
      tcp_host: "192.168.4.50",
      tcp_port: 8765,
      error: "",
    },
    linkMode: "simulate",
    linkSwitching: false,
    serialPorts: [],
    poses: [],
    gestures: [],
    gestureSignature: "",
    estop: false,
    sim: false,
    cards: new Map(),
    calibrationRows: new Map(),
    calibrationVisible: false,
    cameraViewVisible: false,
    cameraPollTimer: null,
    cameraInFlight: false,
    activeDrawerTab: "camera",
    selectedGrip: "normal",
    lastBannerSignature: "",
    eventCount: 0,
    lastMode: null,
    fingerSelectMode: "auto",
    manualSelection: [true, true, true, true, true],
    ledRing: {
      count: 16,
      gpio: 23,
      enabled: true,
      pattern: "status",
      r: 0,
      g: 170,
      b: 255,
      brightness: 80,
    },
    ledNodes: [],
  };

  /* ---------------------------------------------------------------------
   * Toasts, event feed and banners
   * ------------------------------------------------------------------- */
  function toast(title, message, kind = "info", timeout = 4200) {
    const stack = $("#toast-stack");
    if (!stack) return;
    const node = document.createElement("div");
    node.className = `toast ${kind}`;
    const strong = document.createElement("strong");
    strong.textContent = title;
    const body = document.createElement("span");
    body.textContent = message;
    node.append(strong, body);
    stack.appendChild(node);
    while (stack.children.length > 4) stack.removeChild(stack.firstElementChild);
    window.setTimeout(() => {
      if (node.parentNode) node.parentNode.removeChild(node);
    }, timeout);
  }

  function addEventLine(text, level = "") {
    const feed = $("#event-feed");
    if (!feed) return;
    const line = document.createElement("div");
    line.className = `event-line ${level}`.trim();
    const time = document.createElement("span");
    time.className = "event-time";
    const now = new Date();
    time.textContent = now.toLocaleTimeString([], { hour12: false });
    const msg = document.createElement("span");
    msg.textContent = text;
    line.append(time, msg);
    feed.appendChild(line);
    state.eventCount += 1;
    while (feed.children.length > 60) feed.removeChild(feed.firstElementChild);
    feed.scrollTop = feed.scrollHeight;
  }

  function setBanner(html, kind) {
    const banners = $("#banners");
    if (!banners) return;
    banners.innerHTML = "";
    if (!html) return;
    const node = document.createElement("div");
    node.className = `banner ${kind}`;
    node.innerHTML = html;
    banners.appendChild(node);
  }

  function updateBanners() {
    const t = state.telemetry;
    const items = [];
    if (state.estop) {
      const reason = t && t.estop_reason ? ` (${escapeHtml(t.estop_reason)})` : "";
      items.push([`<strong>Emergency stop latched</strong> Motion is off and the controller is in SAFE mode${reason}. Clear the stop, pick a mode, then enable fingers.`, "danger"]);
    } else if (!state.wsConnected) {
      items.push(["<strong>Not connected</strong> Trying to reconnect. Commands cannot be sent.", "danger"]);
    } else if (state.device && state.device.connected === false) {
      const desc = state.device.description ? ` (${escapeHtml(state.device.description)})` : "";
      const err = state.device.error ? `: ${escapeHtml(state.device.error)}` : "";
      items.push([`<strong>Controller offline${desc}</strong> Check Serial COM port or Wi-Fi IP/port, or switch back to Simulate.${err}`, "danger"]);
    }
    if (t && t.camera_link_lost) {
      const behavior = t.camera_loss_behavior === "stop" ? "motion was stopped" : "holding the last commanded position";
      items.push([`<strong>Camera link lost</strong> No camera update within the watchdog window, so the hand is ${behavior}. Start <code>python vision/main.py --start-tracking</code> or switch modes.`, "warn"]);
    }
    const faultFingers = t && t.fingers ? t.fingers.filter((f) => f.fault && f.available !== false) : [];
    if (faultFingers.length) {
      const names = faultFingers.map((f) => `S${f.id} ${f.name}`).join(", ");
      items.push([`<strong>Overcurrent stop</strong> ${escapeHtml(names)} stopped. Other fingers still work.`, "warn"]);
    }
    const limitFingers = t && t.fingers ? t.fingers.filter((f) => f.available !== false && f.limit_triggered) : [];
    if (limitFingers.length) {
      const names = limitFingers.map((f) => {
        const dir = f.limit_direction > 0 ? " (+dir blocked)" : f.limit_direction < 0 ? " (-dir blocked)" : " (held LOW)";
        return `S${f.id} ${f.name}${dir}`;
      }).join(", ");
      items.push([`<strong>Limit switch triggered</strong> ${escapeHtml(names)}. Reverse away from the switch or release it to resume.`, "warn"]);
    }
    if (state.sim) {
      items.push(["<strong>SIMULATED: TRUE</strong> Positions, currents, and contact states come from software simulation, not physical hardware.", "sim"]);
    }
    const signature = items.map((i) => i.join("|")).join("||");
    if (signature === state.lastBannerSignature) return;
    state.lastBannerSignature = signature;
    if (items.length === 1) {
      setBanner(items[0][0], items[0][1]);
    } else if (items.length > 1) {
      const banners = $("#banners");
      banners.innerHTML = "";
      for (const [html, kind] of items) {
        const node = document.createElement("div");
        node.className = `banner ${kind}`;
        node.innerHTML = html;
        banners.appendChild(node);
      }
    } else {
      setBanner("", "");
    }
  }

  function escapeHtml(value) {
    return String(value == null ? "" : value).replace(/[&<>"']/g, (c) => ({
      "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;",
    }[c]));
  }

  /* ---------------------------------------------------------------------
   * WebSocket command channel
   * ------------------------------------------------------------------- */
  function connect() {
    const proto = window.location.protocol === "https:" ? "wss" : "ws";
    const ws = new WebSocket(`${proto}://${window.location.host}/ws/dashboard`);
    state.ws = ws;
    ws.onopen = () => {
      state.wsConnected = true;
      state.wsRetry = 900;
      updateLinkChips();
      addEventLine("dashboard connected to backend", "ok");
    };
    ws.onmessage = (event) => {
      let frame;
      try {
        frame = JSON.parse(event.data);
      } catch (_err) {
        return;
      }
      handleFrame(frame);
    };
    ws.onclose = () => {
      if (state.ws !== ws) return;
      state.wsConnected = false;
      updateLinkChips();
      failAllPending("LINK_DOWN", "dashboard WebSocket closed");
      updateBanners();
      window.setTimeout(connect, state.wsRetry);
      state.wsRetry = Math.min(5000, Math.round(state.wsRetry * 1.5));
    };
    ws.onerror = () => {
      // onclose handles reconnect; avoid duplicate log spam here.
    };
  }

  function updateLinkChips() {
    const chip = $("#chip-ws");
    if (!chip) return;
    chip.className = `chip ${state.wsConnected ? "ok" : "danger"}`;
    chip.querySelector("span").textContent = state.wsConnected ? "Link up" : "Link down";
  }

  function failAllPending(code, message) {
    for (const [id, item] of state.pending) {
      window.clearTimeout(item.timer);
      item.resolve({ type: "error", id: null, ok: false, code, message });
      state.pending.delete(id);
    }
  }

  function sendCommand(message, opts = {}) {
    const { silent = false, timeoutMs = 2500 } = opts;
    return new Promise((resolve) => {
      if (!state.ws || state.ws.readyState !== WebSocket.OPEN) {
        const err = { type: "error", id: null, ok: false, command: message.command, code: "LINK_DOWN", message: "dashboard backend is not connected" };
        if (!silent) showCommandError(err);
        resolve(err);
        return;
      }
      const requestId = state.nextRequestId++;
      const timer = window.setTimeout(() => {
        if (!state.pending.has(requestId)) return;
        state.pending.delete(requestId);
        const err = { type: "error", id: null, ok: false, command: message.command, code: "TIMEOUT", message: "no response from backend" };
        if (!silent) showCommandError(err);
        resolve(err);
      }, timeoutMs);
      state.pending.set(requestId, {
        resolve: (response) => {
          window.clearTimeout(timer);
          if (!silent && response && response.type === "error") showCommandError(response);
          resolve(response);
        },
        silent,
        timer,
      });
      try {
        state.ws.send(JSON.stringify({ type: "command", request_id: requestId, message }));
      } catch (err) {
        window.clearTimeout(timer);
        state.pending.delete(requestId);
        const failure = { type: "error", id: null, ok: false, command: message.command, code: "SEND_FAILED", message: String(err) };
        if (!silent) showCommandError(failure);
        resolve(failure);
      }
    });
  }

  function showCommandError(response) {
    const text = `${response.command || "command"} failed: ${response.code || "ERROR"} (${response.message || "no detail"})`;
    toast("Command rejected", text, "error");
    addEventLine(text, "err");
  }

  function handleFrame(frame) {
    if (!frame || typeof frame !== "object") return;
    switch (frame.type) {
      case "hello":
        handleHello(frame.data || {});
        break;
      case "telemetry":
        handleTelemetry(frame);
        break;
      case "device_status": {
        const prevMode = state.device ? state.device.mode : null;
        const nextDevice = frame.data || state.device;
        state.device = nextDevice;
        state.sim = Boolean(nextDevice && nextDevice.simulated);
        if (prevMode !== nextDevice.mode) {
          state.linkMode = nextDevice.mode || "simulate";
          if (!state.sim) state.telemetry = null;
        }
        const footer = $("#footer-fw");
        if (footer) footer.textContent = state.sim ? "1.0.0-sim" : "1.0.0";
        updateTopChips();
        updateBanners();
        renderConnectionControls(prevMode !== nextDevice.mode);
        break;
      }
      case "event":
        handleEvent(frame.data || {});
        break;
      case "response": {
        const item = state.pending.get(frame.request_id);
        if (item) {
          state.pending.delete(frame.request_id);
          item.resolve(frame.response || { type: "error", ok: false, code: "EMPTY", message: "empty response" });
        }
        break;
      }
      case "pong":
        break;
      default:
        break;
    }
  }

  function handleHello(data) {
    state.hello = data;
    state.config = data.config || null;
    state.poses = Array.isArray(data.poses) ? data.poses : [];
    state.device = data.device || state.device;
    state.sim = Boolean(state.device && state.device.simulated);
    state.linkMode = (state.device && state.device.mode) || "simulate";
    renderConnectionControls(true);
    refreshSerialPorts(true);
    if (data.log_path) {
      const logEl = $("#summary-log");
      if (logEl) {
        logEl.textContent = data.log_path.split(/[\\/]/).pop();
        logEl.title = data.log_path;
      }
    }
    const fw = state.device.simulated ? "SIM" : "v1.0.0";
    const footer = $("#footer-fw");
    if (footer) footer.textContent = state.device.simulated ? "1.0.0-sim" : "1.0.0";
    renderPoseList();
    buildCalibrationRows();
    refreshGestures();
    updateTopChips();
    updateBanners();
    if (state.device.simulated) {
      addEventLine("connected to SIMULATED controller (no hardware)", "warn");
    } else {
      addEventLine(`controller link: ${state.device.description || state.device.mode}`, "ok");
    }
  }

  function handleEvent(event) {
    const name = event.event || "event";
    const finger = event.finger ? `S${event.finger} ` : "";
    const message = event.message || "";
    const text = `${finger}${name}: ${message}`.trim();
    let level = "";
    if (["estop", "finger_fault"].includes(name)) level = "err";
    else if (["finger_warning", "camera_link_lost", "contact_on", "limit_triggered", "collision_avoidance"].includes(name)) level = "warn";
    else if (["camera_link_restored", "estop_cleared", "gesture_finished", "contact_off", "mode_change", "limit_cleared", "finger_presence"].includes(name)) level = "ok";
    addEventLine(text, level);
    if (name === "finger_fault") toast("FINGER FAULT", text, "error", 5500);
    if (name === "limit_triggered") toast("LIMIT SWITCH", text, "warn", 4500);
    if (name === "limit_cleared") toast("LIMIT CLEARED", text, "ok", 2500);
    if (name === "finger_presence") toast("FINGER DETECTION", message, "info", 2800);
    if (name === "camera_link_lost") toast("CAMERA LINK LOST", message, "warn", 5000);
    if (name === "camera_link_restored") toast("CAMERA LINK RESTORED", message, "ok");
    if (name === "estop") toast("EMERGENCY STOP", text, "error", 5500);
    if (name === "gesture_finished") toast("GESTURE COMPLETE", message, "ok", 2500);
  }

  async function ensureMode(mode, source = "manual") {
    if (state.telemetry && state.telemetry.mode === mode) return true;
    const res = await sendCommand({ command: "SET_MODE", mode, source });
    return Boolean(res && res.ok);
  }

  async function ensureMotionMode() {
    const mode = state.telemetry ? state.telemetry.mode : null;
    if (mode === "MANUAL" || mode === "CALIBRATION") return true;
    return ensureMode("MANUAL");
  }

  async function ensureEnableMode() {
    const mode = state.telemetry ? state.telemetry.mode : null;
    if (mode && mode !== "SAFE") return true;
    return ensureMode("MANUAL");
  }

  /* ---------------------------------------------------------------------
   * Top-level UI
   * ------------------------------------------------------------------- */
  function updateTopChips() {
    const t = state.telemetry;
    const deviceChip = $("#chip-device");
    const modeChip = $("#chip-mode");
    const fwChip = $("#chip-fw");
    const mode = t ? t.mode : "—";
    if (deviceChip) {
      if (!state.wsConnected) {
        deviceChip.className = "chip danger";
        deviceChip.querySelector("span").textContent = "Backend offline";
      } else if (state.device && state.device.connected === false) {
        deviceChip.className = "chip danger";
        deviceChip.querySelector("span").textContent = "Controller offline";
      } else if (state.sim) {
        deviceChip.className = "chip sim";
        deviceChip.querySelector("span").textContent = "Simulated";
      } else {
        deviceChip.className = "chip ok";
        deviceChip.querySelector("span").textContent = "Hardware link";
      }
    }
    if (modeChip) {
      let cls = "chip ok";
      if (mode === "SAFE" || !t) cls = "chip warn";
      if (t && t.estop) cls = "chip danger";
      modeChip.className = cls;
      modeChip.querySelector("span").textContent = `Mode ${mode}`;
    }
    if (fwChip) {
      const simulated = Boolean(t && t.simulated) || state.sim;
      fwChip.className = "chip chip-muted";
      fwChip.querySelector("span").textContent = simulated ? "Simulated data" : `FW ${t ? t.firmware : "—"}`;
    }
    const watermark = $("#sim-watermark");
    if (watermark) watermark.classList.toggle("hidden", !(state.sim || (t && t.simulated)));
  }

  function updateGlobalUI() {
    const t = state.telemetry || {};
    const fingers = Array.isArray(t.fingers) ? t.fingers : [];
    state.estop = Boolean(t.estop);
    state.sim = Boolean(t.simulated) || Boolean(state.device && state.device.simulated);
    updateTopChips();

    const mode = t.mode || "SAFE";
    if (state.lastMode !== mode) {
      state.lastMode = mode;
      $$("#mode-selector button").forEach((btn) => btn.classList.toggle("active", btn.dataset.mode === mode));
      if (mode === "CAMERA") {
        setDrawerTab("camera");
      } else if (mode === "CALIBRATION") {
        setDrawerTab("calibration");
      } else if (mode === "GESTURE") {
        setDrawerTab("gestures");
      }
      syncCameraViewVisibility();
    } else {
      syncCameraViewVisibility();
    }

    const estopBtn = $("#btn-estop");
    if (estopBtn) estopBtn.classList.toggle("latched", state.estop);
    const clearBtn = $("#btn-clear-estop");
    if (clearBtn) clearBtn.disabled = !state.estop;

    const activeGrip = fingers.length && fingers[0].grip_profile ? String(fingers[0].grip_profile) : state.selectedGrip;
    state.selectedGrip = activeGrip;
    $$("#grip-segmented button").forEach((btn) => btn.classList.toggle("active", btn.dataset.grip === state.selectedGrip));

    const selectMode = t.finger_select_mode === "manual" ? "manual" : "auto";
    state.fingerSelectMode = selectMode;
    $$("#finger-mode-segmented button").forEach((btn) => btn.classList.toggle("active", btn.dataset.fingerMode === selectMode));
    const rescanBtn = $("#btn-rescan-fingers");
    if (rescanBtn) rescanBtn.classList.toggle("hidden", selectMode !== "auto");
    const togglesBar = $("#manual-finger-toggles");
    if (togglesBar) togglesBar.classList.toggle("hidden", selectMode !== "manual");
    $$("#manual-finger-toggles button").forEach((btn) => {
      const idx = Number(btn.dataset.fingerSlot) - 1;
      const f = fingers[idx];
      const selected = f ? (typeof f.selected === "boolean" ? f.selected : f.available !== false) : state.manualSelection[idx];
      const swLow = Boolean(f && f.limit_switch);
      state.manualSelection[idx] = Boolean(selected);
      btn.classList.toggle("active", Boolean(selected));
      btn.classList.toggle("has-switch", swLow);
    });

    const availableFingers = fingers.filter((f) => f.available !== false);
    const attachedTotal = fingers.length ? availableFingers.length : 0;
    const enabled = availableFingers.filter((f) => f.enabled && !f.relaxed).length;
    const contacts = availableFingers.filter((f) => f.contact_detected).length;
    const faults = availableFingers.filter((f) => f.fault).length;
    const grid = $("#finger-grid");
    const emptyNotice = $("#empty-fingers-notice");
    if (grid) {
      grid.style.setProperty("--visible-fingers", String(Math.max(1, attachedTotal || 5)));
      grid.classList.toggle("hidden", fingers.length > 0 && attachedTotal === 0);
    }
    if (emptyNotice) {
      emptyNotice.classList.toggle("hidden", !(fingers.length > 0 && attachedTotal === 0));
    }
    const summaryEnabled = $("#summary-enabled");
    const summaryContact = $("#summary-contact");
    const summaryFaults = $("#summary-faults");
    if (summaryEnabled) {
      summaryEnabled.textContent = `${enabled} / ${fingers.length ? attachedTotal : 0}`;
      summaryEnabled.className = `summary-value ${attachedTotal > 0 && enabled === attachedTotal ? "good" : enabled > 0 ? "warn" : ""}`;
    }
    if (summaryContact) {
      summaryContact.textContent = String(contacts);
      summaryContact.className = `summary-value ${contacts > 0 ? "warn" : ""}`;
    }
    if (summaryFaults) {
      summaryFaults.textContent = String(faults);
      summaryFaults.className = `summary-value ${faults > 0 ? "bad" : "good"}`;
    }

    const gestureState = $("#gesture-state");
    if (gestureState) {
      if (t.gesture_playing) {
        gestureState.textContent = `playing ${t.active_gesture || ""}`.trim();
        gestureState.classList.add("live");
      } else {
        gestureState.textContent = t.active_gesture ? `last ${t.active_gesture}` : "idle";
        gestureState.classList.remove("live");
      }
    }
    $$("#gesture-list .gesture-btn").forEach((btn) => {
      btn.classList.toggle("active", Boolean(t.gesture_playing && t.active_gesture === btn.dataset.gesture));
    });

    if (t.led_ring && typeof t.led_ring === "object") {
      state.ledRing = { ...state.ledRing, ...t.led_ring };
      renderLedRingUI(state.ledRing);
    }

    const colBtn = $("#btn-collision-toggle");
    if (colBtn) {
      const colOn = Boolean(t.collision_avoidance_enabled);
      colBtn.textContent = colOn ? "ON" : "OFF";
      colBtn.classList.toggle("btn-primary", colOn);
      colBtn.disabled = !state.sim;
      colBtn.title = state.sim
        ? "Toggle optional finger collision avoidance (simulator)"
        : "Collision guard is simulator-only (optional)";
    }

    const safeSelect = $("#select-safe-behavior");
    if (safeSelect && document.activeElement !== safeSelect) {
      safeSelect.value = t.camera_loss_behavior === "stop" ? "stop" : "hold";
    }
    updateBanners();
  }

  /* ---------------------------------------------------------------------
   * Finger cards
   * ------------------------------------------------------------------- */
  const CARD_TEMPLATE = `
    <div class="fc-head">
      <div class="fc-index" data-role="index">S1</div>
      <div class="fc-title">
        <div class="fc-name" data-role="name">—</div>
        <div class="fc-sub">
          <span class="badge" data-role="state">OFFLINE</span>
          <span class="badge" data-role="cal">UNCAL</span>
          <span class="badge sim" data-role="sim">SIM</span>
        </div>
      </div>
      <label class="switch" title="Enable or disable this finger">
        <input type="checkbox" data-role="enable" aria-label="Enable finger">
        <span class="track"></span>
      </label>
    </div>
    <div class="fc-body">
      <div class="fc-row-telemetry">
        <div class="fc-tel-left">
          <div class="pos-readout">
            <div class="pos-box target"><span class="k">CMD</span><span class="v" data-role="target">—</span></div>
            <div class="pos-box ref"><span class="k">EST</span><span class="v" data-role="ref">—</span></div>
            <div class="pos-box"><span class="k">LIM</span><span class="v limits-val" data-role="limits">—</span></div>
          </div>
          <div class="current-inline">
            <span class="current-main" data-role="current">0.000<small>A</small></span>
            <span class="current-side">lim <b data-role="limit-a">—</b> · pk <b data-role="peak">—</b> · b <b data-role="base">—</b> · Δ <b data-role="dev">—</b> · <b data-role="load-pct">0%</b></span>
            <span class="hidden"><span data-role="load-fill"></span><span data-role="slider-limits"></span><span data-role="speed-limit"></span><span data-role="health"></span><span data-role="profile"></span><span data-role="gripmode"></span></span>
          </div>
        </div>
        <canvas class="spark" data-role="canvas"></canvas>
      </div>

      <div class="fc-row-move">
        <input class="pos-slider" data-role="slider" type="range" min="140" max="180" step="0.5" value="180" aria-label="Position target">
        <input class="num-input" data-role="num" type="number" step="0.5" inputmode="decimal" aria-label="Numeric target angle">
        <button class="btn btn-primary" data-role="set" type="button">Set</button>
      </div>

      <div class="btn-row btn-row-card">
        <button class="btn btn-open" data-role="open" type="button" title="Move to calibrated OPEN angle">Open</button>
        <button class="btn btn-close" data-role="close" type="button" title="Move to calibrated CLOSED angle">Close</button>
        <button class="btn" data-role="stop" type="button" title="Stop motion">Stop</button>
        <button class="btn" data-role="relax" type="button" title="Relax PWM output">Relax</button>
      </div>

      <div class="fc-row-jog">
        <div class="jog-inline">
          <button class="btn jog-btn" data-role="jog-minus" type="button" title="Hold to jog CCW">−</button>
          <span class="jog-inc-label" data-role="inc-label">1°</span>
          <button class="btn jog-btn" data-role="jog-plus" type="button" title="Hold to jog CW">+</button>
          <select data-role="jog-inc" title="Jog step (deg)" aria-label="Jog increment">
            <option value="0.5">0.5°</option>
            <option value="1" selected>1°</option>
            <option value="2">2°</option>
            <option value="5">5°</option>
            <option value="10">10°</option>
          </select>
          <select data-role="jog-speed" title="Jog speed (deg/s)" aria-label="Jog speed">
            <option value="20">20°/s</option>
            <option value="40">40°/s</option>
            <option value="60" selected>60°/s</option>
            <option value="80">80°/s</option>
            <option value="100">100°/s</option>
            <option value="120">120°/s</option>
          </select>
        </div>
      </div>

      <div class="contact-row">
        <span class="contact-pill" data-role="contact"><i class="led"></i>CNT</span>
        <span class="contact-pill limit" data-role="limit-pill"><i class="led"></i>SW</span>
        <span class="contact-pill fault" data-role="fault-pill"><i class="led"></i>FLT</span>
        <span class="contact-pill" data-role="warn-pill"><i class="led"></i>WRN</span>
        <span class="contact-pill cal" data-role="cal-pill"><i class="led"></i>CAL</span>
      </div>
    </div>
    <div class="fc-error" data-role="error"></div>
    <div class="fc-foot"></div>
  `;

  function buildFingerCards(fingers) {
    const grid = $("#finger-grid");
    if (!grid) return;
    grid.innerHTML = "";
    state.cards.clear();
    for (const f of fingers) {
      const id = Number(f.id);
      const card = document.createElement("article");
      card.className = "finger-card disabled";
      card.dataset.finger = String(id);
      card.innerHTML = CARD_TEMPLATE;
      grid.appendChild(card);
      const refs = {};
      $$("[data-role]", card).forEach((el) => { refs[el.dataset.role] = el; });
      const ctx = refs.canvas.getContext("2d");
      const cs = {
        id,
        el: card,
        refs,
        ctx,
        dragging: false,
        pendingPosition: null,
        positionTimer: null,
        jogDelay: null,
        jogInterval: null,
        graph: [],
        config: { min: Number(f.min_angle ?? 0), max: Number(f.max_angle ?? 180), open: Number(f.open_angle ?? 150), closed: Number(f.closed_angle ?? 35) },
        last: f,
      };
      state.cards.set(id, cs);
      bindFingerCard(cs);
      drawFingerGraph(cs);
    }
  }

  function bindFingerCard(cs) {
    const { id, refs } = cs;

    refs.enable.addEventListener("change", async () => {
      if (refs.enable.checked) {
        if (!(await ensureEnableMode())) {
          refs.enable.checked = false;
          return;
        }
        await sendCommand({ command: "ENABLE", finger: id, source: "manual" });
      } else {
        await sendCommand({ command: "DISABLE", finger: id, source: "manual" });
      }
    });

    refs.slider.addEventListener("pointerdown", () => { cs.dragging = true; });
    refs.slider.addEventListener("input", () => {
      const value = Number(refs.slider.value);
      refs.target.innerHTML = `${fmt(value, 1)}<small>°</small>`;
      refs.num.value = value.toFixed(1);
      queuePosition(cs, value);
    });
    const endDrag = () => { cs.dragging = false; };
    refs.slider.addEventListener("pointerup", endDrag);
    refs.slider.addEventListener("pointercancel", endDrag);
    refs.slider.addEventListener("change", () => {
      endDrag();
      queuePosition(cs, Number(refs.slider.value));
    });

    refs.set.addEventListener("click", () => applyNumericTarget(cs));
    refs.num.addEventListener("keydown", (ev) => {
      if (ev.key === "Enter") {
        ev.preventDefault();
        applyNumericTarget(cs);
      }
    });

    refs.open.addEventListener("click", async () => {
      if (!(await ensureMotionMode())) return;
      await sendCommand({ command: "OPEN", finger: id, source: "manual" });
    });
    refs.close.addEventListener("click", async () => {
      if (!(await ensureMotionMode())) return;
      await sendCommand({ command: "CLOSE", finger: id, source: "manual" });
    });
    refs.stop.addEventListener("click", () => {
      sendCommand({ command: "STOP", finger: id, source: "manual" });
    });
    refs.relax.addEventListener("click", () => {
      sendCommand({ command: "RELAX", finger: id, source: "manual" });
    });

    refs["jog-inc"].addEventListener("change", () => {
      refs["inc-label"].textContent = `${refs["jog-inc"].value}°`;
    });
    refs["jog-speed"].addEventListener("change", async () => {
      if (!(await ensureMotionMode())) return;
      const speed = Number(refs["jog-speed"].value);
      const res = await sendCommand({ command: "SET_SPEED", finger: id, speed, source: "manual" });
      if (res && res.ok) {
        addEventLine(`S${id} speed limit -> ${speed}°/s`, "ok");
      }
    });

    bindHoldButton(refs["jog-minus"], -1, cs);
    bindHoldButton(refs["jog-plus"], 1, cs);
  }

  function bindHoldButton(button, direction, cs) {
    const { id, refs } = cs;
    const stop = () => {
      if (cs.jogDelay) { window.clearTimeout(cs.jogDelay); cs.jogDelay = null; }
      if (cs.jogInterval) { window.clearInterval(cs.jogInterval); cs.jogInterval = null; }
      button.classList.remove("held");
    };
    const sendJog = async (first) => {
      if (!(await ensureMotionMode())) return;
      const inc = Number(refs["jog-inc"].value) || 1;
      // Ensure the selected jog speed is applied before the first step.
      if (first) {
        const speed = Number(refs["jog-speed"].value);
        if (Number.isFinite(speed)) {
          await sendCommand({ command: "SET_SPEED", finger: id, speed, source: "manual" }, { silent: true });
        }
      }
      await sendCommand({ command: "JOG", finger: id, delta: direction * inc, source: "manual" }, { silent: !first });
    };
    button.addEventListener("pointerdown", (ev) => {
      ev.preventDefault();
      try { button.setPointerCapture(ev.pointerId); } catch (_err) { /* ignore */ }
      stop();
      button.classList.add("held");
      sendJog(true);
      cs.jogDelay = window.setTimeout(() => {
        cs.jogInterval = window.setInterval(() => sendJog(false), 130);
      }, 360);
    });
    button.addEventListener("pointerup", stop);
    button.addEventListener("pointercancel", stop);
    button.addEventListener("lostpointercapture", stop);
  }

  async function applyNumericTarget(cs) {
    const { id, refs } = cs;
    const value = Number(refs.num.value);
    if (!Number.isFinite(value)) {
      toast("INVALID ANGLE", "Enter a finite angle in degrees.", "error");
      return;
    }
    const min = Number(refs.slider.min);
    const max = Number(refs.slider.max);
    if (value < min || value > max) {
      toast("OUT OF RANGE", `S${id} accepts ${min.toFixed(1)}° to ${max.toFixed(1)}°.`, "error");
      return;
    }
    if (!(await ensureMotionMode())) return;
    await sendCommand({ command: "SET_POSITION", finger: id, position: value, source: "manual" });
  }

  function queuePosition(cs, value) {
    cs.pendingPosition = value;
    if (cs.positionTimer) return;
    cs.positionTimer = window.setTimeout(async () => {
      cs.positionTimer = null;
      const target = cs.pendingPosition;
      cs.pendingPosition = null;
      if (target == null) return;
      if (!(await ensureMotionMode())) return;
      await sendCommand({ command: "SET_POSITION", finger: cs.id, position: round(target, 2), source: "manual" });
    }, 70);
  }

  function handleTelemetry(envelope) {
    const t = envelope.data;
    if (!t || !Array.isArray(t.fingers)) return;
    const firstTelemetry = !state.telemetry;
    state.telemetry = t;
    state.health = envelope.health || null;
    state.estop = Boolean(t.estop);
    state.sim = Boolean(t.simulated) || Boolean(state.device && state.device.simulated);
    if (firstTelemetry) {
      buildFingerCards(t.fingers);
      buildCalibrationRows();
    }
    updateGlobalUI();

    const healthById = new Map();
    if (state.health && Array.isArray(state.health.fingers)) {
      for (const h of state.health.fingers) healthById.set(Number(h.id), h);
    }
    for (const f of t.fingers) {
      const cs = state.cards.get(Number(f.id));
      if (cs) updateFingerCard(cs, f, t, healthById.get(Number(f.id)));
    }
    updateCalibrationRows(t);
  }

  function updateFingerCard(cs, f, t, health) {
    const { refs, el } = cs;
    cs.last = f;
    const available = f.available !== false;
    el.classList.toggle("hidden", !available);
    if (!available) return;
    const min = Number(f.min_angle ?? cs.config.min);
    const max = Number(f.max_angle ?? cs.config.max);
    cs.config = { min, max, open: Number(f.open_angle ?? cs.config.open), closed: Number(f.closed_angle ?? cs.config.closed) };

    const controllable = Boolean(f.enabled) && !f.relaxed && !f.fault;
    el.classList.toggle("disabled", !f.enabled || f.relaxed);
    el.classList.toggle("enabled", Boolean(f.enabled) && !f.relaxed && !f.fault);
    el.classList.toggle("fault", Boolean(f.fault));
    el.classList.toggle("contact", Boolean(f.contact_detected) && !f.fault);

    refs.index.textContent = `S${f.id}`;
    refs.name.textContent = f.name || FINGER_LABELS[cs.id - 1] || `Finger ${cs.id}`;

    let stateText = "Holding";
    let stateClass = "badge";
    if (!f.available) { stateText = "Unavailable"; stateClass = "badge bad"; }
    else if (f.fault) { stateText = "Fault"; stateClass = "badge bad"; }
    else if (f.relaxed) { stateText = "Relaxed"; stateClass = "badge"; }
    else if (!f.enabled) { stateText = "Disabled"; stateClass = "badge"; }
    else if (f.collision_avoided) { stateText = "Avoiding"; stateClass = "badge info"; }
    else if (f.moving) { stateText = "Moving"; stateClass = "badge info"; }
    else { stateText = "Ready"; stateClass = "badge ok"; }
    refs.state.textContent = stateText;
    refs.state.className = stateClass;

    refs.cal.textContent = f.calibrated ? "Calibrated" : "Uncalibrated";
    refs.cal.className = `badge ${f.calibrated ? "ok" : "warn"}`;
    refs.sim.classList.toggle("hidden", !t.simulated);

    refs.enable.checked = Boolean(f.enabled) && !f.relaxed;
    refs.enable.disabled = !f.available;

    // Position: never present commanded/ref as measured feedback.
    const target = Number(f.target_position ?? f.commanded_position ?? 0);
    const commanded = Number(f.commanded_position ?? target);
    refs.target.innerHTML = `${fmt(target, 1)}<small>°</small>`;
    refs.ref.innerHTML = `${fmt(commanded, 1)}<small>°</small>`;
    const calRange = t.mode === "CALIBRATION";
    const ctrlMin = calRange ? 0 : min;
    const ctrlMax = calRange ? 180 : max;
    refs.limits.textContent = `${fmt(min, 0)}–${fmt(max, 0)}°`;
    refs["slider-limits"].textContent = `${fmt(ctrlMin, 1)} … ${fmt(ctrlMax, 1)}°`;

    refs.slider.min = String(ctrlMin);
    refs.slider.max = String(ctrlMax);
    refs.num.min = String(ctrlMin);
    refs.num.max = String(ctrlMax);
    if (!cs.dragging) {
      const shown = clamp(target, ctrlMin, ctrlMax);
      refs.slider.value = String(shown);
      if (document.activeElement !== refs.num) refs.num.value = shown.toFixed(1);
    }

    const locked = !controllable || t.estop;
    for (const key of ["slider", "num", "set", "open", "close", "jog-minus", "jog-plus", "jog-speed", "jog-inc"]) {
      if (refs[key]) refs[key].disabled = locked;
    }
    refs.stop.disabled = !f.available;
    refs.relax.disabled = !f.available;

    // Current / load / indicators.
    const current = Number(f.current || 0);
    const warn = Boolean(f.overcurrent_warning);
    const fault = Boolean(f.fault);
    refs.current.innerHTML = `${fmt(current, 3)}<small>A</small>`;
    refs.current.className = `current-main ${fault ? "fault" : warn ? "warn" : ""}`;
    if (refs["limit-a"]) refs["limit-a"].textContent = fmt(f.max_current, 2);
    refs.peak.textContent = fmt(f.peak_current, 3);
    refs.base.textContent = fmt(f.baseline_current, 3);
    refs.dev.textContent = `${Number(f.current_deviation || 0) >= 0 ? "+" : ""}${fmt(f.current_deviation, 3)}`;
    const load = clamp(Number(f.load_level || 0), 0, 1);
    refs["load-fill"].style.width = `${Math.round(load * 100)}%`;
    refs["load-pct"].textContent = `${Math.round(load * 100)}%`;

    refs.contact.classList.toggle("on", Boolean(f.contact_detected));
    const swLow = Boolean(f.limit_switch);
    const limitTripped = Boolean(f.limit_triggered);
    const limitDir = Number(f.limit_direction || 0);
    el.classList.toggle("is-limit", limitTripped);
    const limitPill = refs["limit-pill"];
    if (limitPill) {
      limitPill.classList.toggle("home", swLow && !limitTripped);
      limitPill.classList.toggle("trip", limitTripped);
      let lbl = "SW HIGH";
      if (limitTripped) {
        lbl = limitDir > 0 ? "LIM +" : limitDir < 0 ? "LIM -" : "LIM HOLD";
      } else if (swLow) {
        lbl = "HOME LOW";
      }
      limitPill.innerHTML = `<i class="led"></i>${lbl}`;
    }
    refs["fault-pill"].classList.toggle("on", fault);
    refs["warn-pill"].classList.toggle("on", warn);
    refs["cal-pill"].classList.toggle("on", Boolean(f.calibrated));

    refs["speed-limit"].textContent = fmt(f.speed_limit, 0);
    refs.profile.textContent = String(f.motion_profile || "—").toUpperCase();
    refs.gripmode.textContent = `${f.grip_profile || "normal"} grip`;

    // Health chips.
    refs.health.innerHTML = "";
    const flags = health && Array.isArray(health.flags) ? health.flags : [];
    if (flags.length) {
      for (const flag of flags) {
        const chip = document.createElement("span");
        chip.className = "health-chip";
        chip.textContent = HEALTH_LABELS[flag] || flag;
        chip.title = "Advisory diagnostic derived from telemetry; verify on hardware.";
        refs.health.appendChild(chip);
      }
    } else {
      const chip = document.createElement("span");
      chip.className = "health-chip ok";
      chip.textContent = "monitor nominal";
      refs.health.appendChild(chip);
    }

    if (f.fault) {
      refs.error.textContent = `OVERCURRENT FAULT on S${f.id}. Motion stopped and output held. Reset faults after the load is removed, then enable again.`;
      refs.error.classList.add("show");
    } else if (!f.available) {
      refs.error.textContent = "Finger configuration is invalid or the actuator is marked unavailable. Other fingers continue to work.";
      refs.error.classList.add("show");
    } else {
      refs.error.classList.remove("show");
    }

    // Append to rolling graph history.
    cs.graph.push({
      current,
      baseline: Number(f.baseline_current || 0),
      target,
      commanded,
      contact: Boolean(f.contact_detected),
      warn,
      fault,
    });
    while (cs.graph.length > 150) cs.graph.shift();
    drawFingerGraph(cs);
  }

  function drawFingerGraph(cs) {
    const { refs, ctx, graph, config } = cs;
    const canvas = refs.canvas;
    const cssWidth = canvas.clientWidth || 280;
    const cssHeight = canvas.clientHeight || 48;
    const dpr = window.devicePixelRatio || 1;
    const pxW = Math.round(cssWidth * dpr);
    const pxH = Math.round(cssHeight * dpr);
    if (canvas.width !== pxW || canvas.height !== pxH) {
      canvas.width = pxW;
      canvas.height = pxH;
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, cssWidth, cssHeight);

    // Grid
    ctx.strokeStyle = "#e5e7eb";
    ctx.lineWidth = 1;
    for (let i = 1; i < 4; i++) {
      const y = Math.round((cssHeight * i) / 4) + 0.5;
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(cssWidth, y);
      ctx.stroke();
    }
    for (let i = 1; i < 5; i++) {
      const x = Math.round((cssWidth * i) / 5) + 0.5;
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, cssHeight);
      ctx.stroke();
    }

    if (graph.length < 2) {
      ctx.fillStyle = "#6b7280";
      ctx.font = "10px ui-monospace, Consolas, monospace";
      ctx.fillText("collecting samples…", 8, cssHeight / 2 + 4);
      return;
    }

    const ocLimit = cs.last && Number(cs.last.max_current) > 0 ? Number(cs.last.max_current) : 0;
    const maxCurrent = Math.max(
      0.25,
      ocLimit > 0 ? ocLimit * 1.12 : 0.25,
      ...graph.map((p) => Math.max(p.current, p.baseline * 1.15))
    );
    const yOfCurrent = (a) => cssHeight - 5 - clamp(a / maxCurrent, 0, 1) * (cssHeight - 10);
    const span = Math.max(1, config.max - config.min);
    const yOfAngle = (angle) => cssHeight - 5 - clamp((angle - config.min) / span, 0, 1) * (cssHeight - 10);
    const xOf = (i) => 2 + (i / (graph.length - 1)) * (cssWidth - 4);

    // Contact bands behind the traces.
    for (let i = 0; i < graph.length; i++) {
      if (!graph[i].contact) continue;
      ctx.fillStyle = "rgba(180, 83, 9, 0.11)";
      const x = xOf(i);
      const w = Math.max(1.5, cssWidth / (graph.length - 1));
      ctx.fillRect(x - w / 2, 0, w, cssHeight);
    }

    // Position traces: CMD (dashed slate) and EST open-loop trajectory (solid slate).
    ctx.save();
    ctx.lineWidth = 1;
    ctx.setLineDash([2, 3]);
    ctx.strokeStyle = "rgba(75, 85, 99, 0.45)";
    ctx.beginPath();
    graph.forEach((p, i) => {
      const x = xOf(i);
      const y = yOfAngle(p.target);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.strokeStyle = "#4b5563";
    ctx.lineWidth = 1.25;
    ctx.beginPath();
    graph.forEach((p, i) => {
      const x = xOf(i);
      const y = yOfAngle(p.commanded);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
    ctx.restore();

    // Baseline (subtle dotted amber).
    ctx.save();
    ctx.strokeStyle = "rgba(180, 83, 9, 0.65)";
    ctx.lineWidth = 1;
    ctx.setLineDash([2, 3]);
    ctx.beginPath();
    graph.forEach((p, i) => {
      const x = xOf(i);
      const y = yOfCurrent(p.baseline);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
    ctx.restore();

    // Overcurrent limit threshold (dashed red line).
    if (ocLimit > 0) {
      const yLim = Math.round(yOfCurrent(ocLimit)) + 0.5;
      ctx.save();
      ctx.strokeStyle = "#b42318";
      ctx.lineWidth = 1.1;
      ctx.setLineDash([4, 3]);
      ctx.beginPath();
      ctx.moveTo(0, yLim);
      ctx.lineTo(cssWidth, yLim);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = "#b42318";
      ctx.font = "600 9px ui-monospace, Consolas, monospace";
      ctx.textAlign = "right";
      const labelY = yLim > 11 ? yLim - 2 : yLim + 9;
      ctx.fillText(`${ocLimit.toFixed(2)}A`, cssWidth - 3, labelY);
      ctx.restore();
    }

    // Current trace with faint fill.
    ctx.save();
    ctx.beginPath();
    graph.forEach((p, i) => {
      const x = xOf(i);
      const y = yOfCurrent(p.current);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.lineTo(xOf(graph.length - 1), cssHeight - 2);
    ctx.lineTo(xOf(0), cssHeight - 2);
    ctx.closePath();
    ctx.fillStyle = "rgba(11, 92, 171, 0.08)";
    ctx.fill();
    ctx.restore();

    ctx.save();
    ctx.strokeStyle = "#0b5cab";
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    graph.forEach((p, i) => {
      const x = xOf(i);
      const y = yOfCurrent(p.current);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
    const last = graph[graph.length - 1];
    ctx.fillStyle = last.fault ? "#b42318" : last.contact ? "#b45309" : "#0b5cab";
    ctx.beginPath();
    ctx.arc(xOf(graph.length - 1), yOfCurrent(last.current), 2.8, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();
  }

  function renderConnectionControls(syncInputs = false) {
    const dev = state.device || {};
    const selectedMode = state.linkMode || dev.mode || "simulate";
    $$("#link-mode-segmented button").forEach((btn) => {
      btn.classList.toggle("active", btn.dataset.linkMode === selectedMode);
    });
    const serialFields = $("#link-serial-fields");
    const tcpFields = $("#link-tcp-fields");
    const simNote = $("#link-sim-note");
    if (serialFields) serialFields.classList.toggle("hidden", selectedMode !== "serial");
    if (tcpFields) tcpFields.classList.toggle("hidden", selectedMode !== "tcp");
    if (simNote) simNote.classList.toggle("hidden", selectedMode !== "simulate");

    if (syncInputs) {
      const portInput = $("#input-serial-port");
      const baudSelect = $("#select-serial-baud");
      const hostInput = $("#input-tcp-host");
      const tcpPortInput = $("#input-tcp-port");
      if (portInput && dev.serial_port && document.activeElement !== portInput) {
        portInput.value = dev.serial_port;
      }
      if (baudSelect && dev.baud && document.activeElement !== baudSelect) {
        baudSelect.value = String(dev.baud);
      }
      if (hostInput && dev.tcp_host && document.activeElement !== hostInput) {
        hostInput.value = dev.tcp_host;
      }
      if (tcpPortInput && dev.tcp_port && document.activeElement !== tcpPortInput) {
        tcpPortInput.value = String(dev.tcp_port);
      }
    }

    const applyBtn = $("#btn-connect-link");
    if (applyBtn) {
      applyBtn.disabled = state.linkSwitching;
      if (state.linkSwitching) {
        applyBtn.textContent = "Connecting…";
      } else if (selectedMode === "simulate") {
        applyBtn.textContent = dev.mode === "simulate" ? "Restart Simulator" : "Use Simulator";
      } else if (selectedMode === dev.mode && dev.connected === false) {
        applyBtn.textContent = "Reconnect";
      } else {
        applyBtn.textContent = selectedMode === "serial" ? "Connect Serial" : "Connect Wi-Fi";
      }
    }

    const detail = $("#link-status-detail");
    if (detail) {
      if (!dev.connected && dev.error) {
        detail.textContent = `${dev.description || dev.mode}: ${dev.error}`;
        detail.className = "link-status-detail err";
        detail.title = detail.textContent;
      } else if (dev.connected && !dev.simulated) {
        detail.textContent = `Connected: ${dev.description || dev.mode}`;
        detail.className = "link-status-detail ok";
        detail.title = detail.textContent;
      } else {
        detail.textContent = dev.description || "Software simulation (no hardware)";
        detail.className = "link-status-detail";
        detail.title = detail.textContent;
      }
    }
  }

  function updateSerialPortList(ports) {
    state.serialPorts = Array.isArray(ports) ? ports : [];
    const listEl = $("#serial-port-list");
    if (!listEl) return;
    listEl.innerHTML = "";
    for (const item of state.serialPorts) {
      if (!item || !item.device) continue;
      const opt = document.createElement("option");
      opt.value = item.device;
      opt.label = item.description ? `${item.device} — ${item.description}` : item.device;
      listEl.appendChild(opt);
    }
  }

  async function refreshSerialPorts(quiet = false) {
    try {
      const res = await fetch("/api/device", { cache: "no-store" });
      if (!res.ok) return;
      const body = await res.json();
      updateSerialPortList(body.serial_ports);
      if (!quiet) {
        const count = state.serialPorts.length;
        const msg = count ? `Found ${count} port(s): ${state.serialPorts.map((p) => p.device).join(", ")}` : "No USB serial ports detected. Type COM port manually.";
        toast("SERIAL PORTS", msg, count ? "ok" : "info", 3500);
      }
    } catch (_err) {
      // Ignore transient poll errors on initial startup.
    }
  }

  async function applyConnectionLink() {
    if (state.linkSwitching) return;
    const mode = state.linkMode || "simulate";
    const payload = { mode };
    if (mode === "serial") {
      const serialPort = ($("#input-serial-port")?.value || "").trim();
      if (!serialPort) {
        toast("SERIAL PORT REQUIRED", "Enter a serial port such as COM5 or /dev/ttyUSB0.", "error");
        return;
      }
      payload.serial_port = serialPort;
      payload.baud = Number($("#select-serial-baud")?.value || 115200);
    } else if (mode === "tcp") {
      const tcpHost = ($("#input-tcp-host")?.value || "").trim();
      const tcpPort = Number($("#input-tcp-port")?.value || 8765);
      if (!tcpHost || /\s/.test(tcpHost)) {
        toast("INVALID WIFI IP", "Enter a valid controller IP address or hostname.", "error");
        return;
      }
      if (!Number.isInteger(tcpPort) || tcpPort < 1 || tcpPort > 65535) {
        toast("INVALID TCP PORT", "TCP port must be between 1 and 65535.", "error");
        return;
      }
      payload.tcp_host = tcpHost;
      payload.tcp_port = tcpPort;
    }

    state.linkSwitching = true;
    renderConnectionControls(false);
    try {
      const res = await fetch("/api/device/connect", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload),
      });
      const body = await res.json();
      if (!res.ok) {
        toast("LINK CHANGE FAILED", body.detail || `HTTP ${res.status}`, "error");
        return;
      }
      if (Array.isArray(body.serial_ports)) updateSerialPortList(body.serial_ports);
      state.device = body.device || state.device;
      state.sim = Boolean(state.device && state.device.simulated);
      state.linkMode = (state.device && state.device.mode) || mode;
      if (!state.sim) state.telemetry = null;
      const footer = $("#footer-fw");
      if (footer) footer.textContent = state.sim ? "1.0.0-sim" : "1.0.0";
      updateTopChips();
      updateBanners();
      renderConnectionControls(true);
      if (state.sim) {
        addEventLine("switched controller link -> Software simulator", "warn");
        toast("SIMULATOR ACTIVE", "Controller switched to software simulation.", "info");
      } else if (state.device.connected) {
        addEventLine(`connected hardware link -> ${state.device.description}`, "ok");
        toast("HARDWARE CONNECTED", state.device.description, "ok");
      } else {
        addEventLine(`connecting hardware link -> ${state.device.description}`, "warn");
        toast("CONNECTING HARDWARE", `Trying ${state.device.description}…`, "info", 4000);
      }
    } catch (err) {
      toast("LINK CHANGE FAILED", String(err), "error");
    } finally {
      state.linkSwitching = false;
      renderConnectionControls(false);
    }
  }

  /* ---------------------------------------------------------------------
   * Global controls, modes, grip, E-stop
   * ------------------------------------------------------------------- */
  function bindStaticControls() {
    $$("#link-mode-segmented button").forEach((btn) => {
      btn.addEventListener("click", () => {
        state.linkMode = btn.dataset.linkMode || "simulate";
        renderConnectionControls(false);
        if (state.linkMode === "serial") refreshSerialPorts(true);
      });
    });
    const scanBtn = $("#btn-refresh-ports");
    if (scanBtn) scanBtn.addEventListener("click", () => refreshSerialPorts(false));
    const connectBtn = $("#btn-connect-link");
    if (connectBtn) connectBtn.addEventListener("click", applyConnectionLink);
    ["#input-serial-port", "#input-tcp-host", "#input-tcp-port"].forEach((sel) => {
      const el = $(sel);
      if (el) {
        el.addEventListener("keydown", (ev) => {
          if (ev.key === "Enter") {
            ev.preventDefault();
            applyConnectionLink();
          }
        });
      }
    });
    $$("#mode-selector button").forEach((btn) => {
      btn.addEventListener("click", async () => {
        const mode = btn.dataset.mode;
        const ok = await setMode(mode);
        if (ok && mode === "CALIBRATION") showCalibrationPanel(true);
        if (ok && mode === "CAMERA") {
          setDrawerTab("camera");
          const anyEnabled = state.telemetry && Array.isArray(state.telemetry.fingers)
            && state.telemetry.fingers.some((f) => f.available !== false && f.enabled);
          if (!anyEnabled) {
            toast("CAMERA MODE", "Laptop camera starting. Click Enable (or All -> Enable) to actuate fingers.", "info", 4500);
          }
        }
        if (ok && mode === "DIGITAL_TWIN") {
          toast("DIGITAL TWIN MODE", "Live 3D View is active on the bottom right (read-only for motion).", "info", 4000);
        }
      });
    });

    $$("#grip-segmented button").forEach((btn) => {
      btn.addEventListener("click", async () => {
        const profile = btn.dataset.grip;
        state.selectedGrip = profile;
        updateGlobalUI();
        const res = await sendCommand({ command: "SET_GRIP_PROFILE", finger: 0, profile, source: "manual" });
        if (res && res.ok) {
          addEventLine(`grip profile -> ${profile}`, "ok");
          toast("GRIP PROFILE", `All fingers set to ${profile}. Thresholds and speed are scaled conservatively.`, "ok");
        }
      });
    });

    $("#select-safe-behavior").addEventListener("change", async (ev) => {
      const behavior = ev.target.value;
      const res = await sendCommand({ command: "SET_SAFE_BEHAVIOR", behavior, source: "manual" });
      if (res && res.ok) {
        addEventLine(`camera loss behavior -> ${behavior}`, "ok");
        toast("SAFE BEHAVIOR", behavior === "stop" ? "On camera loss, motion will stop immediately." : "On camera loss, the last commanded position is held.", "ok");
      }
    });

    $$("#finger-mode-segmented button").forEach((btn) => {
      btn.addEventListener("click", async () => {
        const mode = btn.dataset.fingerMode;
        const res = await sendCommand({ command: "SET_FINGER_MODE", mode, source: "manual" });
        if (res && res.ok) {
          addEventLine(`finger detection -> ${mode}`, "ok");
        }
      });
    });

    const rescanBtn = $("#btn-rescan-fingers");
    if (rescanBtn) {
      rescanBtn.addEventListener("click", async () => {
        const res = await sendCommand({ command: "RESCAN_FINGERS", source: "manual" });
        if (res && res.ok) {
          addEventLine(`finger rescan complete (${Math.round(Number(res.value || 0))}/5 attached)`, "ok");
        }
      });
    }

    $$("#manual-finger-toggles button").forEach((btn) => {
      btn.addEventListener("click", async () => {
        const slot = Number(btn.dataset.fingerSlot) - 1;
        const t = state.telemetry;
        const current = [0, 1, 2, 3, 4].map((i) => {
          const f = t && Array.isArray(t.fingers) ? t.fingers[i] : null;
          return f ? (typeof f.selected === "boolean" ? f.selected : f.available !== false) : state.manualSelection[i];
        });
        current[slot] = !current[slot];
        const res = await sendCommand({ command: "SET_FINGER_SELECTION", fingers: current, source: "manual" });
        if (res && res.ok) {
          addEventLine(`manual fingers updated (${current.filter(Boolean).length}/5 selected)`, "ok");
        }
      });
    });

    $$("[data-global]").forEach((btn) => {
      btn.addEventListener("click", async () => {
        const action = btn.dataset.global;
        if (action === "stop_all") {
          await sendCommand({ command: "STOP", source: "manual" });
        } else if (action === "reset_faults") {
          await sendCommand({ command: "RESET_FAULT", source: "manual" });
        } else if (action === "relax_all") {
          await sendCommand({ command: "RELAX", source: "manual" });
        } else if (action === "enable_all") {
          if (!(await ensureEnableMode())) return;
          await sendCommand({ command: "ENABLE", source: "manual" });
        } else if (action === "open_all" || action === "close_all") {
          if (!(await ensureMotionMode())) return;
          await sendCommand({ command: action === "open_all" ? "OPEN" : "CLOSE", source: "manual" });
        }
      });
    });

    $("#btn-estop").addEventListener("click", () => {
      sendCommand({ command: "EMERGENCY_STOP", source: "manual", reason: "dashboard emergency stop" });
    });
    $("#btn-clear-estop").addEventListener("click", async () => {
      const res = await sendCommand({ command: "CLEAR_ESTOP", source: "manual" });
      if (res && res.ok) {
        toast("E-STOP CLEARED", "Controller remains in SAFE mode. Select a mode, then enable fingers.", "ok", 5000);
        addEventLine("emergency stop cleared; select a mode and enable fingers", "ok");
      }
    });

    $$("[data-drawer-tab]").forEach((tabBtn) => {
      tabBtn.addEventListener("click", () => {
        setDrawerTab(tabBtn.dataset.drawerTab);
      });
    });

    const calBtn = $("#btn-calibration");
    if (calBtn) calBtn.addEventListener("click", () => {
      showCalibrationPanel(!state.calibrationVisible);
    });
    const resetBtn = $("#btn-twin-reset");
    if (resetBtn) {
      resetBtn.addEventListener("click", () => {
        if (typeof window.resetTwinView === "function") window.resetTwinView();
      });
    }
    bindSharedEndpointControls();

    $("#btn-save-pose").addEventListener("click", savePoseFromUI);
    bindLedControls();
    const colBtn = $("#btn-collision-toggle");
    if (colBtn) {
      colBtn.addEventListener("click", async () => {
        const cur = Boolean(state.telemetry && state.telemetry.collision_avoidance_enabled);
        const res = await sendCommand({ command: "SET_COLLISION_AVOIDANCE", enabled: !cur, source: "manual" });
        if (res && res.ok) {
          addEventLine(`collision avoidance -> ${!cur ? "ON" : "OFF"}`, "ok");
        }
      });
    }
    $("#pose-name").addEventListener("keydown", (ev) => {
      if (ev.key === "Enter") {
        ev.preventDefault();
        savePoseFromUI();
      }
    });
    $("#btn-clear-log").addEventListener("click", () => {
      const feed = $("#event-feed");
      if (feed) feed.innerHTML = "";
    });

    window.addEventListener("resize", () => {
      for (const cs of state.cards.values()) drawFingerGraph(cs);
    });
  }

  async function setMode(mode) {
    const res = await sendCommand({ command: "SET_MODE", mode, source: "manual" });
    if (res && res.ok) {
      addEventLine(`mode -> ${mode}`, "ok");
      if (state.telemetry) {
        // Optimistic chip update; telemetry confirms within ~100 ms.
        $("#chip-mode").querySelector("span").textContent = `Mode ${mode}`;
      }
      return true;
    }
    return false;
  }

  /* ---------------------------------------------------------------------
   * Gestures and saved poses
   * ------------------------------------------------------------------- */
  async function refreshGestures() {
    const res = await sendCommand({ command: "LIST_GESTURES" }, { silent: true });
    let list = [];
    if (res && Array.isArray(res.gestures)) {
      list = res.gestures;
    } else if (state.config && state.config.gestures && state.config.gestures.gestures) {
      const builtin = state.config.gestures.gestures;
      list = Object.entries(builtin).map(([name, g]) => ({
        name,
        builtin: true,
        fractions: (g.keyframes && g.keyframes[0] && g.keyframes[0].fractions) || [0, 0, 0, 0, 0],
      }));
    }
    state.gestures = list;
    renderGestureList();
  }

  function renderGestureList() {
    const container = $("#gesture-list");
    if (!container) return;
    container.innerHTML = "";
    if (!state.gestures.length) {
      container.innerHTML = '<div class="empty-note">No gestures reported by controller.</div>';
      return;
    }
    for (const g of state.gestures) {
      const btn = document.createElement("button");
      btn.type = "button";
      btn.className = `gesture-btn ${g.builtin ? "" : "custom"}`.trim();
      btn.dataset.gesture = g.name;
      const name = document.createElement("span");
      name.className = "g-name";
      name.textContent = String(g.name).replace(/_/g, " ");
      const tag = document.createElement("span");
      tag.className = "g-tag";
      tag.textContent = g.builtin ? "built-in" : "custom pose";
      btn.append(name, tag);
      btn.title = g.fractions ? `fractions: [${g.fractions.map((v) => Number(v).toFixed(2)).join(", ")}]` : "Play gesture";
      btn.addEventListener("click", async () => {
        if (!(await ensureMode("GESTURE"))) return;
        const res = await sendCommand({ command: "PLAY_GESTURE", name: g.name, source: "gesture" });
        if (res && res.ok) addEventLine(`gesture "${g.name}" started`, "ok");
      });
      container.appendChild(btn);
    }
  }

  function renderPoseList() {
    const container = $("#pose-list");
    if (!container) return;
    container.innerHTML = "";
    if (!state.poses.length) {
      container.innerHTML = '<div class="empty-note">No saved poses yet.</div>';
      return;
    }
    for (const pose of state.poses) {
      const item = document.createElement("div");
      item.className = "pose-item";
      const info = document.createElement("div");
      const name = document.createElement("span");
      name.className = "pose-name";
      name.textContent = pose.name;
      const meta = document.createElement("span");
      meta.className = "pose-meta";
      const angles = Array.isArray(pose.angles) ? pose.angles.map((a) => Number(a).toFixed(0)).join("/") : "";
      const when = pose.saved_at ? String(pose.saved_at).replace("T", " ").slice(0, 16) : "";
      meta.textContent = `${angles}° · ${when}`;
      meta.title = `angles: [${(pose.angles || []).join(", ")}]`;
      info.append(name, meta);

      const actions = document.createElement("div");
      actions.className = "pose-actions";
      const load = document.createElement("button");
      load.type = "button";
      load.className = "btn btn-primary";
      load.textContent = "Load";
      load.addEventListener("click", () => loadSavedPose(pose.name));
      const del = document.createElement("button");
      del.type = "button";
      del.className = "btn btn-danger";
      del.textContent = "Del";
      del.addEventListener("click", () => deleteSavedPose(pose.name));
      actions.append(load, del);
      item.append(info, actions);
      container.appendChild(item);
    }
  }

  async function savePoseFromUI() {
    const input = $("#pose-name");
    const name = (input.value || "").trim();
    if (!SAFE_NAME_RE.test(name)) {
      toast("INVALID POSE NAME", "Use 1–23 characters: letters, digits, underscore or hyphen.", "error");
      return;
    }
    if (BUILTIN_NAMES.has(name)) {
      toast("RESERVED NAME", "Built-in gesture names cannot be overwritten.", "error");
      return;
    }
    const t = state.telemetry;
    if (!t || !Array.isArray(t.fingers) || t.fingers.length !== 5) {
      toast("NO TELEMETRY", "Wait for controller telemetry before saving a pose.", "error");
      return;
    }
    const angles = t.fingers.map((f) => round(Number(f.target_position ?? f.commanded_position ?? 0), 3));
    const fractions = t.fingers.map((f) => {
      const span = Number(f.closed_angle) - Number(f.open_angle);
      return Math.abs(span) > 1e-9 ? clamp((Number(f.target_position) - Number(f.open_angle)) / span, 0, 1) : 0;
    });
    try {
      const res = await fetch("/api/poses", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ name, angles, fractions }),
      });
      const body = await res.json();
      if (!res.ok) {
        toast("POSE NOT SAVED", body.detail || `HTTP ${res.status}`, "error");
        return;
      }
      state.poses = state.poses.filter((p) => p.name !== name);
      state.poses.push(body.pose);
      state.poses.sort((a, b) => a.name.localeCompare(b.name));
      renderPoseList();
      // Also store in the controller's gesture table for GESTURE-mode replay.
      const fw = await sendCommand({ command: "SAVE_POSE", name, source: "manual" }, { silent: true });
      if (fw && fw.ok) {
        toast("POSE SAVED", `"${name}" saved in backend storage and controller gesture table.`, "ok");
        refreshGestures();
      } else {
        toast("POSE SAVED", `"${name}" saved in backend storage. Controller gesture table did not accept it: ${fw ? fw.code : "unknown"}.`, "warn", 5500);
      }
      addEventLine(`pose "${name}" saved [${angles.map((a) => a.toFixed(1)).join(", ")}]`, "ok");
      input.value = "";
    } catch (err) {
      toast("POSE NOT SAVED", `Backend request failed: ${err}`, "error");
    }
  }

  async function loadSavedPose(name) {
    const pose = state.poses.find((p) => p.name === name);
    if (!pose || !Array.isArray(pose.angles) || pose.angles.length !== 5) {
      toast("POSE MISSING", "Saved pose data is unavailable.", "error");
      return;
    }
    if (!(await ensureMode("MANUAL"))) return;
    const res = await sendCommand({ command: "SET_POSITIONS", positions: pose.angles, source: "manual" });
    if (res && res.ok) {
      addEventLine(`saved pose "${name}" loaded`, "ok");
      toast("POSE LOADED", `Moving to saved pose "${name}".`, "ok");
    }
  }

  async function deleteSavedPose(name) {
    try {
      const res = await fetch(`/api/poses/${encodeURIComponent(name)}`, { method: "DELETE" });
      if (!res.ok) {
        toast("DELETE FAILED", `HTTP ${res.status}`, "error");
        return;
      }
      state.poses = state.poses.filter((p) => p.name !== name);
      renderPoseList();
      await sendCommand({ command: "DELETE_POSE", name, source: "manual" }, { silent: true });
      refreshGestures();
      addEventLine(`saved pose "${name}" deleted`, "ok");
    } catch (err) {
      toast("DELETE FAILED", String(err), "error");
    }
  }

  /* ---------------------------------------------------------------------
   * Calibration rows
   * ------------------------------------------------------------------- */
  /* ---------------------------------------------------------------------
   * Camera View (CV live feed + fingertip / pointing telemetry)
   * ------------------------------------------------------------------- */
  function buildCameraTipCards() {
    const grid = $("#cam-tips-grid");
    if (!grid || grid.children.length === 5) return;
    grid.innerHTML = "";
    const labels = [
      ["T", "Thumb"],
      ["I", "Index"],
      ["M", "Middle"],
      ["R", "Ring"],
      ["L", "Little"],
    ];
    for (const [short, full] of labels) {
      const card = document.createElement("div");
      card.className = "cam-tip-card";
      card.innerHTML = `
        <div class="cam-tip-head"><span>${short} · ${full}</span><span class="cam-tip-pct">—</span></div>
        <div class="cam-tip-bar"><span></span></div>
        <div class="cam-tip-coord">tip (—, —)</div>
      `;
      grid.appendChild(card);
    }
  }

  function isCameraMode() {
    return Boolean(state.telemetry && state.telemetry.mode === "CAMERA");
  }

  function renderCameraStandby(modeLabel) {
    const mode = modeLabel || (state.telemetry && state.telemetry.mode) || "SAFE";
    const img = $("#camera-stream");
    const offline = $("#camera-offline");
    if (img) {
      img.onload = null;
      img.removeAttribute("src");
      img.classList.add("hidden");
    }
    if (offline) {
      offline.classList.remove("hidden");
      const title = offline.querySelector("strong");
      const desc = offline.querySelector("span");
      if (mode === "CAMERA") {
        if (title) title.textContent = "Waiting for CV Camera Feed";
        if (desc) desc.innerHTML = "Run <code>python vision/main.py --start-tracking</code> to stream live 21-landmark CV and fingertips.";
      } else {
        if (title) title.textContent = `Camera Off (${mode} mode)`;
        if (desc) desc.textContent = "Webcam and CV tracking are active only in Camera mode.";
      }
    }
    updateCameraTelemetry({
      active: false,
      connected: false,
      camera_mode: mode === "CAMERA",
      mode,
      pose: mode === "CAMERA" ? "OFFLINE" : "STANDBY",
      detector: "—",
      hand: false,
      handedness: "--",
      confidence: 0,
      occluded: false,
      wrist: null,
      flexions: null,
      tips: [],
    });
  }

  function startCameraPolling() {
    buildCameraTipCards();
    if (!isCameraMode()) {
      stopCameraPolling();
      renderCameraStandby();
      return;
    }
    if (state.cameraPollTimer) return;
    const poll = async () => {
      if (!state.cameraViewVisible || !isCameraMode()) {
        stopCameraPolling();
        renderCameraStandby();
        return;
      }
      if (state.cameraInFlight) return;
      state.cameraInFlight = true;
      try {
        const res = await fetch("/api/vision/status", { cache: "no-store" });
        if (res.ok) {
          const st = await res.json();
          if (st.camera_mode === false) {
            renderCameraStandby(st.mode);
            return;
          }
          updateCameraTelemetry(st);
          const img = $("#camera-stream");
          const offline = $("#camera-offline");
          if (st.active && img && offline) {
            img.onload = () => {
              if (!isCameraMode()) return;
              img.classList.remove("hidden");
              offline.classList.add("hidden");
            };
            img.src = `/api/vision/frame?t=${Date.now()}`;
          } else {
            if (img) {
              img.onload = null;
              img.removeAttribute("src");
              img.classList.add("hidden");
            }
            if (offline) {
              offline.classList.remove("hidden");
              const title = offline.querySelector("strong");
              const desc = offline.querySelector("span");
              if (title) title.textContent = "Waiting for CV Camera Feed";
              if (desc) desc.innerHTML = "Run <code>python vision/main.py --start-tracking</code> to stream live 21-landmark CV and fingertips.";
            }
          }
        }
      } catch (_err) {
        // Keep UI responsive if vision poll misses a tick.
      } finally {
        state.cameraInFlight = false;
      }
    };
    poll();
    state.cameraPollTimer = window.setInterval(poll, 100);
  }

  function stopCameraPolling() {
    if (state.cameraPollTimer) {
      window.clearInterval(state.cameraPollTimer);
      state.cameraPollTimer = null;
    }
  }

  function updateCameraTelemetry(st) {
    const statusBadge = $("#cam-status-badge");
    const poseBadge = $("#cam-pose-badge");
    const detBadge = $("#cam-detector-badge");
    const handBadge = $("#cam-hand-badge");
    const wristVal = $("#cam-wrist-val");
    const occBadge = $("#cam-occ-badge");

    const inCam = st.camera_mode !== false && isCameraMode();
    if (statusBadge) {
      statusBadge.textContent = !inCam
        ? "OFF"
        : (st.active ? (st.simulated ? "SIMULATED" : "LAPTOP CAM LIVE") : (st.connected ? "STARTING CAM" : "OFFLINE"));
      statusBadge.className = `badge ${inCam && st.active ? (st.simulated ? "sim" : "ok") : ""}`.trim();
    }
    if (poseBadge) {
      const pose = !inCam ? "STANDBY" : (st.pose || (st.active ? "NO_HAND" : "OFFLINE"));
      poseBadge.textContent = pose;
      poseBadge.className = `badge ${pose === "POINTING" ? "ok" : (pose === "NO_HAND" || pose === "OFFLINE" || pose === "STANDBY") ? "" : "info"}`.trim();
    }
    if (detBadge) detBadge.textContent = st.detector || "—";
    if (handBadge) {
      handBadge.textContent = !inCam ? "camera off" : (st.hand ? `${st.handedness || "?"} ${Number(st.confidence || 0).toFixed(2)}` : "no hand");
    }
    if (wristVal) {
      if (st.wrist) {
        wristVal.textContent = `P ${Number(st.wrist.pitch).toFixed(0)}° · R ${Number(st.wrist.roll).toFixed(0)}° · Y ${Number(st.wrist.yaw).toFixed(0)}°`;
      } else {
        wristVal.textContent = "P — · R — · Y —";
      }
    }
    if (occBadge) {
      occBadge.classList.toggle("hidden", !st.occluded);
      if (st.occluded) occBadge.className = "badge warn";
    }

    const grid = $("#cam-tips-grid");
    if (!grid) return;
    const cards = Array.from(grid.children);
    const flexions = Array.isArray(st.flexions) ? st.flexions : null;
    const tips = Array.isArray(st.tips) ? st.tips : null;
    const tFingers = state.telemetry && Array.isArray(state.telemetry.fingers) ? state.telemetry.fingers : [];
    cards.forEach((card, i) => {
      const f = tFingers[i];
      card.classList.toggle("hidden", Boolean(f && f.available === false));
      const isPointing = st.pose === "POINTING" && i === 1;
      card.classList.toggle("pointing", isPointing);
      const pctEl = card.querySelector(".cam-tip-pct");
      const barEl = card.querySelector(".cam-tip-bar > span");
      const coordEl = card.querySelector(".cam-tip-coord");
      if (flexions && flexions[i] != null) {
        const pct = Math.round(clamp(Number(flexions[i]), 0, 1) * 100);
        if (pctEl) pctEl.textContent = `${pct}%`;
        if (barEl) barEl.style.width = `${pct}%`;
      } else {
        if (pctEl) pctEl.textContent = "—";
        if (barEl) barEl.style.width = "0%";
      }
      if (coordEl) {
        if (tips && Array.isArray(tips[i]) && tips[i].length >= 2) {
          coordEl.textContent = `(${Number(tips[i][0]).toFixed(2)}, ${Number(tips[i][1]).toFixed(2)})`;
        } else {
          coordEl.textContent = "tip (—, —)";
        }
      }
    });
  }

  function bindSharedEndpointControls() {
    const applyAll = $("#btn-ep-apply-all");
    if (applyAll) {
      applyAll.addEventListener("click", async () => {
        if (!(await ensureMode("CALIBRATION"))) return;
        const lo = Number($("#ep-min").value);
        const hi = Number($("#ep-max").value);
        const op = Number($("#ep-open").value);
        const cl = Number($("#ep-closed").value);
        if (![lo, hi, op, cl].every(Number.isFinite)) {
          toast("INVALID ENDPOINTS", "Min, Max, Open, and Closed must be numbers.", "error");
          return;
        }
        const res = await sendCommand({
          command: "CALIBRATE",
          action: "set_endpoints",
          finger: 0,
          min: lo,
          max: hi,
          open: op,
          closed: cl,
          source: "manual",
        });
        if (res && res.ok) {
          addEventLine(`All 5 endpoints saved to NVS: [${lo}, ${hi}] open=${op} closed=${cl}`, "ok");
          toast("SAVED TO NVS", `All 5 servos set to [${lo}°, ${hi}°] (Open ${op}°, Closed ${cl}°).`, "ok");
        }
      });
    }
    const zeroAll = $("#btn-ep-zero-all");
    if (zeroAll) {
      zeroAll.addEventListener("click", async () => {
        if (!(await ensureMode("CALIBRATION"))) return;
        const res = await sendCommand({
          command: "CALIBRATE",
          action: "set_current_baseline",
          finger: 0,
          source: "manual",
        });
        if (res && res.ok) {
          addEventLine("Zeroed idle current baselines on all available fingers", "ok");
          toast("BASELINES ZEROED", "Captured idle current baseline on available fingers.", "ok");
        }
      });
    }
  }

  function syncCameraViewVisibility() {
    const shouldPoll = state.activeDrawerTab === "camera" && isCameraMode();
    if (shouldPoll) {
      state.cameraStandbyKey = "";
      if (!state.cameraViewVisible) {
        state.cameraViewVisible = true;
        startCameraPolling();
      }
    } else {
      const mode = (state.telemetry && state.telemetry.mode) || "SAFE";
      if (state.cameraViewVisible) {
        state.cameraViewVisible = false;
        stopCameraPolling();
      }
      if (state.cameraStandbyKey !== mode) {
        state.cameraStandbyKey = mode;
        renderCameraStandby(mode);
      }
    }
  }

  function setDrawerTab(tabName) {
    state.activeDrawerTab = tabName;
    $$("[data-drawer-tab]").forEach((btn) => {
      const active = btn.dataset.drawerTab === tabName;
      btn.classList.toggle("active", active);
      btn.setAttribute("aria-selected", active ? "true" : "false");
    });
    $$("[data-drawer-panel]").forEach((pane) => {
      pane.classList.toggle("active", pane.dataset.drawerPanel === tabName);
    });
    state.calibrationVisible = tabName === "calibration";
    syncCameraViewVisibility();
    if (window.requestAnimationFrame) {
      window.requestAnimationFrame(() => {
        state.cards.forEach((c) => drawFingerGraph(c));
        if (typeof window.resizeTwinView === "function") window.resizeTwinView();
      });
    }
  }

  function showCalibrationPanel(visible) {
    state.calibrationVisible = Boolean(visible);
    if (state.calibrationVisible) {
      setDrawerTab("calibration");
      if (state.telemetry && state.telemetry.mode !== "CALIBRATION") {
        setMode("CALIBRATION").then((ok) => {
          if (ok) addEventLine("calibration mode: move a finger to each limit, then capture open/closed", "warn");
        });
      }
    } else {
      setDrawerTab("gestures");
      if (state.telemetry && state.telemetry.mode === "CALIBRATION") {
        setMode("MANUAL");
      }
    }
  }

  function buildCalibrationRows() {
    const container = $("#calibration-rows");
    if (!container) return;
    const fingers = state.telemetry && state.telemetry.fingers && state.telemetry.fingers.length === 5
      ? state.telemetry.fingers
      : (state.config && state.config.robot && state.config.robot.fingers) || [];
    if (!fingers.length) return;
    // Avoid rebuilding if already built for five fingers.
    if (state.calibrationRows.size === 5) return;
    container.innerHTML = "";
    state.calibrationRows.clear();
    for (const f of fingers) {
      const id = Number(f.id);
      const row = document.createElement("div");
      row.className = "cal-row";
      row.dataset.finger = String(id);
      const min = Number(f.min_angle ?? 0);
      const max = Number(f.max_angle ?? 180);
      row.innerHTML = `
        <div class="cal-row-head">
          <span class="cal-row-name">S${id} · ${escapeHtml(f.name || FINGER_LABELS[id - 1] || "Finger")}</span>
          <span class="cal-row-status" data-role="cal-status">—</span>
        </div>
        <div class="cal-jog-row">
          <button class="btn" type="button" data-cal-jog="-5" title="Jog S${id} by -5°">-5°</button>
          <button class="btn" type="button" data-cal-jog="-1" title="Jog S${id} by -1°">-1°</button>
          <button class="btn" type="button" data-cal-jog="1" title="Jog S${id} by +1°">+1°</button>
          <button class="btn" type="button" data-cal-jog="5" title="Jog S${id} by +5°">+5°</button>
        </div>
        <div class="cal-cap-row">
          <button class="btn btn-open" type="button" data-cal="set_open" title="Capture current angle as OPEN (and copy to shared box)">Grab O</button>
          <button class="btn btn-close" type="button" data-cal="set_closed" title="Capture current angle as CLOSED (and copy to shared box)">Grab C</button>
          <button class="btn" type="button" data-cal="set_endpoints" title="Save shared Min/Max/Open/Closed to S${id} in NVS">Save</button>
          <button class="btn" type="button" data-cal="set_current_baseline" title="Zero current baseline for S${id}">Base</button>
        </div>
      `;
      container.appendChild(row);
      const refs = {};
      $$("[data-role]", row).forEach((el) => { refs[el.dataset.role] = el; });
      refs.buttons = $$("[data-cal]", row);
      refs.jogButtons = $$("[data-cal-jog]", row);
      state.calibrationRows.set(id, { row, refs, lastFocus: null });
      for (const jbtn of refs.jogButtons) {
        jbtn.addEventListener("click", async () => {
          const delta = Number(jbtn.dataset.calJog);
          if (!(await ensureMode("CALIBRATION"))) return;
          const tf = state.telemetry && Array.isArray(state.telemetry.fingers)
            ? state.telemetry.fingers.find((x) => Number(x.id) === id) : null;
          if (tf && (!tf.enabled || tf.relaxed)) {
            await sendCommand({ command: "ENABLE", finger: id, source: "manual" }, { silent: true });
          }
          await sendCommand({ command: "JOG", finger: id, delta, source: "manual" });
        });
      }
      for (const btn of refs.buttons) {
        btn.addEventListener("click", async () => {
          if (!(await ensureMode("CALIBRATION"))) return;
          const action = btn.dataset.cal;
          const message = { command: "CALIBRATE", action, finger: id, source: "manual" };
          if (action === "set_endpoints") {
            message.min = Number($("#ep-min").value);
            message.max = Number($("#ep-max").value);
            message.open = Number($("#ep-open").value);
            message.closed = Number($("#ep-closed").value);
          }
          const res = await sendCommand(message);
          if (res && res.ok) {
            if (action === "set_open" && res.value != null && $("#ep-open")) {
              $("#ep-open").value = Number(res.value).toFixed(1);
            }
            if (action === "set_closed" && res.value != null && $("#ep-closed")) {
              $("#ep-closed").value = Number(res.value).toFixed(1);
            }
            const label = btn.textContent.trim();
            addEventLine(`S${id} calibration: ${label}`, "ok");
            toast("CALIBRATION SAVED", `S${id}: ${label} accepted.`, "ok");
          }
        });
      }
    }
  }

  function updateCalibrationRows(t) {
    if (!t || !Array.isArray(t.fingers)) return;
    // Sync shared endpoint inputs from finger 1 when user isn't editing them.
    const f0 = t.fingers[0];
    if (f0) {
      const pairs = [["#ep-min", f0.min_angle], ["#ep-max", f0.max_angle], ["#ep-open", f0.open_angle], ["#ep-closed", f0.closed_angle]];
      for (const [sel, val] of pairs) {
        const el = $(sel);
        if (el && document.activeElement !== el && Number.isFinite(Number(val))) {
          el.value = Number(val).toFixed(1);
        }
      }
    }
    for (const f of t.fingers) {
      const row = state.calibrationRows.get(Number(f.id));
      if (!row) continue;
      // Keep ALL 5 servo endpoint finders always visible for manual testing.
      row.row.classList.remove("hidden");
      const calibrated = Boolean(f.calibrated);
      const status = row.refs["cal-status"];
      status.textContent = `${fmt(f.commanded_position, 1)}° · O:${fmt(f.open_angle, 0)} C:${fmt(f.closed_angle, 0)}`;
      status.className = `cal-row-status ${calibrated ? "ok" : ""}`;
    }
  }

  /* ---------------------------------------------------------------------
   * 16-LED addressable WS2812B ring controls (GPIO23 / MI)
   * ------------------------------------------------------------------- */
  function rgbToHex(r, g, b) {
    const hex = (n) => Math.max(0, Math.min(255, Math.round(Number(n) || 0))).toString(16).padStart(2, "0");
    return `#${hex(r)}${hex(g)}${hex(b)}`;
  }

  function hexToRgb(hx) {
    const m = /^#([0-9a-f]{2})([0-9a-f]{2})([0-9a-f]{2})$/i.exec(String(hx || ""));
    if (!m) return { r: 0, g: 170, b: 255 };
    return { r: parseInt(m[1], 16), g: parseInt(m[2], 16), b: parseInt(m[3], 16) };
  }

  function hsvColor(h) {
    const hue = ((h % 256) + 256) % 256;
    const region = Math.floor(hue / 43);
    const rem = (hue - region * 43) * 6;
    const q = 255 - rem;
    if (region === 0) return [255, rem, 0];
    if (region === 1) return [q, 255, 0];
    if (region === 2) return [0, 255, rem];
    if (region === 3) return [0, q, 255];
    if (region === 4) return [rem, 0, 255];
    return [255, 0, q];
  }

  // 0-based LED index -> gripper index (0..4) or -1 for spacer (reversed order)
  // G1: LED 14,15 | G2: LED 10,11,12 | G3: LED 7,8,9 | G4: LED 4,5 | G5: LED 2,3
  const LED_GRIPPER_MAP = [-1, 4, 4, 3, 3, -1, 2, 2, 2, 1, 1, 1, -1, 0, 0, -1];
  const LED_GRIPPER_NAMES = ["G1 Thumb", "G2 Index", "G3 Middle", "G4 Ring", "G5 Little"];

  function buildLedRingPreview() {
    const host = $("#led-ring-preview");
    if (!host) return;
    host.innerHTML = "";
    state.ledNodes = [];
    const count = 16;
    const cx = 41;
    const cy = 41;
    const radius = 33;
    for (let i = 0; i < count; i += 1) {
      const ang = (i / count) * Math.PI * 2 - Math.PI / 2;
      const node = document.createElement("span");
      node.className = "led-node";
      const gIdx = LED_GRIPPER_MAP[i];
      node.title = gIdx >= 0 ? `LED ${i + 1} · ${LED_GRIPPER_NAMES[gIdx]}` : `LED ${i + 1} · Spacer`;
      node.style.left = `${(cx + Math.cos(ang) * radius).toFixed(1)}px`;
      node.style.top = `${(cy + Math.sin(ang) * radius).toFixed(1)}px`;
      host.appendChild(node);
      state.ledNodes.push(node);
    }
  }

  function renderLedRingUI(ring) {
    const cfg = ring || state.ledRing;
    const on = Boolean(cfg.enabled) && cfg.pattern !== "off" && Number(cfg.brightness) > 0;
    const hex = rgbToHex(cfg.r, cfg.g, cfg.b);
    const pct = Math.round((Math.max(0, Math.min(255, Number(cfg.brightness) || 0)) / 255) * 100);

    const toggleBtn = $("#btn-led-toggle");
    const toggleDot = $("#led-toggle-dot");
    const toggleLabel = $("#led-toggle-label");
    if (toggleBtn) toggleBtn.classList.toggle("is-on", on);
    if (toggleLabel) toggleLabel.textContent = on ? (cfg.pattern === "rainbow" ? "RAINBOW" : "ON") : "OFF";
    if (toggleDot) {
      if (!on) {
        toggleDot.style.background = "#cbd5e1";
        toggleDot.style.boxShadow = "none";
      } else if (cfg.pattern === "rainbow") {
        toggleDot.style.background = "conic-gradient(#ef4444,#f59e0b,#22c55e,#06b6d4,#6366f1,#ef4444)";
        toggleDot.style.boxShadow = "0 0 6px rgba(14,165,233,0.65)";
      } else {
        toggleDot.style.background = hex;
        toggleDot.style.boxShadow = `0 0 6px ${hex}`;
      }
    }

    const powerBtn = $("#btn-led-power");
    if (powerBtn) powerBtn.textContent = on ? "Turn OFF" : "Turn ON";
    $$("#led-pattern-segmented button").forEach((b) => {
      const want = on ? cfg.pattern : "off";
      b.classList.toggle("active", b.dataset.ledPattern === want);
    });
    const picker = $("#led-color-picker");
    if (picker && document.activeElement !== picker) picker.value = hex;
    const slider = $("#led-brightness");
    if (slider && document.activeElement !== slider) slider.value = String(Math.round(Number(cfg.brightness) || 0));
    const brVal = $("#led-brightness-val");
    if (brVal) brVal.textContent = `${pct}%`;

    state.ledNodes.forEach((node, i) => {
      if (!on) {
        node.style.background = "#334155";
        node.style.boxShadow = "0 0 0 1px rgba(255,255,255,0.08)";
        return;
      }
      let col = hex;
      if (cfg.pattern === "rainbow") {
        const [rr, gg, bb] = hsvColor((i * 256) / 16);
        col = rgbToHex(rr, gg, bb);
      } else if (cfg.pattern === "chase" && i > 4) {
        node.style.background = "#1e293b";
        node.style.boxShadow = "none";
        return;
      } else if (cfg.pattern === "status") {
        const gIdx = LED_GRIPPER_MAP[i];
        if (gIdx < 0) {
          node.style.background = "#1e293b";
          node.style.boxShadow = "none";
          return;
        }
        const f = state.telemetry && Array.isArray(state.telemetry.fingers) ? state.telemetry.fingers[gIdx] : null;
        if (state.estop) {
          col = "#ef4444";
        } else if (!f || f.available === false) {
          node.style.background = "#1e293b";
          node.style.boxShadow = "none";
          return;
        } else if (f.fault) {
          col = "#ef4444";
        } else if (f.overcurrent_warning) {
          col = "#facc15";
        } else if (f.contact_detected) {
          col = "#f97316";
        } else if (f.enabled && !f.relaxed && f.moving) {
          col = "#00aaff";
        } else if (f.enabled && !f.relaxed) {
          col = "#22c55e";
        } else {
          col = "#2563eb";
        }
      }
      node.style.background = col;
      node.style.boxShadow = `0 0 6px ${col}`;
    });
  }

  async function sendLedUpdate(patch) {
    const next = { ...state.ledRing, ...patch };
    state.ledRing = next;
    renderLedRingUI(next);
    const res = await sendCommand({
      command: "SET_LED",
      source: "manual",
      enabled: Boolean(next.enabled),
      pattern: String(next.pattern || "solid"),
      r: Math.max(0, Math.min(255, Math.round(Number(next.r) || 0))),
      g: Math.max(0, Math.min(255, Math.round(Number(next.g) || 0))),
      b: Math.max(0, Math.min(255, Math.round(Number(next.b) || 0))),
      brightness: Math.max(0, Math.min(255, Math.round(Number(next.brightness) || 0))),
    });
    if (res && res.ok) {
      addEventLine(`LED ring -> ${next.enabled ? `${next.pattern} ${rgbToHex(next.r, next.g, next.b)} ${Math.round((next.brightness / 255) * 100)}%` : "OFF"}`, "ok");
    }
  }

  function bindLedControls() {
    const toggleBtn = $("#btn-led-toggle");
    if (toggleBtn) {
      toggleBtn.addEventListener("click", () => {
        const currentlyOn = Boolean(state.ledRing.enabled) && state.ledRing.pattern !== "off";
        const pat = !currentlyOn && state.ledRing.pattern === "off" ? "solid" : state.ledRing.pattern;
        sendLedUpdate({ enabled: !currentlyOn, pattern: pat });
      });
    }
    const openBtn = $("#btn-led-open");
    if (openBtn) {
      openBtn.addEventListener("click", () => setDrawerTab("led"));
    }
    const powerBtn = $("#btn-led-power");
    if (powerBtn) {
      powerBtn.addEventListener("click", () => {
        const currentlyOn = Boolean(state.ledRing.enabled) && state.ledRing.pattern !== "off";
        const pat = !currentlyOn && state.ledRing.pattern === "off" ? "solid" : state.ledRing.pattern;
        sendLedUpdate({ enabled: !currentlyOn, pattern: pat });
      });
    }
    $$("#led-pattern-segmented button").forEach((btn) => {
      btn.addEventListener("click", () => {
        const pat = btn.dataset.ledPattern;
        sendLedUpdate({ pattern: pat, enabled: pat !== "off" });
      });
    });
    const picker = $("#led-color-picker");
    if (picker) {
      picker.addEventListener("change", () => {
        const { r, g, b } = hexToRgb(picker.value);
        const pat = state.ledRing.pattern === "off" || state.ledRing.pattern === "rainbow" || state.ledRing.pattern === "status"
          ? "solid" : state.ledRing.pattern;
        sendLedUpdate({ r, g, b, enabled: true, pattern: pat });
      });
    }
    $$("#led-swatches .led-swatch").forEach((btn) => {
      btn.addEventListener("click", () => {
        const { r, g, b } = hexToRgb(btn.dataset.color);
        const pat = state.ledRing.pattern === "off" || state.ledRing.pattern === "rainbow" || state.ledRing.pattern === "status"
          ? "solid" : state.ledRing.pattern;
        sendLedUpdate({ r, g, b, enabled: true, pattern: pat });
      });
    });
    const slider = $("#led-brightness");
    if (slider) {
      slider.addEventListener("input", () => {
        const brVal = $("#led-brightness-val");
        if (brVal) brVal.textContent = `${Math.round((Number(slider.value) / 255) * 100)}%`;
      });
      slider.addEventListener("change", () => {
        sendLedUpdate({ brightness: Number(slider.value) });
      });
    }
    const applyBtn = $("#btn-led-apply");
    if (applyBtn) {
      applyBtn.addEventListener("click", () => {
        const { r, g, b } = hexToRgb(picker ? picker.value : "#00aaff");
        const brightness = slider ? Number(slider.value) : state.ledRing.brightness;
        sendLedUpdate({ r, g, b, brightness, enabled: state.ledRing.pattern !== "off" });
      });
    }
  }

  /* ---------------------------------------------------------------------
   * Boot
   * ------------------------------------------------------------------- */
  function boot() {
    buildCameraTipCards();
    buildLedRingPreview();
    renderLedRingUI(state.ledRing);
    renderCameraStandby("SAFE");
    syncCameraViewVisibility();
    bindStaticControls();
    setDrawerTab("camera");
    connect();
    addEventLine("dashboard UI ready; waiting for backend", "");
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", boot);
  } else {
    boot();
  }
})();
