/* Browser-based placeholder digital twin viewer.
 *
 * Connects to the backend's read-only /ws/twin telemetry feed, maps servo
 * angles with digital_twin/joint_mapping.yaml (served by /api/twin/mapping),
 * and animates a primitive five-finger placeholder hand.
 *
 * This viewer is NOT a URDF renderer. The placeholder URDF is rendered by the
 * ROS 2 bridge + robot_state_publisher + RViz2. This page visualizes the same
 * commanded joint state in a browser using arbitrary placeholder geometry.
 */
(() => {
  "use strict";

  const DEG_TO_RAD = Math.PI / 180;
  const FALLBACK_MAPPING = {
    state_source_field: "commanded_position",
    base_frame: "hand_base",
    clamp_to_limits: true,
    placeholder: true,
    joints: [
      { finger_id: 1, finger_name: "thumb", joint_name: "thumb_joint", direction: -1, zero_offset_deg: 90, offset_rad: 0, lower_rad: -1.6, upper_rad: 1.6 },
      { finger_id: 2, finger_name: "index", joint_name: "index_joint", direction: -1, zero_offset_deg: 90, offset_rad: 0, lower_rad: -1.6, upper_rad: 1.6 },
      { finger_id: 3, finger_name: "middle", joint_name: "middle_joint", direction: -1, zero_offset_deg: 90, offset_rad: 0, lower_rad: -1.6, upper_rad: 1.6 },
      { finger_id: 4, finger_name: "ring", joint_name: "ring_joint", direction: -1, zero_offset_deg: 90, offset_rad: 0, lower_rad: -1.6, upper_rad: 1.6 },
      { finger_id: 5, finger_name: "little", joint_name: "little_joint", direction: -1, zero_offset_deg: 90, offset_rad: 0, lower_rad: -1.6, upper_rad: 1.6 },
    ],
  };

  // Placeholder geometry matching the primitive boxes in modular_hand.urdf.
  // Coordinates here are URDF-like: x forward, y_left, z_up (converted below).
  const PLACEHOLDER_FINGERS = [
    {
      id: 1, name: "thumb", color: "#0e7490", hex: 0x0e7490,
      origin: [0.016, 0.050, 0.003],
      segments: [
        { center: [0.020, 0, 0], size: [0.038, 0.016, 0.014] },
        { center: [0.053, 0, 0], size: [0.030, 0.014, 0.012] },
        { center: [0.080, 0, 0], size: [0.024, 0.012, 0.010] },
      ],
    },
    {
      id: 2, name: "index", color: "#15803d", hex: 0x15803d,
      origin: [0.038, 0.024, 0.003],
      segments: [
        { center: [0.025, 0, 0], size: [0.046, 0.018, 0.016] },
        { center: [0.066, 0, 0], size: [0.032, 0.016, 0.014] },
        { center: [0.098, 0, 0], size: [0.026, 0.014, 0.012] },
      ],
    },
    {
      id: 3, name: "middle", color: "#b45309", hex: 0xb45309,
      origin: [0.042, 0.0, 0.003],
      segments: [
        { center: [0.027, 0, 0], size: [0.050, 0.018, 0.016] },
        { center: [0.070, 0, 0], size: [0.034, 0.016, 0.014] },
        { center: [0.104, 0, 0], size: [0.028, 0.014, 0.012] },
      ],
    },
    {
      id: 4, name: "ring", color: "#6d28d9", hex: 0x6d28d9,
      origin: [0.038, -0.024, 0.003],
      segments: [
        { center: [0.024, 0, 0], size: [0.044, 0.017, 0.015] },
        { center: [0.063, 0, 0], size: [0.030, 0.015, 0.013] },
        { center: [0.093, 0, 0], size: [0.024, 0.013, 0.011] },
      ],
    },
    {
      id: 5, name: "little", color: "#1d4ed8", hex: 0x1d4ed8,
      origin: [0.030, -0.046, 0.003],
      segments: [
        { center: [0.019, 0, 0], size: [0.034, 0.015, 0.013] },
        { center: [0.050, 0, 0], size: [0.026, 0.013, 0.011] },
        { center: [0.074, 0, 0], size: [0.020, 0.011, 0.010] },
      ],
    },
  ];

  const state = {
    mapping: FALLBACK_MAPPING,
    mappingSource: "embedded fallback",
    urdfSource: "robot_description/urdf/modular_hand.urdf",
    telemetry: null,
    telemetryAt: 0,
    simulated: null,
    rows: new Map(),
    ws: null,
    wsStatus: "connecting",
    reconnectTimer: null,
    fingers: new Map(),
    targetRot: new Map(),
    lastFrame: 0,
    orbit: { target: [0.035, 0.0, 0.0], azimuth: 0.82, elevation: 0.38, distance: 0.40 },
    pointers: new Map(),
    drag: null,
  };

  const $ = (id) => document.getElementById(id);
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

  function toThree(v) {
    // URDF (x forward, y left, z up) -> Three.js (x, y up, z = -y_left)
    return [v[0], v[2], -v[1]];
  }

  function capitalize(s) {
    return String(s || "").replace(/(^|[_\s])([a-z])/g, (m, p1, p2) => p1 + p2.toUpperCase());
  }

  function fmt(v, digits, signed) {
    if (v === null || v === undefined || !Number.isFinite(Number(v))) return "--";
    const n = Number(v);
    const text = n.toFixed(digits);
    return signed && n >= 0 ? "+" + text : text;
  }

  function mapJoint(entry, servoAngleDeg) {
    const raw = Number(entry.direction ?? 1) * (servoAngleDeg - Number(entry.zero_offset_deg ?? 0)) * DEG_TO_RAD + Number(entry.offset_rad ?? 0);
    const lo = entry.lower_rad;
    const hi = entry.upper_rad;
    let value = raw;
    if (state.mapping.clamp_to_limits !== false) {
      if (lo !== null && lo !== undefined) value = Math.max(Number(lo), value);
      if (hi !== null && hi !== undefined) value = Math.min(Number(hi), value);
    }
    return value;
  }

  function findMappingForFinger(fingerId) {
    const joints = Array.isArray(state.mapping.joints) ? state.mapping.joints : [];
    return joints.find((j) => Number(j.finger_id) === Number(fingerId)) || null;
  }

  // ------------------------------------------------------------------ UI ----
  function setConnection(status, label) {
    state.wsStatus = status;
    const chip = $("conn-chip");
    chip.dataset.state = status;
    chip.textContent = label || status.toUpperCase();
  }

  function updateTopChips() {
    const sim = state.simulated;
    const sourceChip = $("source-chip");
    if (sim === true) {
      sourceChip.textContent = "SIMULATED DATA";
      sourceChip.className = "chip chip-sim";
    } else if (sim === false) {
      sourceChip.textContent = "HARDWARE TELEMETRY";
      sourceChip.className = "chip chip-hw";
    } else {
      sourceChip.textContent = "SOURCE --";
      sourceChip.className = "chip chip-muted";
    }
    const t = state.telemetry;
    const modeChip = $("mode-chip");
    modeChip.textContent = t && t.mode ? "MODE " + String(t.mode).toUpperCase() : "MODE --";
    modeChip.className = "chip" + (t && t.mode === "SAFE" ? " chip-sim" : " chip-muted");
    const estop = Boolean(t && t.estop);
    $("estop-chip").classList.toggle("hidden", !estop);
    const banner = $("estop-banner");
    banner.classList.toggle("hidden", !estop);
    if (estop) {
      const reason = t.estop_reason ? "(" + t.estop_reason + ")" : "";
      $("estop-reason").textContent = reason;
    }
  }

  function buildJointRows() {
    const list = $("joint-list");
    list.innerHTML = "";
    state.rows.clear();
    const joints = Array.isArray(state.mapping.joints) ? state.mapping.joints.slice() : [];
    joints.sort((a, b) => Number(a.finger_id) - Number(b.finger_id));
    $("joint-count").textContent = joints.length + " joints";

    for (const entry of joints) {
      const fingerMeta = PLACEHOLDER_FINGERS.find((f) => f.id === Number(entry.finger_id));
      const color = fingerMeta ? fingerMeta.color : "#0b5cab";
      const row = document.createElement("div");
      row.className = "joint-row";
      row.style.setProperty("--finger-color", color);

      const top = document.createElement("div");
      top.className = "joint-top";
      const name = document.createElement("span");
      name.className = "joint-name";
      name.textContent = capitalize(entry.finger_name || entry.joint_name);
      name.title = entry.joint_name;
      const status = document.createElement("span");
      status.className = "joint-status";
      status.textContent = "WAITING";
      top.append(name, status);

      const values = document.createElement("div");
      values.className = "joint-values";
      const servo = document.createElement("span");
      servo.innerHTML = "servo <strong>--</strong>";
      const urdf = document.createElement("span");
      urdf.innerHTML = "joint <strong>--</strong>";
      values.append(servo, urdf);

      const meter = document.createElement("div");
      meter.className = "meter";
      const fill = document.createElement("div");
      fill.className = "meter-fill";
      meter.append(fill);

      const scale = document.createElement("div");
      scale.className = "meter-scale";
      const loLabel = document.createElement("span");
      const hiLabel = document.createElement("span");
      const lo = entry.lower_rad ?? -Math.PI;
      const hi = entry.upper_rad ?? Math.PI;
      loLabel.textContent = fmt(lo, 2, true) + " rad";
      hiLabel.textContent = fmt(hi, 2, true) + " rad";
      scale.append(loLabel, hiLabel);

      row.append(top, values, meter, scale);
      list.append(row);
      state.rows.set(entry.joint_name, {
        entry,
        row,
        status,
        servoStrong: servo.querySelector("strong"),
        urdfStrong: urdf.querySelector("strong"),
        fill,
      });
    }
  }

  function applyTelemetryToHud() {
    const t = state.telemetry;
    const fingersById = new Map();
    let estop = false;
    if (t && Array.isArray(t.fingers)) {
      for (const f of t.fingers) fingersById.set(Number(f.finger_id ?? f.id), f);
    }
    estop = Boolean(t && t.estop);
    const sourceField = state.mapping.state_source_field || "commanded_position";

    for (const r of state.rows.values()) {
      const finger = fingersById.get(Number(r.entry.finger_id));
      r.row.classList.remove("is-contact", "is-fault", "is-off");
      if (!finger) {
        r.status.textContent = "NO DATA";
        r.servoStrong.textContent = "--";
        r.urdfStrong.textContent = "-- rad";
        r.fill.style.width = "0%";
        continue;
      }
      const available = finger.available !== false;
      const fault = Boolean(finger.fault);
      const contact = Boolean(finger.contact_detected);
      const servoRaw = finger[sourceField] ?? finger.estimated_position ?? finger.commanded_position;
      const servoAngle = Number(servoRaw);
      const hasAngle = Number.isFinite(servoAngle);
      const jointAngle = hasAngle ? mapJoint(r.entry, servoAngle) : null;

      r.row.classList.toggle("is-off", !available || Boolean(finger.enabled) === false);
      r.row.classList.toggle("is-contact", contact && !fault);
      r.row.classList.toggle("is-fault", fault);

      if (fault) r.status.textContent = "FAULT";
      else if (!available) r.status.textContent = "UNAVAILABLE";
      else if (finger.enabled === false) r.status.textContent = "DISABLED";
      else if (contact) r.status.textContent = "CONTACT";
      else if (estop) r.status.textContent = "E-STOP";
      else r.status.textContent = "TRACKING";

      r.servoStrong.textContent = hasAngle ? fmt(servoAngle, 1, false) + "°" : "--";
      r.urdfStrong.textContent = jointAngle !== null ? fmt(jointAngle, 3, true) + " rad" : "-- rad";
      if (jointAngle !== null) {
        const lo = Number(r.entry.lower_rad ?? -Math.PI);
        const hi = Number(r.entry.upper_rad ?? Math.PI);
        const pct = hi > lo ? clamp(((jointAngle - lo) / (hi - lo)) * 100, 0, 100) : 0;
        r.fill.style.width = pct.toFixed(1) + "%";
      } else {
        r.fill.style.width = "0%";
      }
    }
  }

  function applyTelemetryToScene() {
    const t = state.telemetry;
    const fingersById = new Map();
    if (t && Array.isArray(t.fingers)) {
      for (const f of t.fingers) fingersById.set(Number(f.finger_id ?? f.id), f);
    }
    const sourceField = state.mapping.state_source_field || "commanded_position";
    for (const meta of PLACEHOLDER_FINGERS) {
      const model = state.fingers.get(meta.id);
      if (!model) continue;
      const finger = fingersById.get(meta.id);
      const entry = findMappingForFinger(meta.id);
      if (finger && entry) {
        const servoRaw = finger[sourceField] ?? finger.estimated_position ?? finger.commanded_position;
        const servoAngle = Number(servoRaw);
        if (Number.isFinite(servoAngle)) {
          const jointAngle = mapJoint(entry, servoAngle);
          // URDF +y maps to Three -z, so rotation about Three +z is -jointAngle.
          state.targetRot.set(meta.id, -jointAngle);
        }
      }
      const fault = Boolean(finger && finger.fault);
      const contact = Boolean(finger && finger.contact_detected && !fault);
      const unavailable = !finger || finger.available === false;
      const mat = model.material;
      if (fault) {
        mat.emissive.setHex(0xb42318);
        mat.emissiveIntensity = 0.85;
      } else if (contact) {
        mat.emissive.setHex(0xb45309);
        mat.emissiveIntensity = 0.7;
      } else if (unavailable) {
        mat.emissive.setHex(0x9aa4ae);
        mat.emissiveIntensity = 0.05;
      } else {
        mat.emissive.setHex(meta.hex);
        mat.emissiveIntensity = 0.12;
      }
    }
  }

  // --------------------------------------------------------------- WebSocket -
  function handleMessage(msg) {
    if (!msg || typeof msg !== "object") return;
    if (msg.type === "hello" && msg.data) {
      const dev = msg.data.device;
      if (dev && typeof dev.simulated === "boolean") {
        state.simulated = dev.simulated;
      }
      updateTopChips();
      return;
    }
    if (msg.type === "telemetry" && msg.data && typeof msg.data === "object") {
      state.telemetry = msg.data;
      state.telemetryAt = performance.now();
      if (typeof msg.data.simulated === "boolean") state.simulated = msg.data.simulated;
      if (state.wsStatus !== "open") setConnection("open", "CONNECTED");
      applyTelemetryToHud();
      applyTelemetryToScene();
      updateTopChips();
      $("last-update").textContent = new Date().toLocaleTimeString();
      return;
    }
    if (msg.type === "device_status" && msg.data) {
      if (typeof msg.data.simulated === "boolean") state.simulated = msg.data.simulated;
      updateTopChips();
    }
  }

  function connect() {
    if (state.ws && (state.ws.readyState === WebSocket.OPEN || state.ws.readyState === WebSocket.CONNECTING)) return;
    const proto = window.location.protocol === "https:" ? "wss" : "ws";
    const url = `${proto}://${window.location.host}/ws/twin`;
    setConnection("connecting", "CONNECTING");
    let ws;
    try {
      ws = new WebSocket(url);
    } catch (err) {
      setConnection("closed", "WS ERROR");
      scheduleReconnect();
      return;
    }
    state.ws = ws;
    ws.onopen = () => {
      if (state.ws !== ws) return;
      setConnection("open", "CONNECTED");
    };
    ws.onmessage = (ev) => {
      if (state.ws !== ws) return;
      try {
        handleMessage(JSON.parse(ev.data));
      } catch (err) {
        // Ignore malformed frames; never crash the viewer.
      }
    };
    ws.onclose = () => {
      if (state.ws !== ws) return;
      setConnection("reconnecting", "RECONNECTING");
      scheduleReconnect();
    };
    ws.onerror = () => {
      try { ws.close(); } catch (err) { /* ignore */ }
    };
  }

  function scheduleReconnect() {
    if (state.reconnectTimer) return;
    state.reconnectTimer = window.setTimeout(() => {
      state.reconnectTimer = null;
      connect();
    }, 1500);
  }

  // ------------------------------------------------------------------ Three --
  let scene;
  let camera;
  let renderer;

  function initScene() {
    if (!window.THREE) {
      const fatal = $("fatal");
      fatal.textContent = "Three.js failed to load. Expected vendor file /twin/three.min.js. The browser twin is an optional viewer; the ROS 2 bridge and dashboard are unaffected.";
      fatal.classList.remove("hidden");
      return false;
    }
    const canvas = $("twin-canvas");
    renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(window.innerWidth, window.innerHeight, false);
    renderer.outputColorSpace = THREE.SRGBColorSpace;

    scene = new THREE.Scene();
    camera = new THREE.PerspectiveCamera(34, window.innerWidth / window.innerHeight, 0.005, 10);

    const hemi = new THREE.HemisphereLight(0xffffff, 0xd6dde4, 1.7);
    scene.add(hemi);
    const key = new THREE.DirectionalLight(0xffffff, 2.0);
    key.position.set(0.32, 0.55, 0.36);
    scene.add(key);
    const fill = new THREE.DirectionalLight(0xdfe8f2, 0.7);
    fill.position.set(-0.3, 0.2, -0.4);
    scene.add(fill);

    const grid = new THREE.GridHelper(0.62, 26, 0xbfc8d1, 0xdde2e7);
    grid.position.set(0.03, -0.036, 0);
    if (Array.isArray(grid.material)) {
      grid.material.forEach((m) => { m.transparent = true; m.opacity = 0.8; });
    } else {
      grid.material.transparent = true;
      grid.material.opacity = 0.8;
    }
    scene.add(grid);

    buildHandModel();
    bindPointerControls(canvas);
    window.addEventListener("resize", onResize);
    updateCamera();
    return true;
  }

  function addBox(group, center, size, material) {
    const geo = new THREE.BoxGeometry(size[0], size[1], size[2]);
    const mesh = new THREE.Mesh(geo, material);
    mesh.position.set(center[0], center[1], center[2]);
    group.add(mesh);
    return mesh;
  }

  function buildHandModel() {
    const palmMat = new THREE.MeshStandardMaterial({ color: 0x8d99a6, metalness: 0.35, roughness: 0.5 });
    const darkMat = new THREE.MeshStandardMaterial({ color: 0x4c5661, metalness: 0.45, roughness: 0.45 });
    const metalMat = new THREE.MeshStandardMaterial({ color: 0xc2c9d1, metalness: 0.7, roughness: 0.35 });

    // Palm at URDF (-0.005, 0, 0), size 0.086 x 0.024 x 0.10 -> Three (x, y=up, z=-y_left)
    const palm = addBox(scene, [-0.005, 0, 0], [0.086, 0.024, 0.10], palmMat);
    palm.name = "placeholder_palm";
    addBox(scene, [-0.064, 0, 0], [0.040, 0.030, 0.060], darkMat);

    const plateGeo = new THREE.CylinderGeometry(0.052, 0.056, 0.004, 56);
    const plateMat = new THREE.MeshStandardMaterial({ color: 0x5b6774, metalness: 0.5, roughness: 0.45 });
    const plate = new THREE.Mesh(plateGeo, plateMat);
    plate.position.set(-0.005, -0.020, 0);
    scene.add(plate);

    const ringGeo = new THREE.RingGeometry(0.057, 0.060, 64);
    const ringMat = new THREE.MeshBasicMaterial({ color: 0x0b5cab, transparent: true, opacity: 0.45, side: THREE.DoubleSide });
    const ring = new THREE.Mesh(ringGeo, ringMat);
    ring.rotation.x = -Math.PI / 2;
    ring.position.set(-0.005, -0.0178, 0);
    scene.add(ring);

    for (const meta of PLACEHOLDER_FINGERS) {
      const origin = toThree(meta.origin);
      const joint = new THREE.Group();
      joint.position.set(origin[0], origin[1], origin[2]);
      const material = new THREE.MeshStandardMaterial({
        color: meta.hex,
        metalness: 0.35,
        roughness: 0.34,
        emissive: meta.hex,
        emissiveIntensity: 0.12,
      });
      for (const seg of meta.segments) {
        const c = toThree(seg.center);
        addBox(joint, c, [seg.size[0], seg.size[2], seg.size[1]], material);
      }
      const hingeGeo = new THREE.CylinderGeometry(0.0075, 0.0075, 0.021, 22);
      const hinge = new THREE.Mesh(hingeGeo, darkMat);
      hinge.rotation.x = Math.PI / 2;
      joint.add(hinge);
      const capGeo = new THREE.CylinderGeometry(0.0032, 0.0032, 0.026, 16);
      const cap = new THREE.Mesh(capGeo, metalMat);
      cap.rotation.x = Math.PI / 2;
      joint.add(cap);

      scene.add(joint);
      state.fingers.set(meta.id, { group: joint, material, meta });
      state.targetRot.set(meta.id, 0);
    }
  }

  function updateCamera() {
    const o = state.orbit;
    const ce = Math.cos(o.elevation);
    camera.position.set(
      o.target[0] + o.distance * ce * Math.cos(o.azimuth),
      o.target[1] + o.distance * Math.sin(o.elevation),
      o.target[2] + o.distance * ce * Math.sin(o.azimuth)
    );
    camera.lookAt(o.target[0], o.target[1], o.target[2]);
  }

  function onResize() {
    if (!renderer || !camera) return;
    const w = window.innerWidth;
    const h = window.innerHeight;
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(w, h, false);
  }

  function resetView() {
    state.orbit.azimuth = 0.82;
    state.orbit.elevation = 0.38;
    state.orbit.distance = 0.40;
    updateCamera();
  }

  function bindPointerControls(canvas) {
    canvas.addEventListener("pointerdown", (ev) => {
      canvas.setPointerCapture(ev.pointerId);
      state.pointers.set(ev.pointerId, { x: ev.clientX, y: ev.clientY });
      if (state.pointers.size === 1) {
        state.drag = { x: ev.clientX, y: ev.clientY, azimuth: state.orbit.azimuth, elevation: state.orbit.elevation };
      } else if (state.pointers.size === 2) {
        const pts = Array.from(state.pointers.values());
        state.pinch = Math.hypot(pts[0].x - pts[1].x, pts[0].y - pts[1].y);
      }
      state.drag && (state.drag.moved = false);
    });
    canvas.addEventListener("pointermove", (ev) => {
      if (!state.pointers.has(ev.pointerId)) return;
      state.pointers.set(ev.pointerId, { x: ev.clientX, y: ev.clientY });
      if (state.pointers.size === 2 && state.pinch) {
        const pts = Array.from(state.pointers.values());
        const dist = Math.hypot(pts[0].x - pts[1].x, pts[0].y - pts[1].y);
        state.orbit.distance = clamp(state.orbit.distance * (state.pinch / Math.max(dist, 1)), 0.18, 0.9);
        state.pinch = dist;
        updateCamera();
        return;
      }
      if (!state.drag) return;
      const dx = ev.clientX - state.drag.x;
      const dy = ev.clientY - state.drag.y;
      if (Math.abs(dx) + Math.abs(dy) > 3) state.drag.moved = true;
      state.orbit.azimuth = state.drag.azimuth - dx * 0.006;
      state.orbit.elevation = clamp(state.drag.elevation + dy * 0.005, 0.06, 1.32);
      updateCamera();
    });
    const release = (ev) => {
      state.pointers.delete(ev.pointerId);
      if (state.pointers.size < 2) state.pinch = null;
      if (state.pointers.size === 0) state.drag = null;
    };
    canvas.addEventListener("pointerup", release);
    canvas.addEventListener("pointercancel", release);
    canvas.addEventListener("wheel", (ev) => {
      ev.preventDefault();
      state.orbit.distance = clamp(state.orbit.distance * (1 + Math.sign(ev.deltaY) * 0.08), 0.18, 0.9);
      updateCamera();
    }, { passive: false });
    canvas.addEventListener("dblclick", resetView);
  }

  function animate(now) {
    window.requestAnimationFrame(animate);
    const dt = Math.min(0.05, Math.max(0.001, (now - state.lastFrame) / 1000 || 0.016));
    state.lastFrame = now;
    const k = Math.min(1, dt * 14);
    for (const [id, model] of state.fingers) {
      const target = state.targetRot.get(id) ?? 0;
      model.group.rotation.z += (target - model.group.rotation.z) * k;
    }
    if (renderer && scene && camera) renderer.render(scene, camera);
  }

  function watchdog() {
    window.setInterval(() => {
      const open = state.ws && state.ws.readyState === WebSocket.OPEN;
      if (!open) return;
      if (state.telemetryAt && performance.now() - state.telemetryAt > 3000) {
        if (state.wsStatus !== "stale") setConnection("stale", "STALE TELEMETRY");
      }
    }, 500);
  }

  // ------------------------------------------------------------------- Boot --
  async function loadMapping() {
    try {
      const res = await fetch("/api/twin/mapping", { cache: "no-store" });
      if (!res.ok) throw new Error("HTTP " + res.status);
      const payload = await res.json();
      if (payload && payload.mapping && Array.isArray(payload.mapping.joints)) {
        state.mapping = payload.mapping;
        state.mappingSource = payload.source ? String(payload.source).split(/[\\/]/).slice(-1)[0] : "joint_mapping.yaml";
        state.urdfSource = String(payload.mapping.robot_description || state.urdfSource).split(/[\\/]/).slice(-1)[0];
        if (typeof payload.simulated === "boolean") state.simulated = payload.simulated;
        return;
      }
    } catch (err) {
      // Keep embedded fallback mapping when served as a plain static file.
    }
    state.mappingSource = "embedded fallback (backend API unavailable)";
  }

  async function boot() {
    await loadMapping();
    buildJointRows();
    $("mapping-source").textContent = state.mappingSource;
    $("urdf-source").textContent = state.urdfSource;
    updateTopChips();
    applyTelemetryToHud();
    const ok = initScene();
    if (ok) {
      state.lastFrame = performance.now();
      window.requestAnimationFrame(animate);
    }
    connect();
    watchdog();
  }

  boot();
})();
