/* Browser-based URDF digital twin viewer.
 *
 * Connects to the backend's read-only /ws/twin telemetry feed, loads either
 * the built-in placeholder URDF or any user-imported URDF + STL/OBJ meshes
 * via /api/twin/urdf and /api/twin/mapping, and animates arbitrary URDF
 * kinematic joint trees directly in Three.js.
 */
(() => {
  "use strict";

  const DEG_TO_RAD = Math.PI / 180;
  const FINGER_COLORS = [0x0e7490, 0x15803d, 0xb45309, 0x6d28d9, 0x1d4ed8];
  const FINGER_CSS = ["#0e7490", "#15803d", "#b45309", "#6d28d9", "#1d4ed8"];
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

  const state = {
    mapping: FALLBACK_MAPPING,
    mappingSource: "embedded fallback",
    urdfSource: "robot_description/urdf/modular_hand.urdf",
    urdfXml: null,
    summary: null,
    imported: false,
    telemetry: null,
    telemetryAt: 0,
    simulated: null,
    rows: new Map(),
    ws: null,
    wsStatus: "connecting",
    reconnectTimer: null,
    urdfGroup: null,
    gridHelper: null,
    joints: new Map(), // joint_name -> { group, baseQuat, axis, currentAngle, targetAngle, materials, fingerId }
    fingerRoots: new Map(), // finger_id -> top-level Three.Group under base_link (includes finger_base_*)
    lastFrame: 0,
    orbit: { target: [0.035, 0.0, 0.0], azimuth: 0.82, elevation: 0.38, distance: 0.40 },
    defaultOrbit: { target: [0.035, 0.0, 0.0], azimuth: 0.82, elevation: 0.38, distance: 0.40 },
    pointers: new Map(),
    drag: null,
    selectedUrdfFile: null,
    selectedMeshFiles: [],
  };

  const $ = (id) => document.getElementById(id);
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

  function parseVec(text, fallback) {
    if (!text) return fallback.slice();
    const parts = String(text).trim().split(/[\s,]+/).filter(Boolean).map(Number);
    if (parts.length !== fallback.length || parts.some((n) => !Number.isFinite(n))) return fallback.slice();
    return parts;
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

  // ------------------------------------------------------- STL / OBJ Loaders -
  function parseStlGeometry(buffer) {
    if (!buffer || buffer.byteLength < 15) return null;
    const view = new DataView(buffer);
    let isBinary = false;
    if (buffer.byteLength >= 84) {
      const triCount = view.getUint32(80, true);
      if (84 + triCount * 50 === buffer.byteLength) isBinary = true;
    }
    const positions = [];
    const normals = [];
    if (isBinary) {
      const triCount = view.getUint32(80, true);
      let off = 84;
      for (let i = 0; i < triCount; i++) {
        const nx = view.getFloat32(off, true);
        const ny = view.getFloat32(off + 4, true);
        const nz = view.getFloat32(off + 8, true);
        for (let v = 0; v < 3; v++) {
          const vo = off + 12 + v * 12;
          positions.push(view.getFloat32(vo, true), view.getFloat32(vo + 4, true), view.getFloat32(vo + 8, true));
          normals.push(nx, ny, nz);
        }
        off += 50;
      }
    } else {
      const text = new TextDecoder("utf-8", { fatal: false }).decode(buffer);
      const regex = /vertex\s+([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)\s+([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)\s+([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)/g;
      let match;
      while ((match = regex.exec(text)) !== null) {
        positions.push(Number(match[1]), Number(match[2]), Number(match[3]));
      }
    }
    if (positions.length < 9) return null;
    const geo = new THREE.BufferGeometry();
    geo.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
    if (normals.length === positions.length) {
      geo.setAttribute("normal", new THREE.Float32BufferAttribute(normals, 3));
    } else {
      geo.computeVertexNormals();
    }
    return geo;
  }

  function parseObjGeometry(text) {
    const verts = [];
    const positions = [];
    const lines = String(text || "").split(/\r?\n/);
    for (const raw of lines) {
      const line = raw.trim();
      if (!line || line.startsWith("#")) continue;
      const parts = line.split(/\s+/);
      if (parts[0] === "v" && parts.length >= 4) {
        verts.push([Number(parts[1]), Number(parts[2]), Number(parts[3])]);
      } else if (parts[0] === "f" && parts.length >= 4) {
        const idxs = [];
        for (let i = 1; i < parts.length; i++) {
          const rawIdx = parseInt(parts[i].split("/")[0], 10);
          if (!Number.isFinite(rawIdx)) continue;
          const idx = rawIdx < 0 ? verts.length + rawIdx : rawIdx - 1;
          if (idx >= 0 && idx < verts.length) idxs.push(idx);
        }
        for (let i = 1; i + 1 < idxs.length; i++) {
          for (const k of [idxs[0], idxs[i], idxs[i + 1]]) {
            const p = verts[k];
            positions.push(p[0], p[1], p[2]);
          }
        }
      }
    }
    if (positions.length < 9) return null;
    const geo = new THREE.BufferGeometry();
    geo.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
    geo.computeVertexNormals();
    return geo;
  }

  function resolveMeshUrl(rawFilename) {
    const clean = String(rawFilename || "").trim().replace(/\\/g, "/");
    if (!clean) return null;
    const base = clean.split("/").pop();
    if (state.summary && Array.isArray(state.summary.meshes)) {
      const entry = state.summary.meshes.find((m) => m.filename && m.filename.toLowerCase() === base.toLowerCase());
      if (entry && entry.url) return entry.url;
    }
    return state.imported ? `/twin/description/imported/meshes/${encodeURIComponent(base)}` : `/twin/description/meshes/${encodeURIComponent(base)}`;
  }

  async function loadMeshGeometry(url, ext) {
    const res = await fetch(url, { cache: "no-store" });
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    if (ext === ".obj") {
      return parseObjGeometry(await res.text());
    }
    if (ext === ".stl") {
      return parseStlGeometry(await res.arrayBuffer());
    }
    return null;
  }

  // ------------------------------------------------------------------ UI ----
  function setConnection(status, label) {
    state.wsStatus = status;
    const chip = $("conn-chip");
    if (!chip) return;
    chip.dataset.state = status;
    chip.textContent = label || status.toUpperCase();
  }

  function updateTopChips() {
    const sim = state.simulated;
    const sourceChip = $("source-chip");
    if (sourceChip) {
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
    }
    const t = state.telemetry;
    const modeChip = $("mode-chip");
    if (modeChip) {
      modeChip.textContent = t && t.mode ? "MODE " + String(t.mode).toUpperCase() : "MODE --";
      modeChip.className = "chip" + (t && t.mode === "SAFE" ? " chip-sim" : " chip-muted");
    }
    const estop = Boolean(t && t.estop);
    const estopChip = $("estop-chip");
    if (estopChip) estopChip.classList.toggle("hidden", !estop);
    const colChip = $("collision-chip");
    if (colChip) {
      const enabled = Boolean(t && t.collision_avoidance_enabled === true);
      const fingers = t && Array.isArray(t.fingers) ? t.fingers : [];
      const avoiding = fingers.some((f) => f && f.collision_avoided);
      const minClr = t ? Number(t.min_finger_clearance_mm) : NaN;
      if (!enabled) {
        colChip.textContent = "COLLISION GUARD OFF";
        colChip.className = "chip chip-muted";
      } else if (avoiding) {
        colChip.textContent = Number.isFinite(minClr) && minClr < 900
          ? `AVOIDING (${fmt(minClr, 1, false)} mm)`
          : "AVOIDING COLLISION";
        colChip.className = "chip chip-avoid";
      } else if (Number.isFinite(minClr) && minClr < 900) {
        colChip.textContent = `CLEARANCE ${fmt(minClr, 1, false)} mm`;
        colChip.className = "chip chip-hw";
      } else {
        colChip.textContent = "CLEARANCE --";
        colChip.className = "chip chip-muted";
      }
    }
    const banner = $("estop-banner");
    if (banner) {
      banner.classList.toggle("hidden", !estop);
      if (estop && $("estop-reason")) {
        $("estop-reason").textContent = t.estop_reason ? "(" + t.estop_reason + ")" : "";
      }
    }
  }

  function updateModelInfoPanel() {
    const s = state.summary;
    const isImported = Boolean(state.imported);
    const card = $("placeholder-card");
    const badgeTitle = $("model-badge-title");
    const badgeDesc = $("model-badge-desc");
    const brandSub = $("brand-sub");
    if (card) card.classList.toggle("is-imported", isImported);
    if (badgeTitle) badgeTitle.textContent = isImported ? "Imported URDF model" : "Placeholder model";
    if (badgeDesc) {
      badgeDesc.innerHTML = isImported
        ? `Rendering imported URDF <code>${s ? s.robot_name : "robot"}</code> from <code>active.urdf</code>. Joint targets follow open-loop controller telemetry.`
        : `This view draws the built-in placeholder URDF (<code>modular_hand.urdf</code>). Import your real CAD <code>.urdf</code> and <code>.stl/.obj</code> meshes below to render it directly.`;
    }
    if (brandSub) brandSub.textContent = isImported ? "Read-only imported URDF" : "Read-only placeholder URDF";
    if ($("mapping-source")) $("mapping-source").textContent = state.mappingSource;
    if ($("urdf-source")) $("urdf-source").textContent = state.urdfSource;
    if (s) {
      if ($("urdf-robot")) $("urdf-robot").textContent = s.robot_name || "robot";
      if ($("urdf-counts")) $("urdf-counts").textContent = `${s.link_count}L / ${s.movable_joint_count}M (${s.fixed_joint_count}F)`;
      if ($("urdf-meshes")) {
        if (!s.uses_meshes) $("urdf-meshes").textContent = `${s.primitive_visual_count} primitives`;
        else if (s.missing_meshes && s.missing_meshes.length) $("urdf-meshes").textContent = `${s.resolved_meshes.length}/${s.meshes.length} (${s.missing_meshes.length} missing)`;
        else $("urdf-meshes").textContent = `${s.resolved_meshes.length} loaded`;
      }
    }
  }

  function buildJointRows() {
    const list = $("joint-list");
    if (!list) return;
    list.innerHTML = "";
    state.rows.clear();
    const joints = Array.isArray(state.mapping.joints) ? state.mapping.joints.slice() : [];
    joints.sort((a, b) => Number(a.finger_id) - Number(b.finger_id));
    if ($("joint-count")) $("joint-count").textContent = joints.length + " joints";

    for (const entry of joints) {
      const fIdx = Math.max(0, Math.min(4, Number(entry.finger_id) - 1));
      const color = FINGER_CSS[fIdx] || "#0b5cab";
      const row = document.createElement("div");
      row.className = "joint-row";
      row.style.setProperty("--finger-color", color);

      const top = document.createElement("div");
      top.className = "joint-top";
      const name = document.createElement("span");
      name.className = "joint-name";
      name.textContent = joints.length > 5 && entry.finger_name
        ? `${capitalize(entry.finger_name)} · ${entry.joint_name}`
        : capitalize(entry.finger_name || entry.joint_name);
      name.title = `${entry.joint_name} (finger ${entry.finger_id})`;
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
    if (t && Array.isArray(t.fingers)) {
      for (const f of t.fingers) fingersById.set(Number(f.finger_id ?? f.id), f);
    }
    const estop = Boolean(t && t.estop);
    const sourceField = state.mapping.state_source_field || "commanded_position";
    const minClrEl = $("min-clearance");
    if (minClrEl) {
      const minClr = t ? Number(t.min_finger_clearance_mm) : NaN;
      minClrEl.textContent = Number.isFinite(minClr) && minClr < 900 ? `${fmt(minClr, 2, false)} mm` : "--";
    }

    for (const r of state.rows.values()) {
      const finger = fingersById.get(Number(r.entry.finger_id));
      r.row.classList.remove("is-avoiding", "is-contact", "is-fault", "is-off");
      if (!finger) {
        r.status.textContent = "NO DATA";
        r.servoStrong.textContent = "--";
        r.urdfStrong.textContent = "-- rad";
        r.fill.style.width = "0%";
        continue;
      }
      const available = finger.available !== false;
      const fault = Boolean(finger.fault);
      const avoiding = Boolean(finger.collision_avoided);
      const contact = Boolean(finger.contact_detected);
      const servoRaw = finger[sourceField] ?? finger.estimated_position ?? finger.commanded_position;
      const servoAngle = Number(servoRaw);
      const hasAngle = Number.isFinite(servoAngle);
      const jointAngle = hasAngle ? mapJoint(r.entry, servoAngle) : null;

      r.row.classList.toggle("is-off", !available || Boolean(finger.enabled) === false);
      r.row.classList.toggle("is-avoiding", avoiding && !fault);
      r.row.classList.toggle("is-contact", contact && !fault && !avoiding);
      r.row.classList.toggle("is-fault", fault);

      if (fault) r.status.textContent = "FAULT";
      else if (!available) r.status.textContent = "DETACHED";
      else if (finger.enabled === false) r.status.textContent = "DISABLED";
      else if (avoiding) {
        const peers = Array.isArray(finger.colliding_with) && finger.colliding_with.length
          ? " S" + finger.colliding_with.join(",")
          : "";
        r.status.textContent = `AVOIDING${peers}`;
      }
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
    const jointsList = Array.isArray(state.mapping.joints) ? state.mapping.joints : [];

    for (const entry of jointsList) {
      const model = state.joints.get(entry.joint_name);
      if (!model) continue;
      const finger = fingersById.get(Number(entry.finger_id));
      if (finger) {
        const servoRaw = finger[sourceField] ?? finger.estimated_position ?? finger.commanded_position;
        const servoAngle = Number(servoRaw);
        if (Number.isFinite(servoAngle)) {
          model.targetAngle = mapJoint(entry, servoAngle);
        }
      }
      const fault = Boolean(finger && finger.fault);
      const avoiding = Boolean(finger && finger.collision_avoided && !fault);
      const contact = Boolean(finger && finger.contact_detected && !fault);
      const unavailable = !finger || finger.available === false;
      for (const mInfo of model.materials) {
        const mat = mInfo.material;
        if (fault) {
          mat.emissive.setHex(0xb42318);
          mat.emissiveIntensity = 0.85;
        } else if (avoiding) {
          mat.emissive.setHex(0x1d4ed8);
          mat.emissiveIntensity = 0.55;
        } else if (contact) {
          mat.emissive.setHex(0xb45309);
          mat.emissiveIntensity = 0.70;
        } else if (unavailable) {
          mat.emissive.setHex(0x9aa4ae);
          mat.emissiveIntensity = 0.04;
        } else {
          mat.emissive.setHex(mInfo.baseHex);
          mat.emissiveIntensity = 0.10;
        }
      }
    }

    // Hide the entire finger (including its finger_base_* mount) when unavailable / limit switch not detected.
    if (state.fingerRoots && state.fingerRoots.size) {
      for (const [fingerId, rootGroup] of state.fingerRoots) {
        const finger = fingersById.get(Number(fingerId));
        rootGroup.visible = Boolean(finger && finger.available !== false);
      }
    }
  }

  // --------------------------------------------------------------- WebSocket -
  function handleMessage(msg) {
    if (!msg || typeof msg !== "object") return;
    if (msg.type === "hello" && msg.data) {
      const dev = msg.data.device;
      if (dev && typeof dev.simulated === "boolean") state.simulated = dev.simulated;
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
      if ($("last-update")) $("last-update").textContent = new Date().toLocaleTimeString();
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
    } catch (_err) {
      setConnection("closed", "WS ERROR");
      scheduleReconnect();
      return;
    }
    state.ws = ws;
    ws.onopen = () => { if (state.ws === ws) setConnection("open", "CONNECTED"); };
    ws.onmessage = (ev) => {
      if (state.ws !== ws) return;
      try { handleMessage(JSON.parse(ev.data)); } catch (_err) { /* ignore */ }
    };
    ws.onclose = () => {
      if (state.ws !== ws) return;
      setConnection("reconnecting", "RECONNECTING");
      scheduleReconnect();
    };
    ws.onerror = () => { try { ws.close(); } catch (_err) { /* ignore */ } };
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

  function clearUrdfScene() {
    state.joints.clear();
    if (state.urdfGroup && scene) {
      scene.remove(state.urdfGroup);
      state.urdfGroup = null;
    }
  }

  function frameModelBounds(rootGroup) {
    if (!rootGroup) return;
    rootGroup.updateMatrixWorld(true);
    const box = new THREE.Box3().setFromObject(rootGroup);
    if (box.isEmpty()) return;
    const center = new THREE.Vector3();
    const size = new THREE.Vector3();
    box.getCenter(center);
    box.getSize(size);
    const maxDim = Math.max(size.x, size.y, size.z, 0.08);
    const dist = clamp(maxDim * 3.0, 0.22, 3.0);
    state.defaultOrbit = {
      target: [center.x, center.y, center.z],
      azimuth: 0.82,
      elevation: 0.38,
      distance: dist,
    };
    state.orbit = { ...state.defaultOrbit, target: [...state.defaultOrbit.target] };
    if (state.gridHelper) {
      state.gridHelper.position.set(center.x, box.min.y - 0.01, center.z);
    }
    updateCamera();
  }

  async function buildUrdfFromXml(xmlText) {
    if (!scene || !xmlText) return;
    clearUrdfScene();

    const doc = new DOMParser().parseFromString(xmlText, "application/xml");
    const robot = doc.querySelector("robot");
    if (!robot) return;

    // Top-level URDF material table.
    const matDefs = new Map();
    for (const matEl of robot.querySelectorAll(":scope > material")) {
      const mname = matEl.getAttribute("name");
      const colEl = matEl.querySelector("color");
      if (mname && colEl) {
        const rgba = parseVec(colEl.getAttribute("rgba"), [0.55, 0.62, 0.70, 1.0]);
        matDefs.set(mname, rgba);
      }
    }

    const urdfRoot = new THREE.Group();
    // Convert URDF (x forward, y left, z up) to Three.js (x, y up, z=-y) cleanly.
    urdfRoot.rotation.x = -Math.PI / 2;
    scene.add(urdfRoot);
    state.urdfGroup = urdfRoot;

    const mapByJoint = new Map();
    for (const j of state.mapping.joints || []) mapByJoint.set(j.joint_name, j);

    const linkGroups = new Map();
    const linkDirectMats = new Map();
    const meshPromises = [];

    for (const linkEl of robot.querySelectorAll(":scope > link")) {
      const lname = linkEl.getAttribute("name");
      if (!lname) continue;
      const lGroup = new THREE.Group();
      lGroup.name = lname;
      linkGroups.set(lname, lGroup);
      const mats = [];
      linkDirectMats.set(lname, mats);

      for (const vis of linkEl.querySelectorAll(":scope > visual")) {
        const geomEl = vis.querySelector(":scope > geometry");
        if (!geomEl) continue;
        const originEl = vis.querySelector(":scope > origin");
        const xyz = parseVec(originEl ? originEl.getAttribute("xyz") : null, [0, 0, 0]);
        const rpy = parseVec(originEl ? originEl.getAttribute("rpy") : null, [0, 0, 0]);

        let rgba = [0.48, 0.55, 0.63, 1.0];
        const visMatEl = vis.querySelector(":scope > material");
        if (visMatEl) {
          const inlineCol = visMatEl.querySelector("color");
          const mref = visMatEl.getAttribute("name");
          if (inlineCol) rgba = parseVec(inlineCol.getAttribute("rgba"), rgba);
          else if (mref && matDefs.has(mref)) rgba = matDefs.get(mref);
        }
        const threeColor = new THREE.Color(rgba[0], rgba[1], rgba[2]);
        const baseHex = threeColor.getHex();
        const material = new THREE.MeshStandardMaterial({
          color: threeColor,
          metalness: 0.35,
          roughness: 0.42,
          emissive: baseHex,
          emissiveIntensity: 0.08,
          transparent: rgba[3] < 0.99,
          opacity: rgba[3],
        });
        mats.push({ material, baseHex });

        const visGroup = new THREE.Group();
        visGroup.position.set(xyz[0], xyz[1], xyz[2]);
        visGroup.setRotationFromEuler(new THREE.Euler(rpy[0], rpy[1], rpy[2], "ZYX"));

        const boxEl = geomEl.querySelector("box");
        const cylEl = geomEl.querySelector("cylinder");
        const sphEl = geomEl.querySelector("sphere");
        const meshEl = geomEl.querySelector("mesh");

        if (boxEl) {
          const sz = parseVec(boxEl.getAttribute("size"), [0.02, 0.02, 0.02]);
          const mesh = new THREE.Mesh(new THREE.BoxGeometry(sz[0], sz[1], sz[2]), material);
          visGroup.add(mesh);
        } else if (cylEl) {
          const r = Number(cylEl.getAttribute("radius") || 0.01);
          const l = Number(cylEl.getAttribute("length") || 0.03);
          const mesh = new THREE.Mesh(new THREE.CylinderGeometry(r, r, l, 24), material);
          mesh.rotation.x = Math.PI / 2; // URDF cylinder aligns with Z; Three aligns with Y
          visGroup.add(mesh);
        } else if (sphEl) {
          const r = Number(sphEl.getAttribute("radius") || 0.01);
          const mesh = new THREE.Mesh(new THREE.SphereGeometry(r, 20, 16), material);
          visGroup.add(mesh);
        } else if (meshEl) {
          const rawFile = meshEl.getAttribute("filename") || "";
          const scale = parseVec(meshEl.getAttribute("scale"), [1, 1, 1]);
          visGroup.scale.set(scale[0], scale[1], scale[2]);
          const ext = (rawFile.split(".").pop() ? "." + rawFile.split(".").pop().toLowerCase() : "");
          const url = resolveMeshUrl(rawFile);
          if (url && (ext === ".stl" || ext === ".obj")) {
            meshPromises.push(
              loadMeshGeometry(url, ext)
                .then((geo) => {
                  if (geo) visGroup.add(new THREE.Mesh(geo, material));
                })
                .catch(() => {
                  const wire = new THREE.Mesh(
                    new THREE.BoxGeometry(0.018, 0.018, 0.018),
                    new THREE.MeshBasicMaterial({ color: 0xb45309, wireframe: true })
                  );
                  visGroup.add(wire);
                })
            );
          } else {
            const wire = new THREE.Mesh(
              new THREE.BoxGeometry(0.018, 0.018, 0.018),
              new THREE.MeshBasicMaterial({ color: 0xb45309, wireframe: true })
            );
            visGroup.add(wire);
          }
        }
        lGroup.add(visGroup);
      }
    }

    const usesMeshes = Boolean(robot.querySelector("mesh"));
    const childNames = new Set();
    const jointNodes = [];
    for (const jEl of robot.querySelectorAll(":scope > joint")) {
      const jname = jEl.getAttribute("name");
      const jtype = (jEl.getAttribute("type") || "fixed").toLowerCase();
      const parentEl = jEl.querySelector(":scope > parent");
      const childEl = jEl.querySelector(":scope > child");
      if (!jname || !parentEl || !childEl) continue;
      const pname = parentEl.getAttribute("link");
      const cname = childEl.getAttribute("link");
      const pGroup = linkGroups.get(pname);
      const cGroup = linkGroups.get(cname);
      if (!pGroup || !cGroup) continue;

      childNames.add(cname);
      const originEl = jEl.querySelector(":scope > origin");
      const xyz = parseVec(originEl ? originEl.getAttribute("xyz") : null, [0, 0, 0]);
      const rpy = parseVec(originEl ? originEl.getAttribute("rpy") : null, [0, 0, 0]);
      const axisEl = jEl.querySelector(":scope > axis");
      const axisArr = parseVec(axisEl ? axisEl.getAttribute("xyz") : null, [1, 0, 0]);
      const axisVec = new THREE.Vector3(axisArr[0], axisArr[1], axisArr[2]);
      if (axisVec.lengthSq() < 1e-8) axisVec.set(0, 1, 0);
      axisVec.normalize();

      const jGroup = new THREE.Group();
      jGroup.name = jname;
      jGroup.position.set(xyz[0], xyz[1], xyz[2]);
      const baseQuat = new THREE.Quaternion().setFromEuler(new THREE.Euler(rpy[0], rpy[1], rpy[2], "ZYX"));
      jGroup.quaternion.copy(baseQuat);

      if (!usesMeshes && (jtype === "revolute" || jtype === "continuous")) {
        const hingeMat = new THREE.MeshStandardMaterial({ color: 0x4c5661, metalness: 0.45, roughness: 0.45 });
        const hinge = new THREE.Mesh(new THREE.CylinderGeometry(0.0055, 0.0055, 0.016, 16), hingeMat);
        hinge.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), axisVec);
        jGroup.add(hinge);
      }

      jGroup.add(cGroup);
      pGroup.add(jGroup);
      jointNodes.push({ jname, jtype, cname, jGroup, baseQuat, axisVec });
    }

    for (const [lname, lGroup] of linkGroups) {
      if (!childNames.has(lname)) urdfRoot.add(lGroup);
    }

    // Collect materials downstream per mapped joint and map each finger to its root subtree under base_link.
    state.fingerRoots.clear();
    const baseFrameName = (state.mapping && state.mapping.base_frame) || "base_link";
    const baseLinkGroup = linkGroups.get(baseFrameName) || null;
    for (const jn of jointNodes) {
      const mapping = mapByJoint.get(jn.jname);
      if (!mapping) continue;
      const mats = linkDirectMats.get(jn.cname) || [];
      state.joints.set(jn.jname, {
        group: jn.jGroup,
        baseQuat: jn.baseQuat,
        axis: jn.axisVec,
        currentAngle: 0,
        targetAngle: 0,
        materials: mats,
        fingerId: mapping.finger_id,
      });
      // Walk up from this joint until its direct parent is base_link (gives base1..base5 -> finger_base_*).
      let cur = jn.jGroup;
      let chosen = null;
      while (cur && cur.parent) {
        if (baseLinkGroup && cur.parent === baseLinkGroup) {
          chosen = cur;
          break;
        }
        if (cur.parent === urdfRoot) {
          break;
        }
        cur = cur.parent;
      }
      if (chosen && !state.fingerRoots.has(Number(mapping.finger_id))) {
        state.fingerRoots.set(Number(mapping.finger_id), chosen);
      }
    }

    if (meshPromises.length) await Promise.all(meshPromises);
    frameModelBounds(urdfRoot);
    applyTelemetryToScene();
  }

  function initScene() {
    if (!window.THREE) {
      const fatal = $("fatal");
      if (fatal) {
        fatal.textContent = "Three.js failed to load. Expected vendor file /twin/three.min.js.";
        fatal.classList.remove("hidden");
      }
      return false;
    }
    const canvas = $("twin-canvas");
    if (!canvas) return false;
    const box = canvas.parentElement || document.body;
    const cw = Math.max(200, (box && box.clientWidth) || window.innerWidth);
    const ch = Math.max(180, (box && box.clientHeight) || window.innerHeight);
    renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(cw, ch, false);
    renderer.outputColorSpace = THREE.SRGBColorSpace;

    scene = new THREE.Scene();
    camera = new THREE.PerspectiveCamera(34, cw / ch, 0.005, 15);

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
    state.gridHelper = grid;
    scene.add(grid);

    bindPointerControls(canvas);
    window.addEventListener("resize", onResize);
    if (window.ResizeObserver && box) {
      new ResizeObserver(() => onResize()).observe(box);
    }
    window.resetTwinView = resetView;
    window.resizeTwinView = onResize;
    updateCamera();
    return true;
  }

  function updateCamera() {
    if (!camera) return;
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
    const canvas = $("twin-canvas");
    const box = canvas && canvas.parentElement;
    const w = Math.max(120, (box && box.clientWidth) || window.innerWidth);
    const h = Math.max(120, (box && box.clientHeight) || window.innerHeight);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(w, h, false);
  }

  function resetView() {
    state.orbit = { ...state.defaultOrbit, target: [...state.defaultOrbit.target] };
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
        state.orbit.distance = clamp(state.orbit.distance * (state.pinch / Math.max(dist, 1)), 0.10, 2.8);
        state.pinch = dist;
        updateCamera();
        return;
      }
      if (!state.drag) return;
      const dx = ev.clientX - state.drag.x;
      const dy = ev.clientY - state.drag.y;
      if (Math.abs(dx) + Math.abs(dy) > 3) state.drag.moved = true;
      state.orbit.azimuth = state.drag.azimuth - dx * 0.006;
      state.orbit.elevation = clamp(state.drag.elevation + dy * 0.005, -0.4, 1.45);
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
      state.orbit.distance = clamp(state.orbit.distance * (1 + Math.sign(ev.deltaY) * 0.08), 0.10, 2.8);
      updateCamera();
    }, { passive: false });
    canvas.addEventListener("dblclick", resetView);
  }

  function animate(now) {
    window.requestAnimationFrame(animate);
    const dt = Math.min(0.05, Math.max(0.001, (now - state.lastFrame) / 1000 || 0.016));
    state.lastFrame = now;
    const k = Math.min(1, dt * 14);
    const qDelta = new THREE.Quaternion();
    for (const model of state.joints.values()) {
      model.currentAngle += (model.targetAngle - model.currentAngle) * k;
      qDelta.setFromAxisAngle(model.axis, model.currentAngle);
      model.group.quaternion.copy(model.baseQuat).multiply(qDelta);
    }
    if (renderer && scene && camera) renderer.render(scene, camera);
  }

  // ----------------------------------------------------------- URDF Import ---
  function bufferToBase64(buf) {
    const bytes = new Uint8Array(buf);
    let binary = "";
    const chunk = 0x8000;
    for (let i = 0; i < bytes.length; i += chunk) {
      binary += String.fromCharCode(...bytes.subarray(i, i + chunk));
    }
    return btoa(binary);
  }

  function bindImportControls() {
    const urdfInput = $("urdf-file-input");
    const meshInput = $("mesh-files-input");
    const btnPickUrdf = $("btn-pick-urdf");
    const btnPickMeshes = $("btn-pick-meshes");
    const btnImport = $("btn-import-urdf");
    const btnReset = $("btn-reset-urdf");
    const note = $("import-files-note");
    const status = $("import-status");

    if (!urdfInput || !btnImport) return;
    const refreshNote = () => {
      const parts = [];
      if (state.selectedUrdfFile) parts.push(state.selectedUrdfFile.name);
      if (state.selectedMeshFiles.length) parts.push(`${state.selectedMeshFiles.length} mesh file(s)`);
      note.textContent = parts.length ? parts.join(" + ") : "No files selected yet.";
      btnImport.disabled = !state.selectedUrdfFile;
    };

    btnPickUrdf.addEventListener("click", () => urdfInput.click());
    btnPickMeshes.addEventListener("click", () => meshInput.click());
    urdfInput.addEventListener("change", () => {
      state.selectedUrdfFile = urdfInput.files && urdfInput.files[0] ? urdfInput.files[0] : null;
      status.textContent = "";
      refreshNote();
    });
    meshInput.addEventListener("change", () => {
      state.selectedMeshFiles = meshInput.files ? Array.from(meshInput.files) : [];
      refreshNote();
    });

    btnImport.addEventListener("click", async () => {
      if (!state.selectedUrdfFile) return;
      btnImport.disabled = true;
      status.className = "import-status";
      status.textContent = "Uploading and parsing URDF...";
      try {
        const urdfXml = await state.selectedUrdfFile.text();
        const meshes = [];
        for (const f of state.selectedMeshFiles) {
          meshes.push({ name: f.name, content_b64: bufferToBase64(await f.arrayBuffer()) });
        }
        const res = await fetch("/api/twin/import", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ urdf_xml: urdfXml, meshes }),
        });
        const payload = await res.json();
        if (!res.ok) throw new Error(payload.detail || `HTTP ${res.status}`);
        state.mapping = payload.mapping;
        state.mappingSource = "imported_joint_mapping.yaml";
        state.urdfSource = "imported/active.urdf";
        state.summary = payload.summary || null;
        state.imported = true;
        state.urdfXml = urdfXml;
        updateModelInfoPanel();
        buildJointRows();
        applyTelemetryToHud();
        await buildUrdfFromXml(urdfXml);
        const miss = state.summary && state.summary.missing_meshes && state.summary.missing_meshes.length
          ? ` (missing meshes: ${state.summary.missing_meshes.join(", ")})` : "";
        status.className = "import-status ok";
        status.textContent = `Imported '${state.summary.robot_name}' (${state.summary.movable_joint_count} movable joints)${miss}`;
      } catch (err) {
        status.className = "import-status err";
        status.textContent = String(err.message || err);
      } finally {
        btnImport.disabled = !state.selectedUrdfFile;
      }
    });

    btnReset.addEventListener("click", async () => {
      status.className = "import-status";
      status.textContent = "Resetting to placeholder...";
      try {
        const res = await fetch("/api/twin/reset", { method: "POST" });
        const payload = await res.json();
        if (!res.ok) throw new Error(payload.detail || `HTTP ${res.status}`);
        await loadMapping();
        updateModelInfoPanel();
        buildJointRows();
        applyTelemetryToHud();
        if (state.urdfXml) await buildUrdfFromXml(state.urdfXml);
        status.className = "import-status ok";
        status.textContent = "Restored placeholder modular_hand.urdf.";
      } catch (err) {
        status.className = "import-status err";
        status.textContent = String(err.message || err);
      }
    });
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
      const res = await fetch("/api/twin/urdf", { cache: "no-store" });
      if (res.ok) {
        const payload = await res.json();
        if (payload && payload.mapping && Array.isArray(payload.mapping.joints)) {
          state.mapping = payload.mapping;
          state.imported = Boolean(payload.imported);
          state.mappingSource = state.imported ? "imported_joint_mapping.yaml" : "joint_mapping.yaml";
          state.urdfSource = String(payload.mapping.robot_description || state.urdfSource).split(/[\\/]/).slice(-1)[0];
          state.summary = payload.summary || null;
          state.urdfXml = payload.xml || null;
        }
      }
    } catch (_err) {
      // Fall through to /api/twin/mapping or static fallback.
    }
    try {
      const res = await fetch("/api/twin/mapping", { cache: "no-store" });
      if (!res.ok) throw new Error("HTTP " + res.status);
      const payload = await res.json();
      if (payload && payload.mapping && Array.isArray(payload.mapping.joints)) {
        state.mapping = payload.mapping;
        state.imported = Boolean(payload.imported);
        state.mappingSource = payload.source ? String(payload.source).split(/[\\/]/).slice(-1)[0] : "joint_mapping.yaml";
        state.urdfSource = String(payload.mapping.robot_description || state.urdfSource).split(/[\\/]/).slice(-1)[0];
        if (payload.summary) state.summary = payload.summary;
        if (typeof payload.simulated === "boolean") state.simulated = payload.simulated;
        return;
      }
    } catch (_err) {
      state.mappingSource = "embedded fallback (backend API unavailable)";
    }
  }

  async function boot() {
    await loadMapping();
    buildJointRows();
    updateModelInfoPanel();
    updateTopChips();
    applyTelemetryToHud();
    bindImportControls();
    const ok = initScene();
    if (ok) {
      if (state.urdfXml) await buildUrdfFromXml(state.urdfXml);
      state.lastFrame = performance.now();
      window.requestAnimationFrame(animate);
    }
    connect();
    watchdog();
  }

  boot();
})();
