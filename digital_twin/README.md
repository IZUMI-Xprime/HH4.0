# Digital Twin

Modular digital twin for the five-finger hand. It has **two independent
visualization paths** that consume the same read-only joint state:

1. **ROS 2 + RViz2 (URDF path):** `robot_state_publisher` loads the URDF, the
   `modular_hand_bridge` node converts telemetry into `/joint_states`, and
   RViz2 displays the robot model. This is the path intended for the real URDF.
2. **Browser viewer (optional):** `http://127.0.0.1:8000/twin/` draws a
   primitive placeholder hand with Three.js from `/ws/twin` telemetry. It is a
   convenience preview, **not** a URDF renderer, and it uses placeholder
   geometry.

> **Placeholder notice:** `robot_description/urdf/modular_hand.urdf` uses
> arbitrary primitive boxes. It is not the final mechanical model, and no
> dimensions were extracted from the CAD screenshot. No ROS 2 installation was
> available on the development machine, so the launch file and ROS node could
> not be executed here; `joint_mapper.py` is unit-tested directly.

## Data flow

```text
firmware / SimulatedHand
        │ telemetry (open-loop commanded_position)
        ▼
dashboard backend ── /ws/twin (read-only) ──► browser viewer (/twin/)
        │
        └── websockets ──► modular_hand_bridge (ROS 2 node)
                                 │  joint_mapping.yaml
                                 ▼
                           /joint_states
                                 │
                    robot_state_publisher + RViz2
```

The twin displays the controller's **commanded / trajectory-reference** angle,
not a measured physical angle. The firmware has no position feedback.

## Joint transformation

For each entry in `joint_mapping.yaml`:

```text
joint_angle_rad = direction × (servo_angle_deg − zero_offset_deg) × (π/180) + offset_rad
```

Then the result is clamped to `lower_rad` / `upper_rad` when
`clamp_to_limits: true`. The transformation is implemented once in
`ros2_bridge/modular_hand_bridge/joint_mapper.py` and mirrored in the browser
viewer (`visualization/twin.js`). Both read the same YAML/API data.

Multiple mapping entries can share one `finger_id`. If the real URDF has three
coupled joints per finger, add three entries with the same `finger_id` and
different `joint_name` / `direction` / offsets. No firmware change is needed.

## Importing a real URDF (Browser + ROS 2)

You can import any exported `.urdf` (plus optional `.stl` / `.obj` / `.dae` meshes) in two ways without touching firmware or protocol code:

1. **Directly in the browser (`/twin/`):** open `http://127.0.0.1:8000/twin/`, pick your `.urdf` + mesh files under **Import URDF Model**, and click **Import & Render**. The backend stores the bundle in `robot_description/imported/`, auto-generates `imported_joint_mapping.yaml`, validates it with `JointMapper`, and updates Three.js live. Use **Reset** to restore the placeholder.
2. **From CLI:**
   ```bash
   python digital_twin/urdf_importer.py path/to/hand.urdf --meshes path/to/meshes
   # Reset back to placeholder:
   python digital_twin/urdf_importer.py --reset
   ```
   (If your CAD export uses `.xacro`, expand it first: `xacro hand.xacro > hand.urdf`.)

> Note: The browser viewer renders primitives (`box`, `cylinder`, `sphere`) plus Binary/ASCII `.stl` and `.obj` meshes directly. Use ROS 2 RViz2 if your URDF relies on `.dae` (Collada) meshes.

## ROS 2 bridge

Package: `ros2_bridge/` (`modular_hand_bridge`, ament_python).

Files:

- `modular_hand_bridge/joint_mapper.py` — pure-Python mapping, no ROS needed.
- `modular_hand_bridge/joint_state_bridge.py` — connects to
  `ws://127.0.0.1:8000/ws/twin`, publishes `sensor_msgs/JointState` on
  `/joint_states` at 20 Hz by default. On stale/lost telemetry it holds the last
  joint state and logs a warning; it never invents targets.
- `launch/twin.launch.py` — starts `robot_state_publisher`, the bridge and
  RViz2 with a minimal config.
- `package.xml`, `setup.py`, `setup.cfg`, `resource/`.

Build and run (Linux/ROS 2 machine with ROS 2 installed):

```bash
# 1. Start the backend first (simulation works without hardware):
python dashboard/backend/main.py --mode simulate

# 2. In a sourced ROS 2 environment:
cd digital_twin/ros2_bridge
python -m pip install "websockets>=12" PyYAML   # if missing
colcon build --packages-select modular_hand_bridge
source install/setup.bash
ros2 launch modular_hand_bridge twin.launch.py
```

Launch arguments:

- `urdf_file` — path to URDF (default: placeholder).
- `mapping_file` — path to `joint_mapping.yaml`.
- `backend_url` — default `ws://127.0.0.1:8000/ws/twin`.
- `use_rviz` — default `true`; set `false` for headless `robot_state_publisher`.
- `use_sim_time` — default `false`.

Useful checks:

```bash
ros2 topic echo /joint_states
ros2 topic hz /joint_states
ros2 param list /modular_hand_joint_state_bridge
```

If `launch` cannot find `joint_mapping.yaml` after installing, pass
`mapping_file:=/absolute/path/to/digital_twin/joint_mapping.yaml` or set
`MODULAR_HAND_MAPPING` in the environment.

## Browser viewer

Served by the dashboard backend at `http://127.0.0.1:8000/twin/`.

- Connects only to `ws://<host>/ws/twin` (read-only; commands are rejected).
- Loads mapping from `GET /api/twin/mapping`.
- Shows live joint angles, servo-to-joint HUD rows, contact/fault/disabled
  highlighting, e-stop banner, connection state and a `SIMULATED DATA` chip
  when telemetry has `simulated: true`.
- `three.min.js` is vendored locally (Three.js 0.160.0) so no CDN is needed.
- Drag to orbit, scroll/pinch to zoom, double-click to reset. Designed as a
  placeholder 3D preview; use RViz2 for the actual URDF.

## Supported twin features

| Feature | Where |
|---|---|
| Live five-finger joint updates | `/ws/twin` → bridge `/joint_states` and browser viewer |
| Independent finger movement | per-finger mapping entries |
| Real-time synchronized visualization | 20 Hz joint state publishing, WebSocket telemetry |
| Manual jogging reflected | telemetry `commanded_position` follows jog trajectory |
| Camera-tracking movements reflected | telemetry comes from the same controller/arbiter |
| Saved-pose visualization | loaded pose moves the controller; twin follows telemetry |
| Current/contact status | browser HUD/glow; telemetry carries per-finger current/contact |
| Fault status | browser HUD/glow; bridge still shows commanded position |

## Not verified here

- No ROS 2, `colcon`, RViz2 or `robot_state_publisher` was installed on this
  machine; ROS launch/build was not executed.
- The placeholder URDF was validated structurally by tests (XML, joints,
  materials), not rendered in RViz2.
- The browser viewer was syntax-checked and its feed was exercised through
  `/ws/twin` tests, but it was not manually viewed in this environment.
