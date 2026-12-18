# meshes

Put STL/OBJ/DAE mesh files here (or upload them via the **Import URDF** panel at `http://127.0.0.1:8000/twin/` or `python digital_twin/urdf_importer.py hand.urdf --meshes <dir>`):

```xml
<geometry><mesh filename="package://modular_hand_description/meshes/finger.stl"/></geometry>
```

- **Browser viewer (`/twin/`):** parses Binary/ASCII `.stl` and `.obj` meshes directly with Three.js.
- **ROS 2 / RViz2:** renders `.stl`, `.obj`, and `.dae` meshes via `robot_state_publisher`.
- The built-in placeholder `modular_hand.urdf` intentionally uses primitive `<box>` links and references no external meshes.
