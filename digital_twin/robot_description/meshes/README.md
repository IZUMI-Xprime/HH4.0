# meshes

The placeholder URDF uses primitive boxes and does not reference any mesh.
When the real mechanical model is available, put STL/DAE meshes here and
reference them from the replacement URDF, for example:

```xml
<geometry><mesh filename="package://modular_hand_description/meshes/finger.stl"/></geometry>
```

No CAD dimensions or meshes were extracted from the supplied screenshot, so
this folder intentionally contains no placeholder mesh files.
