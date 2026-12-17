# Gesture library

`builtin_gestures.yaml` lists the predefined gestures. A pose is stored as a
fraction for each finger, so recalibrating a servo does not break the gesture.

The firmware mirrors these six built-in gestures in
`firmware/src/GestureLibrary.cpp`. A user can save the present pose with
`SAVE_POSE`; it is kept in a fixed table of eight custom slots and replayed
through `PLAY_GESTURE` while the controller is in `GESTURE` mode.

The firmware table is cleared on reboot. The dashboard backend also writes
saved poses to `dashboard/backend/data/poses.json`, so a pose can be restored
after a reboot.
