# Changes vs upstream
Base: UZ-SLAMLab/ORB_SLAM3 @ 4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4 (main, 2026-11-19)

| Commit | Source | Type | Why |
|---|---|---|---|
| (uncommitted) | ours | output | `mono_tum`: write `FrameStates.txt` (tracking state per input frame) and `FrameTrajectory_euroc.txt` (per-frame poses) besides the keyframe trajectory |
| (uncommitted) | ours | fix | `mono_tum`: end with `_Exit(0)` after all files are written; avoids a segfault at exit while the viewer thread is running |
| (uncommitted) | ours | fix | `SaveTrajectoryEuRoC`: return if no map has keyframes; `mono_tum`: always call it, so a finished map is saved even if tracking is lost just before the end |
