# Changes vs upstream
Base: UZ-SLAMLab/ORB_SLAM3 @ 4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4 (main, 2026-11-19)

| Commit | Source | Type | Why |
|---|---|---|---|
| 1b3de05 | ours | output | `mono_tum`: write `FrameStates.txt` (tracking state per input frame) and `FrameTrajectory_euroc.txt` (per-frame poses) besides the keyframe trajectory |
| 1b3de05 | ours | fix | `mono_tum`: end with `_Exit(0)` after all files are written; avoids a segfault at exit while the viewer thread is running |
| 2dc71ec | ours | fix | `SaveTrajectoryEuRoC`: return if no map has keyframes; `mono_tum`: always call it, so a finished map is saved even if tracking is lost just before the end |
| 22b8c6a | ours | instrumentation | `Tracking`: write-only `FrameStats` per frame (frame-to-frame matches/inliers and method, local-map matches before and inliers after outlier rejection) and a reset counter (`mnResets`, in `Reset`/`ResetActiveMap`). Nothing in ORB-SLAM3 reads them; thresholds and control flow unchanged |
| 22b8c6a | ours | instrumentation | `LoopClosing`: write-only counters of accepted loop closures (`mnNumLoops`) and map merges (`mnNumMerges`), incremented where "*Loop detected"/"*Merge detected" are handled |
| 22b8c6a | ours | instrumentation | `System`: read-only `GetLastFrameInfo()` (state, pose flag, map id, counts, counters of the last frame) and `SaveTrajectoryAllMaps` / `SaveKeyFrameTrajectoryAllMaps` (every Atlas map, map id sidecar; native savers only write the largest / the current map) |
| fe2086e | ours | instrumentation | `mono_tum`: named arguments `--vocab --settings --sequence_dir --output_dir [--timestamps] [--no_viewer]` (legacy positional form kept); `--no_viewer` creates no viewer/Pangolin. Writes into the output dir: `poses_per_image.csv` (per image: state, map id, pose as returned, keyframe flag, feature/match/inlier counts, track time, events), `traj_final.txt`/`traj_kf.txt` + `*_maps.csv` (all maps), `meta.json`, and ORB-SLAM3's own `KeyFrameTrajectory.txt`/`FrameTrajectory_euroc.txt`. Replaces `FrameStates.txt`. Frame list: '#' lines skipped instead of always the first 3. Tracking call, image loading and real-time pacing unchanged (logging time is included in the pacing) |
