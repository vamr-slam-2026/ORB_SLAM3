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
| 02aa65b | ours | fix | `System::Shutdown`: wait until loop closing (and a running global BA) and then local mapping have finished, before any trajectory is saved (upstream requested both at once and did not wait; waiting loop commented out). Loop closing first, because a loop correction / GBA waits for local mapping to stop, which a finished local mapper never does. Timeout 600 s per thread with a warning. Affects every runner: the saved trajectories now always include the last loop closure / BA |
| 0f59a93 | ours | post-processing | `FrameRefiner` (new `include/FrameRefiner.h`, `src/FrameRefiner.cc`), `System::RefineFramePoses`: after the run, refine every frame that has a `traj_final` pose against the final map. ORB features re-extracted from the image (tracking extractor `mpORBextractorLeft`); local map = previous / next keyframe of the same final map within 2 s and without an untracked frame or new map in between (else one side, else the reference keyframe), plus their 10 best covisible keyframes; points of these keyframes (not bad, same map); `Frame::isInFrustum` + `ORBmatcher::SearchByProjection` (th 3 from the anchored pose, then th 1), `Optimizer::PoseOptimization` after each pass. Keyframes and map points are only read (`isInFrustum` sets the per-frame projection fields, unused after tracking). `Tracking`: `friend class FrameRefiner` (read access only). Only called when a runner asks for it |
| 2e9cca2 | ours | post-processing | `mono_tum --refine [--refine_min_inliers 30] [--refine_max_kf_gap_s 2.0]` (default off: outputs unchanged). After all existing files are written: FNV-1a checksums of them, `System::RefineFramePoses`, then `traj_refined.txt` + `traj_refined_maps.csv` (successfully refined frames, TUM, map relative to its first keyframe as `traj_final`), `poses_per_image.csv` rewritten with the same rows plus `tx_refined … qw_refined, refined_map_id, refine_status (ok/one_sided/cross_map/failed/skipped), refine_n_matches, refine_n_inliers, refine_reproj_rmse_px, refine_delta_trans, refine_delta_rot_deg` (vs the `traj_final` pose) appended, `meta.json` with a `refinement` block (settings, counts per status, runtime, checksums) before the closing brace |
| fcc01b1 | ours | instrumentation | `Tracking::RecordKeypoints` (new `include/KeypointSnapshot.h`): if `mbRecordKeypoints` (default off), write-only snapshot of the current frame's keypoints (`mvKeys`, octave) with a status per keypoint (unmatched / map-point inlier / outlier rejected by the pose optimisation / temporary point / initialisation match), taken just before the `FrameDrawer` update (what the viewer shows, outliers not yet removed) and after a monocular initialisation attempt. `System::SetRecordKeypoints`, `System::GetLastFrameKeypoints` (read-only). Thresholds and control flow unchanged |
| fcc01b1 | ours | instrumentation | `mono_tum --dump_keypoints` (default off: outputs unchanged): `keypoints.bin`, one record per input image (`VKP1` header; frame index, n, coordinates in 1/8 px, octave, status; n = -1 without a record). Read by `eval/episodes/keypoints.py` for the episode videos; ~6 bytes per keypoint |

## Where the image and the keypoint status are (documentation only, no code change)

Since the benchmark's preparation version 3, `mono_tum` gets the raw distorted dataset images and the dataset
calibration (`PinHole` + k1 k2 p1 p2 [k3], or `KannalaBrandt8` k1..k4). ORB-SLAM3 never undistorts the image in
monocular mode:

- **Image ORB-SLAM3 extracts on**: `Tracking::GrabImageMonocular` (`src/Tracking.cc`), `mImGray` right after the
  `cvtColor` to grey (`Camera.RGB: 0` -> `COLOR_BGR2GRAY`), passed to the `Frame` constructor, which builds the
  pyramid and extracts ORB (`mpIniORBextractor` before / `mpORBextractorLeft` after initialisation). A resize
  would happen before, in `System::TrackMonocular` (`Settings::needToResize`, `Camera.newWidth/newHeight`), and
  in `mono_tum` (`Camera.imageScale`); the generated `orbslam3.yaml` sets neither, so `mImGray` = raw image in
  grey, same size. (Should a resize ever be configured, `keypoints.bin` already divides by `imageScale`; a
  `newWidth` resize is not undone and would have to be.)
- **Keypoints**: `Frame::mvKeys` (distorted image coordinates, pyramid level in `octave`); `mvKeysUn` holds the
  undistorted ones (PinHole: `Frame::UndistortKeyPoints` with `mDistCoef`; KannalaBrandt8: `mDistCoef` is zero
  and the camera model projects, so `mvKeysUn` = `mvKeys`).
- **Final inlier / outlier status of a frame**: `mvbOutlier` after the last `Optimizer::PoseOptimization` (motion-only
  BA) of `Tracking::TrackLocalMap`. It stays valid until `Tracking::Track` cleans the frame after the drawer
  update ("Clean VO matches": temporary points; then the loop that drops outlier map points). `RecordKeypoints`
  (fcc01b1) is called exactly between the two, just before `mpFrameDrawer->Update(this)`, and after
  `MonocularInitialization` for frames before initialisation. If `TrackLocalMap` is not reached (tracking with
  the motion model / reference keyframe / relocalisation failed), the status is the one of that last attempt.
- So `mono_tum --dump_keypoints` (`keypoints.bin`) already holds, per input image, `mvKeys` in the input image
  (1/8 px), `octave`, and status 0 unmatched / 1 inlier / 2 outlier / 3 temporary / 4 initialisation match.
  The benchmark's episode videos draw them on the raw image converted to grey (`eval/episodes/render_videos.py`).
