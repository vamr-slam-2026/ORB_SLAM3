/**
 * vamr fork: a-posteriori refinement of every frame's pose against the final map (post-processing).
 *
 * Runs after System::Shutdown() and after all existing outputs are written. For each frame that has a
 * pose in traj_final (frame anchored on its reference keyframe, as SaveTrajectoryAllMaps), the image is
 * read again, ORB features are extracted with the tracking extractor, the local map around the frame is
 * projected with the anchored pose as initial guess and matched with ORB-SLAM3's own
 * Frame::isInFrustum + ORBmatcher::SearchByProjection, and the pose is optimised with
 * Optimizer::PoseOptimization (motion-only BA, same robust kernel and outlier rejection as tracking).
 * Map points and keyframes are only read (isInFrustum writes the per-frame projection fields
 * mbTrackInView/mTrackProj*, which nothing reads once tracking has stopped).
 */

#ifndef FRAMEREFINER_H
#define FRAMEREFINER_H

#include <string>
#include <vector>
#include <sophus/se3.hpp>

namespace ORB_SLAM3
{

class Tracking;
class Atlas;
class LocalMapping;
class KeyFrame;
class Map;

struct RefineOptions
{
    int minInliers = 30;          // fewer inliers after the last optimisation: status failed
    double maxKFGapS = 2.0;       // a bracketing keyframe further away in time is not used
    int nCovisibles = 10;         // best covisible keyframes added per seed keyframe
    float thCoarse = 3.f;         // SearchByProjection window factor, pass 1 (from the anchored pose)
    float thFine = 1.f;           // pass 2 (from the pass-1 pose), as in tracking (TrackLocalMap, th = 1)
};

// One entry per input image, in input order.
struct RefineFrameInput
{
    double t = 0;                 // timestamp passed to TrackMonocular
    std::string imagePath;
    bool tracked = false;         // has an online pose and is not LOST (segment rule: frames without
                                  // one end a tracked segment)
    bool newMap = false;          // a new map was started at this frame (segment rule)
};

enum class RefineStatus { Skipped = 0, Ok, OneSided, CrossMap, Failed };
const char* RefineStatusName(RefineStatus s);

struct RefineResult
{
    RefineStatus status = RefineStatus::Skipped;
    bool hasPose = false;         // refined pose valid (ok / one_sided / cross_map)
    Sophus::SE3f Twc;             // refined pose, camera-to-world, map expressed relative to its first
                                  // keyframe (same convention as traj_final)
    long unsigned int mapId = 0;  // final map (that of the reference keyframe)
    int nMatches = -1;            // correspondences before the last optimisation
    int nInliers = -1;            // inliers after it
    double reprojRmsePx = -1;     // RMS reprojection error of the inliers (undistorted pixels)
    double deltaTrans = -1;       // |t_refined - t_anchored|, map units
    double deltaRotDeg = -1;      // rotation angle between refined and anchored pose
};

class FrameRefiner
{
public:
    FrameRefiner(Tracking* pTracker, Atlas* pAtlas, LocalMapping* pLocalMapper, float imageScale);

    // Returns one result per input entry.
    std::vector<RefineResult> Run(const std::vector<RefineFrameInput>& frames, const RefineOptions& opt);

private:
    Tracking* mpTracker;
    Atlas* mpAtlas;
    LocalMapping* mpLocalMapper;
    float mImageScale;
};

} // namespace ORB_SLAM3

#endif // FRAMEREFINER_H
