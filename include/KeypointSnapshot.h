// vamr instrumentation: per-keypoint record of one tracked frame (Tracking::RecordKeypoints,
// System::GetLastFrameKeypoints, mono_tum --dump_keypoints). Own header: System.h and Tracking.h both use it,
// and System.h is also parsed while Tracking is still incomplete.
#ifndef KEYPOINTSNAPSHOT_H
#define KEYPOINTSNAPSHOT_H

#include <vector>

namespace ORB_SLAM3
{

// status per keypoint
enum KeypointStatus {
    KP_UNMATCHED = 0,   // no map point
    KP_INLIER = 1,      // map point with observations, not an outlier
    KP_OUTLIER = 2,     // matched, rejected by the pose optimisation
    KP_TEMPORARY = 3,   // map point without observations
    KP_INIT_MATCH = 4   // matched to the initial frame during the monocular initialisation
};

struct KeypointSnapshot {
    long unsigned int frameId = 0;
    bool valid = false;
    std::vector<float> x, y;                // Frame::mvKeys (image coordinates of the input image)
    std::vector<unsigned char> octave, status;
};

} // namespace ORB_SLAM3

#endif // KEYPOINTSNAPSHOT_H
