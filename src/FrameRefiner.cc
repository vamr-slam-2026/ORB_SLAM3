/**
 * vamr fork: a-posteriori refinement of every frame's pose against the final map. See FrameRefiner.h.
 */

#include "FrameRefiner.h"

#include "Atlas.h"
#include "Frame.h"
#include "KeyFrame.h"
#include "LocalMapping.h"
#include "Map.h"
#include "MapPoint.h"
#include "ORBmatcher.h"
#include "Optimizer.h"
#include "Tracking.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <set>

using namespace std;

namespace ORB_SLAM3
{

const char* RefineStatusName(RefineStatus s)
{
    switch (s)
    {
        case RefineStatus::Ok: return "ok";
        case RefineStatus::OneSided: return "one_sided";
        case RefineStatus::CrossMap: return "cross_map";
        case RefineStatus::Failed: return "failed";
        default: return "skipped";
    }
}

FrameRefiner::FrameRefiner(Tracking* pTracker, Atlas* pAtlas, LocalMapping* pLocalMapper, float imageScale)
    : mpTracker(pTracker), mpAtlas(pAtlas), mpLocalMapper(pLocalMapper), mImageScale(imageScale)
{
}

namespace
{
struct Anchor
{
    Sophus::SE3f Tcw;   // anchored pose in Atlas world coordinates of the map
    KeyFrame* pRef;     // reference keyframe after following culled ones (not bad)
};

bool ByKFId(KeyFrame* a, KeyFrame* b) { return a->mnId < b->mnId; }
bool ByMPId(MapPoint* a, MapPoint* b) { return a->mnId < b->mnId; }
} // namespace

vector<RefineResult> FrameRefiner::Run(const vector<RefineFrameInput>& frames, const RefineOptions& opt)
{
    const int n = frames.size();
    vector<RefineResult> res(n);
    Tracking* T = mpTracker;

    // Input index per timestamp; prefix counts for the segment rule.
    map<double, int> idxOf;
    vector<int> cntUntracked(n + 1, 0), cntNewMap(n + 1, 0);
    for (int i = 0; i < n; i++)
    {
        idxOf[frames[i].t] = i;
        cntUntracked[i + 1] = cntUntracked[i] + (frames[i].tracked ? 0 : 1);
        cntNewMap[i + 1] = cntNewMap[i] + (frames[i].newMap ? 1 : 0);
    }
    // Untracked frames strictly between a and b; new maps started in (a, b].
    auto untrackedBetween = [&](int a, int b) { return b - a <= 1 ? 0 : cntUntracked[b] - cntUntracked[a + 1]; };
    auto newMapIn = [&](int a, int b) { return cntNewMap[b + 1] - cntNewMap[a + 1]; };

    // Map origins (first keyframe of each map, as SaveTrajectoryAllMaps) and all valid keyframes by time.
    map<Map*, Sophus::SE3f> origins;
    vector<KeyFrame*> vKFs;
    for (Map* pMap : mpAtlas->GetAllMaps())
    {
        vector<KeyFrame*> v = pMap->GetAllKeyFrames();
        if (v.empty())
            continue;
        origins[pMap] = (*min_element(v.begin(), v.end(), KeyFrame::lId))->GetPoseInverse();
        for (KeyFrame* pKF : v)
            if (pKF && !pKF->isBad())
                vKFs.push_back(pKF);
    }
    sort(vKFs.begin(), vKFs.end(), [](KeyFrame* a, KeyFrame* b) { return a->mTimeStamp < b->mTimeStamp; });
    vector<double> vKFt;
    for (KeyFrame* pKF : vKFs)
        vKFt.push_back(pKF->mTimeStamp);

    // Anchored poses: same traversal as System::SaveTrajectoryAllMaps (traj_final).
    map<double, Anchor> anchors;
    {
        auto lRit = T->mlpReferences.begin();
        auto lT = T->mlFrameTimes.begin();
        auto lbL = T->mlbLost.begin();
        double tLast = -1.0;
        for (auto lit = T->mlRelativeFramePoses.begin(); lit != T->mlRelativeFramePoses.end(); lit++, lRit++, lT++, lbL++)
        {
            if (*lbL || *lT == tLast)
                continue;
            KeyFrame* pKF = *lRit;
            Sophus::SE3f Trw;
            while (pKF && pKF->isBad())
            {
                Trw = Trw * pKF->mTcp;
                pKF = pKF->GetParent();
            }
            if (!pKF || !origins.count(pKF->GetMap()))
                continue;
            anchors[*lT] = Anchor{(*lit) * Trw * pKF->GetPose(), pKF};
            tLast = *lT;
        }
    }

    ORBmatcher matcher(0.8);   // as Tracking::SearchLocalPoints
    int nDone = 0;
    for (int i = 0; i < n; i++)
    {
        RefineResult& R = res[i];
        const double t = frames[i].t;
        auto itA = anchors.find(t);
        if (!frames[i].tracked || itA == anchors.end())
            continue;   // skipped: LOST, no pose, or no anchored pose
        const Anchor& A = itA->second;
        Map* pMap = A.pRef->GetMap();
        R.mapId = pMap->GetId();

        // ---------------------------------------------------------- bracketing keyframes
        KeyFrame* pPrev = nullptr;
        KeyFrame* pNext = nullptr;
        {
            auto up = upper_bound(vKFt.begin(), vKFt.end(), t);
            if (up != vKFt.begin())
                pPrev = vKFs[(up - vKFt.begin()) - 1];
            auto lo = lower_bound(vKFt.begin(), vKFt.end(), t);
            if (lo != vKFt.end())
                pNext = vKFs[lo - vKFt.begin()];
        }
        bool crossMap = false;
        auto sideOk = [&](KeyFrame* pKF) {
            if (!pKF)
                return false;
            if (pKF->GetMap() != pMap)
            {
                crossMap = true;
                return false;
            }
            if (fabs(pKF->mTimeStamp - t) > opt.maxKFGapS)
                return false;
            auto it = idxOf.find(pKF->mTimeStamp);
            if (it == idxOf.end())
                return false;
            int a = min(it->second, i), b = max(it->second, i);
            return untrackedBetween(a, b) == 0 && newMapIn(a, b) == 0;
        };
        const bool okPrev = sideOk(pPrev);
        const bool okNext = sideOk(pNext);
        vector<KeyFrame*> seeds;
        if (okPrev)
            seeds.push_back(pPrev);
        if (okNext && pNext != pPrev)
            seeds.push_back(pNext);
        if (seeds.empty())
            seeds.push_back(A.pRef);
        const RefineStatus status = crossMap ? RefineStatus::CrossMap
                                    : (okPrev && okNext) ? RefineStatus::Ok : RefineStatus::OneSided;

        // ---------------------------------------------------------- local map (sorted by id: deterministic)
        vector<KeyFrame*> vLocalKFs;
        for (KeyFrame* pS : seeds)
        {
            vLocalKFs.push_back(pS);
            for (KeyFrame* pC : pS->GetBestCovisibilityKeyFrames(opt.nCovisibles))
                if (pC && !pC->isBad() && pC->GetMap() == pMap)
                    vLocalKFs.push_back(pC);
        }
        sort(vLocalKFs.begin(), vLocalKFs.end(), ByKFId);
        vLocalKFs.erase(unique(vLocalKFs.begin(), vLocalKFs.end()), vLocalKFs.end());
        vector<MapPoint*> vPoints;
        for (KeyFrame* pKF : vLocalKFs)
            for (MapPoint* pMP : pKF->GetMapPointMatches())
                if (pMP && !pMP->isBad() && pMP->GetMap() == pMap)
                    vPoints.push_back(pMP);
        sort(vPoints.begin(), vPoints.end(), ByMPId);
        vPoints.erase(unique(vPoints.begin(), vPoints.end()), vPoints.end());

        // ---------------------------------------------------------- frame from the image (as GrabImageMonocular)
        cv::Mat im = cv::imread(frames[i].imagePath, cv::IMREAD_UNCHANGED);
        if (im.empty())
        {
            cerr << "refinement: cannot read " << frames[i].imagePath << endl;
            R.status = RefineStatus::Failed;
            continue;
        }
        if (mImageScale != 1.f)
            cv::resize(im, im, cv::Size(im.cols * mImageScale, im.rows * mImageScale));
        if (im.channels() == 3)
            cv::cvtColor(im, im, T->mbRGB ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY);
        else if (im.channels() == 4)
            cv::cvtColor(im, im, T->mbRGB ? cv::COLOR_RGBA2GRAY : cv::COLOR_BGRA2GRAY);
        Frame F(im, t, T->mpORBextractorLeft, T->mpORBVocabulary, T->mpCamera, T->mDistCoef, T->mbf, T->mThDepth);
        F.SetPose(A.Tcw);

        // ---------------------------------------------------------- match + motion-only BA, two passes
        int nMatches = 0, nInliers = 0;
        for (float th : {opt.thCoarse, opt.thFine})
        {
            set<MapPoint*> matched;
            for (MapPoint* pMP : F.mvpMapPoints)
                if (pMP)
                    matched.insert(pMP);
            vector<MapPoint*> vCand;
            for (MapPoint* pMP : vPoints)
                if (!matched.count(pMP) && F.isInFrustum(pMP, 0.5))
                    vCand.push_back(pMP);
            matcher.SearchByProjection(F, vCand, th, mpLocalMapper->mbFarPoints, mpLocalMapper->mThFarPoints);

            nMatches = 0;
            for (MapPoint* pMP : F.mvpMapPoints)
                nMatches += pMP ? 1 : 0;
            nInliers = 0;
            if (nMatches < 3)
                break;
            Optimizer::PoseOptimization(&F);
            for (int j = 0; j < F.N; j++)
            {
                if (!F.mvpMapPoints[j])
                    continue;
                if (F.mvbOutlier[j])
                {
                    F.mvpMapPoints[j] = static_cast<MapPoint*>(nullptr);
                    F.mvbOutlier[j] = false;
                }
                else
                    nInliers++;
            }
        }
        R.nMatches = nMatches;
        R.nInliers = nInliers;
        if (nInliers < opt.minInliers)
        {
            R.status = RefineStatus::Failed;
            continue;
        }

        const Sophus::SE3f Tcw = F.GetPose();
        double se = 0;
        for (int j = 0; j < F.N; j++)
            if (F.mvpMapPoints[j])
            {
                Eigen::Vector2f uv = F.mpCamera->project(Eigen::Vector3f(Tcw * F.mvpMapPoints[j]->GetWorldPos()));
                const cv::Point2f& kp = F.mvKeysUn[j].pt;
                se += (uv(0) - kp.x) * (uv(0) - kp.x) + (uv(1) - kp.y) * (uv(1) - kp.y);
            }
        R.reprojRmsePx = sqrt(se / nInliers);

        const Sophus::SE3f TwcRef = Tcw.inverse(), TwcAnc = A.Tcw.inverse();
        R.deltaTrans = (TwcRef.translation() - TwcAnc.translation()).norm();
        R.deltaRotDeg = (TwcAnc.so3().inverse() * TwcRef.so3()).log().norm() * 180.0 / M_PI;
        R.Twc = (Tcw * origins[pMap]).inverse();
        R.hasPose = true;
        R.status = status;

        if (++nDone % 500 == 0)
            cout << "refinement: " << nDone << " frames refined" << endl;
    }
    return res;
}

} // namespace ORB_SLAM3
