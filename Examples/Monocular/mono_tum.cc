/**
* This file is part of ORB-SLAM3
*
* Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
* Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
*
* ORB-SLAM3 is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
* License as published by the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ORB-SLAM3 is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even
* the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License along with ORB-SLAM3.
* If not, see <http://www.gnu.org/licenses/>.
*/

// vamr fork: instrumented monocular runner for TUM-style sequences (<sequence_dir>/rgb.txt).
//
//   mono_tum --vocab ORBvoc.txt --settings orbslam3.yaml --sequence_dir <dir> --output_dir <dir>
//            [--timestamps <dir>/rgb.txt] [--no_viewer]
//            [--refine [--refine_min_inliers 30] [--refine_max_kf_gap_s 2.0]] [--dump_keypoints]
//   mono_tum ORBvoc.txt orbslam3.yaml <dir>          (legacy form: output to the current directory)
//
// Tracking is unchanged: every image is passed once to System::TrackMonocular, at the dataset's frame
// rate. Outputs in --output_dir (see CHANGES.md):
//   poses_per_image.csv  one row per input image: state, map id, pose as returned at this frame, counts, events
//   traj_final.txt       all frames, every map, end of run (after loop closing / global BA), TUM
//   traj_kf.txt          keyframes, every map, end of run, TUM
//   traj_final_maps.csv, traj_kf_maps.csv   'timestamp,map_id' for the two files above
//   meta.json            run information and totals
//   KeyFrameTrajectory.txt, FrameTrajectory_euroc.txt   ORB-SLAM3's own savers (current / largest map)
// With --refine (post-processing, default off), after all files above are written: every frame is refined
// against the final map (System::RefineFramePoses). Adds traj_refined.txt + traj_refined_maps.csv, appends
// the refine columns to poses_per_image.csv and a "refinement" block to meta.json. Without --refine the
// outputs are exactly those above.
// With --dump_keypoints (default off) also keypoints.bin: the ORB keypoints of every input image with their
// tracking status (Tracking::RecordKeypoints, what ORB-SLAM3's viewer shows), little-endian:
//   header   char[4] "VKP1", int32 coordinate scale S (= 8: coordinates in 1/8 px)
//   per image int32 frame_idx (row of rgb.txt), int32 n (-1: no record for this image),
//             then n x uint16 round(x*S), n x uint16 round(y*S), n x uint8 octave, n x uint8 status
//             status: 0 unmatched, 1 map-point inlier, 2 outlier, 3 temporary point, 4 initialisation match
// Coordinates in the input image (before GetImageScale resizing). Tracking itself is unchanged.

#include<iostream>
#include<algorithm>
#include<fstream>
#include<sstream>
#include<chrono>
#include<cmath>
#include<cstdlib>
#include<cstring>
#include<ctime>
#include<iomanip>
#include<map>
#include<set>
#include<sys/stat.h>
#include<unistd.h>

#include<opencv2/core/core.hpp>

#include<System.h>
#include<FrameRefiner.h>

using namespace std;

struct FrameEntry
{
    string tsText;   // timestamp as written in the frame list
    double t;
    string file;
};

struct Row
{
    int idx;
    long unsigned int frameId;
    int state;
    long unsigned int mapId;
    bool valid;
    float p[7];      // tx ty tz qx qy qz qw (camera-to-world)
    bool isKF;
    ORB_SLAM3::System::FrameInfo info;
    double trackMs;
    string events;
};

static bool LoadFrames(const string &file, vector<FrameEntry> &frames);
static bool MakeDirs(const string &dir);
static string StateName(int s);
static string IsoTime(time_t t);
static string JsonStr(const string &s);
static bool Fnv1a64File(const string &file, string &hex);

static void WriteRow(ofstream &f, const Row &r, const vector<FrameEntry> &frames, const string &suffix = string())
{
    const ORB_SLAM3::System::FrameInfo &I = r.info;
    auto cnt = [](int v) { return v < 0 ? string() : to_string(v); };
    const char *method[] = {"", "motion_model", "reference_kf"};
    f << r.idx << "," << frames[r.idx].file << "," << frames[r.idx].tsText << "," << StateName(r.state) << ","
      << r.mapId << "," << (r.valid ? 1 : 0);
    for (int k = 0; k < 7; k++)
    {
        if (r.valid) f << "," << setprecision(9) << r.p[k];
        else f << ",nan";
    }
    f << "," << (r.isKF ? 1 : 0) << "," << I.nFeatures << "," << cnt(I.lmMatches) << "," << cnt(I.lmInliers) << ","
      << ((I.f2fMethod >= 0 && I.f2fMethod <= 2) ? method[I.f2fMethod] : "") << ","
      << cnt(I.f2fMatches) << "," << cnt(I.f2fInliers) << "," << setprecision(3) << r.trackMs << "," << r.events << suffix << "\n";
}

int main(int argc, char **argv)
{
    // ------------------------------------------------------------------ arguments
    string vocab, settings, seqDir, tsFile, outDir = ".";
    bool useViewer = true;
    bool refine = false;
    bool dumpKeypoints = false;
    ORB_SLAM3::RefineOptions refineOpt;
    if (argc == 4 && strncmp(argv[1], "--", 2) != 0)
    {
        vocab = argv[1]; settings = argv[2]; seqDir = argv[3];
    }
    else
    {
        for (int i = 1; i < argc; i++)
        {
            string a = argv[i];
            auto next = [&](string &dst) {
                if (i + 1 >= argc) { cerr << "missing value for " << a << endl; exit(1); }
                dst = argv[++i];
            };
            if (a == "--vocab") next(vocab);
            else if (a == "--settings") next(settings);
            else if (a == "--sequence_dir") next(seqDir);
            else if (a == "--timestamps") next(tsFile);
            else if (a == "--output_dir") next(outDir);
            else if (a == "--no_viewer") useViewer = false;
            else if (a == "--refine") refine = true;
            else if (a == "--dump_keypoints") dumpKeypoints = true;
            else if (a == "--refine_min_inliers") { string v; next(v); refineOpt.minInliers = atoi(v.c_str()); }
            else if (a == "--refine_max_kf_gap_s") { string v; next(v); refineOpt.maxKFGapS = atof(v.c_str()); }
            else { cerr << "unknown argument " << a << endl; return 1; }
        }
    }
    if (vocab.empty() || settings.empty() || seqDir.empty())
    {
        cerr << endl << "Usage: ./mono_tum --vocab ORBvoc.txt --settings settings.yaml --sequence_dir DIR"
             << " --output_dir DIR [--timestamps DIR/rgb.txt] [--no_viewer]" << endl
             << "       [--refine [--refine_min_inliers N] [--refine_max_kf_gap_s S]] [--dump_keypoints]" << endl
             << "       ./mono_tum path_to_vocabulary path_to_settings path_to_sequence" << endl;
        return 1;
    }
    if (tsFile.empty())
        tsFile = seqDir + "/rgb.txt";
    if (!MakeDirs(outDir))
    {
        cerr << "cannot create output directory " << outDir << endl;
        return 1;
    }
    const string out = outDir + "/";

    // Retrieve paths to images
    vector<FrameEntry> frames;
    if (!LoadFrames(tsFile, frames))
    {
        cerr << "cannot read frame list " << tsFile << endl;
        return 1;
    }
    int nImages = frames.size();

    time_t tStart = time(nullptr);
    auto wallStart = chrono::steady_clock::now();

    // Create SLAM system. It initializes all system threads and gets ready to process frames.
    // Without viewer no Pangolin window or viewer thread is created.
    ORB_SLAM3::System SLAM(vocab, settings, ORB_SLAM3::System::MONOCULAR, useViewer);
    float imageScale = SLAM.GetImageScale();

    // --dump_keypoints: per-image keypoint records (format above)
    const int32_t kpScale = 8;
    ofstream fKp;
    if (dumpKeypoints)
    {
        SLAM.SetRecordKeypoints(true);
        fKp.open((out + "keypoints.bin").c_str(), ios::binary);
        fKp.write("VKP1", 4);
        fKp.write(reinterpret_cast<const char*>(&kpScale), sizeof(kpScale));
    }
    vector<uint16_t> kpX, kpY;

    // Vector for tracking time statistics
    vector<float> vTimesTrack;
    vTimesTrack.resize(nImages);

    ofstream fCsv((out + "poses_per_image.csv").c_str());
    fCsv << fixed
         << "frame_idx,image_file,timestamp,state,map_id,pose_valid,tx,ty,tz,qx,qy,qz,qw,is_keyframe,"
            "n_features,n_matches,n_inliers,f2f_method,n_matches_f2f,n_inliers_f2f,track_time_ms,events\n";

    cout << endl << "-------" << endl;
    cout << "Start processing sequence ..." << endl;
    cout << "Images in the sequence: " << nImages << endl << endl;

    // Rows are held back while the system is not initialised: monocular initialisation turns an
    // earlier frame (Tracking::mInitialFrame) into a keyframe, and that row must still be editable.
    vector<Row> pending;
    ORB_SLAM3::System::FrameInfo prev;
    prev.state = ORB_SLAM3::Tracking::NO_IMAGES_YET;
    bool first = true;
    set<long unsigned int> mapsSeen;
    int nValid = 0, nKF = 0;
    vector<Row> allRows;   // --refine only: rows as written, to append the refine columns later

    // Main loop
    cv::Mat im;
    for(int ni=0; ni<nImages; ni++)
    {
        // Read image from file
        im = cv::imread(seqDir+"/"+frames[ni].file,cv::IMREAD_UNCHANGED); //,cv::IMREAD_UNCHANGED);
        double tframe = frames[ni].t;

        if(im.empty())
        {
            cerr << endl << "Failed to load image at: "
                 << seqDir << "/" << frames[ni].file << endl;
            return 1;
        }

        if(imageScale != 1.f)
        {
            int width = im.cols * imageScale;
            int height = im.rows * imageScale;
            cv::resize(im, im, cv::Size(width, height));
        }

        auto t1 = chrono::steady_clock::now();

        // Pass the image to the SLAM system
        Sophus::SE3f Tcw = SLAM.TrackMonocular(im,tframe);

        auto t2 = chrono::steady_clock::now();
        double ttrack = chrono::duration_cast<chrono::duration<double> >(t2 - t1).count();
        vTimesTrack[ni]=ttrack;

        // ---------------------------------------------------------- per-frame record (read-only)
        ORB_SLAM3::System::FrameInfo I = SLAM.GetLastFrameInfo();
        if (dumpKeypoints)
        {
            const ORB_SLAM3::KeypointSnapshot *K = SLAM.GetLastFrameKeypoints();
            int32_t idx = ni, n = K ? (int32_t)K->x.size() : -1;
            fKp.write(reinterpret_cast<const char*>(&idx), sizeof(idx));
            fKp.write(reinterpret_cast<const char*>(&n), sizeof(n));
            if (n > 0)
            {
                kpX.resize(n); kpY.resize(n);
                for (int k = 0; k < n; k++)
                {
                    kpX[k] = (uint16_t)std::min(65535.f, std::max(0.f, std::round(K->x[k] / imageScale * kpScale)));
                    kpY[k] = (uint16_t)std::min(65535.f, std::max(0.f, std::round(K->y[k] / imageScale * kpScale)));
                }
                fKp.write(reinterpret_cast<const char*>(kpX.data()), n * sizeof(uint16_t));
                fKp.write(reinterpret_cast<const char*>(kpY.data()), n * sizeof(uint16_t));
                fKp.write(reinterpret_cast<const char*>(K->octave.data()), n);
                fKp.write(reinterpret_cast<const char*>(K->status.data()), n);
            }
        }
        Row r;
        r.idx = ni;
        r.frameId = I.frameId;
        r.state = I.state;
        r.mapId = I.mapId;
        r.info = I;
        r.trackMs = ttrack * 1e3;
        Sophus::SE3f Twc = Tcw.inverse();
        Eigen::Vector3f t = Twc.translation();
        Eigen::Quaternionf q = Twc.unit_quaternion();
        float p[7] = {t(0), t(1), t(2), q.x(), q.y(), q.z(), q.w()};
        r.valid = I.hasPose;
        for (int k = 0; k < 7; k++)
        {
            r.p[k] = p[k];
            r.valid = r.valid && std::isfinite(p[k]);
        }
        nValid += r.valid;

        // Keyframes created in this call: one at this frame; monocular initialisation creates two,
        // the second one at the initialisation's first frame.
        long unsigned int newKFs = (first || I.nKeyFramesCreated < prev.nKeyFramesCreated)
                                       ? I.nKeyFramesCreated : I.nKeyFramesCreated - prev.nKeyFramesCreated;
        r.isKF = newKFs >= 1;
        nKF += newKFs;
        if (newKFs >= 2)
            for (Row &o : pending)
                if (o.frameId == I.initialFrameId)
                    o.isKF = true;

        // Events (';'-separated). Loop closures and merges run in their own thread: they are reported
        // at the first frame after their counter changed.
        using TS = ORB_SLAM3::Tracking;
        vector<string> ev;
        bool wasTracking = prev.state == TS::OK || prev.state == TS::OK_KLT || prev.state == TS::RECENTLY_LOST;
        if (I.state == TS::OK && (prev.state == TS::NOT_INITIALIZED || prev.state == TS::NO_IMAGES_YET))
            ev.push_back("init_done");
        if (I.state == TS::RECENTLY_LOST && prev.state != TS::RECENTLY_LOST)
            ev.push_back("recently_lost");
        if (I.state == TS::LOST && wasTracking)
            ev.push_back("tracking_lost");
        if (I.state == TS::OK && (prev.state == TS::RECENTLY_LOST || prev.state == TS::LOST) && I.mapId == prev.mapId)
            ev.push_back("relocalized");
        if (!first && I.mapId != prev.mapId)
            ev.push_back("new_map:" + to_string(prev.mapId) + "->" + to_string(I.mapId));
        if (I.nLoops > prev.nLoops)
            ev.push_back("loop_closure" + (I.nLoops - prev.nLoops > 1 ? ":" + to_string(I.nLoops - prev.nLoops) : string()));
        if (I.nMerges > prev.nMerges)
            ev.push_back("map_merge" + (I.nMerges - prev.nMerges > 1 ? ":" + to_string(I.nMerges - prev.nMerges) : string()));
        if (I.nResets > prev.nResets)
            ev.push_back("reset");
        for (size_t k = 0; k < ev.size(); k++)
            r.events += (k ? ";" : "") + ev[k];

        mapsSeen.insert(I.mapId);
        prev = I;
        first = false;

        pending.push_back(r);
        if (I.state != TS::NOT_INITIALIZED && I.state != TS::NO_IMAGES_YET && I.state != TS::SYSTEM_NOT_READY)
        {
            for (const Row &o : pending)
                WriteRow(fCsv, o, frames);
            if (refine)
                allRows.insert(allRows.end(), pending.begin(), pending.end());
            pending.clear();
            fCsv.flush();
        }

        // Wait to load the next frame (real-time pacing, including the time spent on logging)
        double T=0;
        if(ni<nImages-1)
            T = frames[ni+1].t-tframe;
        else if(ni>0)
            T = tframe-frames[ni-1].t;

        double tspent = chrono::duration_cast<chrono::duration<double> >(chrono::steady_clock::now() - t1).count();
        if(tspent<T)
            usleep((T-tspent)*1e6);
    }
    for (const Row &o : pending)
        WriteRow(fCsv, o, frames);
    if (refine)
        allRows.insert(allRows.end(), pending.begin(), pending.end());
    fCsv.close();
    if (dumpKeypoints)
        fKp.close();

    // Stop all threads
    SLAM.Shutdown();
    ORB_SLAM3::System::FrameInfo last = SLAM.GetLastFrameInfo();

    // Tracking time statistics
    sort(vTimesTrack.begin(),vTimesTrack.end());
    float totaltime = 0;
    for(int ni=0; ni<nImages; ni++)
    {
        totaltime+=vTimesTrack[ni];
    }
    cout << "-------" << endl << endl;
    cout << "median tracking time: " << vTimesTrack[nImages/2] << endl;
    cout << "mean tracking time: " << totaltime/nImages << endl;

    // End-of-run trajectories of every map, and ORB-SLAM3's own files
    SLAM.SaveTrajectoryAllMaps(out + "traj_final.txt", out + "traj_final_maps.csv");
    SLAM.SaveKeyFrameTrajectoryAllMaps(out + "traj_kf.txt", out + "traj_kf_maps.csv");
    SLAM.SaveKeyFrameTrajectoryTUM(out + "KeyFrameTrajectory.txt");
    // Writes no file if there is no map.
    SLAM.SaveTrajectoryEuRoC(out + "FrameTrajectory_euroc.txt");

    time_t tEnd = time(nullptr);
    double runtime = chrono::duration_cast<chrono::duration<double> >(chrono::steady_clock::now() - wallStart).count();
    char host[256] = {0};
    gethostname(host, sizeof(host) - 1);
    string args;
    for (int i = 0; i < argc; i++)
        args += (i ? ", " : "") + JsonStr(argv[i]);

    ofstream fMeta((out + "meta.json").c_str());
    fMeta << fixed << setprecision(3)
          << "{\n"
          << "  \"program\": \"mono_tum (vamr)\",\n"
          << "  \"argv\": [" << args << "],\n"
          << "  \"vocabulary\": " << JsonStr(vocab) << ",\n"
          << "  \"settings\": " << JsonStr(settings) << ",\n"
          << "  \"sequence_dir\": " << JsonStr(seqDir) << ",\n"
          << "  \"timestamps\": " << JsonStr(tsFile) << ",\n"
          << "  \"viewer\": " << (useViewer ? "true" : "false") << ",\n"
          << "  \"hostname\": " << JsonStr(host) << ",\n"
          << "  \"start_time\": " << JsonStr(IsoTime(tStart)) << ",\n"
          << "  \"end_time\": " << JsonStr(IsoTime(tEnd)) << ",\n"
          << "  \"runtime_s\": " << runtime << ",\n"
          << "  \"n_images\": " << nImages << ",\n"
          << "  \"n_valid_poses\": " << nValid << ",\n"
          << "  \"n_keyframes_created\": " << nKF << ",\n"
          << "  \"n_maps_created\": " << mapsSeen.size() << ",\n"
          << "  \"n_maps_final\": " << last.nMaps << ",\n"
          << "  \"n_loop_closures\": " << last.nLoops << ",\n"
          << "  \"n_map_merges\": " << last.nMerges << ",\n"
          << "  \"n_resets\": " << last.nResets << ",\n"
          << "  \"track_time_median_ms\": " << vTimesTrack[nImages/2] * 1e3 << ",\n"
          << "  \"track_time_mean_ms\": " << totaltime / nImages * 1e3 << "\n"
          << "}\n";
    fMeta.close();

    if (refine)
    {
        // ---------------------------------------------------------- a-posteriori refinement (post-processing)
        // Every file above is complete. Checksums of them now, for checking that the refinement leaves them
        // unchanged (poses_per_image.csv: only columns appended; meta.json: only the "refinement" block).
        cout << endl << "-------" << endl << "Refinement (post-processing)" << endl;
        auto r0 = chrono::steady_clock::now();
        const vector<string> existing = {"poses_per_image.csv", "traj_final.txt", "traj_final_maps.csv",
                                         "traj_kf.txt", "traj_kf_maps.csv", "KeyFrameTrajectory.txt",
                                         "FrameTrajectory_euroc.txt", "meta.json"};
        vector<pair<string, string> > hashes;
        for (const string &f : existing)
        {
            string h;
            if (Fnv1a64File(out + f, h))
                hashes.push_back(make_pair(f, h));
        }

        using TS = ORB_SLAM3::Tracking;
        vector<ORB_SLAM3::RefineFrameInput> in(nImages);
        for (const Row &r : allRows)
        {
            ORB_SLAM3::RefineFrameInput &e = in[r.idx];
            e.t = frames[r.idx].t;
            e.imagePath = seqDir + "/" + frames[r.idx].file;
            e.tracked = r.valid && r.state != TS::LOST;
            e.newMap = r.events.find("new_map:") != string::npos;
        }
        vector<ORB_SLAM3::RefineResult> res = SLAM.RefineFramePoses(in, refineOpt);

        map<string, int> counts = {{"ok", 0}, {"one_sided", 0}, {"cross_map", 0}, {"failed", 0}, {"skipped", 0}};
        ofstream fR((out + "traj_refined.txt").c_str()), fRM((out + "traj_refined_maps.csv").c_str());
        fR << fixed;
        fRM << fixed << "timestamp,map_id\n";
        vector<string> suffix(nImages);
        for (int i = 0; i < nImages; i++)
        {
            const ORB_SLAM3::RefineResult &R = res[i];
            counts[ORB_SLAM3::RefineStatusName(R.status)]++;
            ostringstream s;
            s << fixed;
            Eigen::Vector3f t = R.Twc.translation();
            Eigen::Quaternionf q = R.Twc.unit_quaternion();
            float p[7] = {t(0), t(1), t(2), q.x(), q.y(), q.z(), q.w()};
            for (int k = 0; k < 7; k++)
            {
                if (R.hasPose) s << "," << setprecision(9) << p[k];
                else s << ",nan";
            }
            s << "," << (R.hasPose ? to_string(R.mapId) : string()) << "," << ORB_SLAM3::RefineStatusName(R.status)
              << "," << (R.nMatches >= 0 ? to_string(R.nMatches) : string())
              << "," << (R.nInliers >= 0 ? to_string(R.nInliers) : string());
            if (R.hasPose)
                s << "," << setprecision(3) << R.reprojRmsePx << "," << setprecision(6) << R.deltaTrans << ","
                  << setprecision(4) << R.deltaRotDeg;
            else
                s << ",nan,nan,nan";
            suffix[i] = s.str();
            if (R.hasPose)
            {
                fR << setprecision(9) << frames[i].t << " " << p[0] << " " << p[1] << " " << p[2] << " "
                   << p[3] << " " << p[4] << " " << p[5] << " " << p[6] << "\n";
                fRM << setprecision(9) << frames[i].t << "," << R.mapId << "\n";
            }
        }
        fR.close();
        fRM.close();

        // poses_per_image.csv again, the same rows with the refine columns appended
        {
            const string tmp = out + "poses_per_image.csv.tmp";
            ofstream f(tmp.c_str());
            f << fixed
              << "frame_idx,image_file,timestamp,state,map_id,pose_valid,tx,ty,tz,qx,qy,qz,qw,is_keyframe,"
                 "n_features,n_matches,n_inliers,f2f_method,n_matches_f2f,n_inliers_f2f,track_time_ms,events,"
                 "tx_refined,ty_refined,tz_refined,qx_refined,qy_refined,qz_refined,qw_refined,refined_map_id,"
                 "refine_status,refine_n_matches,refine_n_inliers,refine_reproj_rmse_px,refine_delta_trans,"
                 "refine_delta_rot_deg\n";
            for (const Row &r : allRows)
                WriteRow(f, r, frames, suffix[r.idx]);
            f.close();
            rename(tmp.c_str(), (out + "poses_per_image.csv").c_str());
        }

        // meta.json: the same text, plus a "refinement" block before the closing brace
        double rt = chrono::duration_cast<chrono::duration<double> >(chrono::steady_clock::now() - r0).count();
        string metaText;
        {
            ifstream f((out + "meta.json").c_str());
            stringstream ss;
            ss << f.rdbuf();
            metaText = ss.str();
        }
        size_t close = metaText.rfind("\n}");
        ostringstream b;
        b << fixed << setprecision(3)
          << ",\n  \"refinement\": {\n"
          << "    \"method\": \"re-extract ORB, SearchByProjection on the local map of the bracketing keyframes, PoseOptimization (2 passes)\",\n"
          << "    \"settings\": {\"min_inliers\": " << refineOpt.minInliers << ", \"max_kf_gap_s\": " << refineOpt.maxKFGapS
          << ", \"n_covisibles\": " << refineOpt.nCovisibles << ", \"search_th\": [" << refineOpt.thCoarse << ", "
          << refineOpt.thFine << "]},\n"
          << "    \"counts\": {";
        const char *order[] = {"ok", "one_sided", "cross_map", "failed", "skipped"};
        for (int k = 0; k < 5; k++)
            b << (k ? ", " : "") << "\"" << order[k] << "\": " << counts[order[k]];
        b << "},\n"
          << "    \"n_refined\": " << counts["ok"] + counts["one_sided"] + counts["cross_map"] << ",\n"
          << "    \"runtime_s\": " << rt << ",\n"
          << "    \"existing_files_fnv1a64\": {";
        for (size_t k = 0; k < hashes.size(); k++)
            b << (k ? ", " : "") << JsonStr(hashes[k].first) << ": " << JsonStr(hashes[k].second);
        b << "}\n  }";
        if (close != string::npos)
        {
            ofstream f((out + "meta.json").c_str());
            f << metaText.substr(0, close) << b.str() << metaText.substr(close);
        }
        cout << "refined: " << counts["ok"] + counts["one_sided"] + counts["cross_map"] << " (ok " << counts["ok"]
             << ", one_sided " << counts["one_sided"] << ", cross_map " << counts["cross_map"] << "), failed "
             << counts["failed"] << ", skipped " << counts["skipped"] << ", " << rt << " s" << endl;
    }

    // System::Shutdown() does not join the SLAM and viewer threads. Returning from main would destroy
    // objects (e.g. Qt) they still use and can segfault, so exit without teardown. All files are closed.
    cout.flush();
    _Exit(0);
}

// FNV-1a 64-bit checksum of a file's bytes, as 16 hex digits.
static bool Fnv1a64File(const string &file, string &hex)
{
    ifstream f(file.c_str(), ios::binary);
    if (!f.is_open())
        return false;
    uint64_t h = 0xcbf29ce484222325ULL;   // FNV-1a 64 offset basis
    char buf[65536];
    while (f.read(buf, sizeof(buf)) || f.gcount() > 0)
    {
        for (streamsize i = 0; i < f.gcount(); i++)
        {
            h ^= static_cast<unsigned char>(buf[i]);
            h *= 0x100000001b3ULL;            // FNV-1a 64 prime
        }
    }
    ostringstream s;
    s << std::hex << setw(16) << setfill('0') << h;
    hex = s.str();
    return true;
}

// Frame list 'timestamp filename' (TUM rgb.txt); lines starting with '#' and empty lines are skipped.
static bool LoadFrames(const string &file, vector<FrameEntry> &frames)
{
    ifstream f(file.c_str());
    if (!f.is_open())
        return false;
    string s;
    while (getline(f, s))
    {
        size_t b = s.find_first_not_of(" \t\r");
        if (b == string::npos || s[b] == '#')
            continue;
        stringstream ss(s);
        FrameEntry fr;
        ss >> fr.tsText >> fr.file;
        if (fr.file.empty())
            continue;
        fr.t = atof(fr.tsText.c_str());
        frames.push_back(fr);
    }
    return !frames.empty();
}

static bool MakeDirs(const string &dir)
{
    string cur;
    stringstream ss(dir);
    string part;
    if (!dir.empty() && dir[0] == '/')
        cur = "/";
    while (getline(ss, part, '/'))
    {
        if (part.empty())
            continue;
        cur += part + "/";
        mkdir(cur.c_str(), 0775);
    }
    struct stat st;
    return stat(dir.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

static string StateName(int s)
{
    switch (s)
    {
        case -1: return "SYSTEM_NOT_READY";
        case 0: return "NO_IMAGES_YET";
        case 1: return "NOT_INITIALIZED";
        case 2: return "OK";
        case 3: return "RECENTLY_LOST";
        case 4: return "LOST";
        case 5: return "OK_KLT";
    }
    return to_string(s);
}

static string IsoTime(time_t t)
{
    char buf[64];
    strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S%z", localtime(&t));
    return buf;
}

static string JsonStr(const string &s)
{
    string o = "\"";
    for (char c : s)
    {
        if (c == '"' || c == '\\') o += '\\';
        if (c == '\n') { o += "\\n"; continue; }
        o += c;
    }
    return o + "\"";
}
