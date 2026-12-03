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

#include<iostream>
#include<algorithm>
#include<fstream>
#include<chrono>
#include<iomanip>

#include<opencv2/core/core.hpp>

#include<System.h>
#include<DynamicFilter.h>
#include<MapPoint.h>
#include<KeyFrame.h>
#include<opencv2/calib3d/calib3d.hpp>
#include<map>
#include<set>

using namespace std;

void LoadImages(const string &strFile, vector<string> &vstrImageFilenames,
                vector<double> &vTimestamps);

int main(int argc, char **argv)
{
    if(argc != 4)
    {
        cerr << endl << "Usage: ./mono_tum path_to_vocabulary path_to_settings path_to_sequence" << endl;
        return 1;
    }

    // Retrieve paths to images
    vector<string> vstrImageFilenames;
    vector<double> vTimestamps;
    string strFile = string(argv[3])+"/rgb.txt";
    LoadImages(strFile, vstrImageFilenames, vTimestamps);

    int nImages = vstrImageFilenames.size();

    // Create SLAM system. It initializes all system threads and gets ready to process frames.
    ORB_SLAM3::System SLAM(argv[1],argv[2],ORB_SLAM3::System::MONOCULAR, std::getenv("SLAM_NO_VIEWER") == nullptr);
    float imageScale = SLAM.GetImageScale();

    // Vector for tracking time statistics
    vector<float> vTimesTrack;
    vTimesTrack.resize(nImages);

    cout << endl << "-------" << endl;
    cout << "Start processing sequence ..." << endl;
    cout << "Images in the sequence: " << nImages << endl << endl;

    double t_resize = 0.f;
    double t_track = 0.f;

    ORB_SLAM3::DynamicFilter& dynFilter = ORB_SLAM3::DynamicFilter::Instance();
    dynFilter.ConfigureFromEnv();
    if(dynFilter.GetMode() != ORB_SLAM3::DynamicFilter::OFF && imageScale != 1.f)
    {
        cerr << "mask filtering does not support Camera.newWidth/newHeight resizing" << endl;
        return 1;
    }
    // per-frame log: tracking state (2 = OK) and filter counts
    ofstream frameLog("frames.csv");
    frameLog << "index,timestamp,state,features,removed,track_ms,checked,restored,geo_ok" << endl;
    frameLog << fixed;

    bool everTracked = false;

    // point cloud export: remember the first frame and image colour of every map point
    cv::FileStorage fs(argv[2], cv::FileStorage::READ);
    cv::Mat K = (cv::Mat_<double>(3,3) << (double)fs["Camera1.fx"], 0, (double)fs["Camera1.cx"],
                 0, (double)fs["Camera1.fy"], (double)fs["Camera1.cy"], 0, 0, 1);
    cv::Mat dist = (cv::Mat_<double>(1,4) << (double)fs["Camera1.k1"], (double)fs["Camera1.k2"],
                    (double)fs["Camera1.p1"], (double)fs["Camera1.p2"]);
    struct Seen { int frame; cv::Vec3b bgr; cv::Point2f px; };
    std::map<ORB_SLAM3::MapPoint*, Seen> seen;

    // Main loop
    cv::Mat im;
    for(int ni=0; ni<nImages; ni++)
    {
        // Read image from file
        im = cv::imread(string(argv[3])+"/"+vstrImageFilenames[ni],cv::IMREAD_UNCHANGED); //,cv::IMREAD_UNCHANGED);
        double tframe = vTimestamps[ni];

        if(im.empty())
        {
            cerr << endl << "Failed to load image at: "
                 << string(argv[3]) << "/" << vstrImageFilenames[ni] << endl;
            return 1;
        }

        if(imageScale != 1.f)
        {
#ifdef REGISTER_TIMES
    #ifdef COMPILEDWITHC11
            std::chrono::steady_clock::time_point t_Start_Resize = std::chrono::steady_clock::now();
    #else
            std::chrono::monotonic_clock::time_point t_Start_Resize = std::chrono::monotonic_clock::now();
    #endif
#endif
            int width = im.cols * imageScale;
            int height = im.rows * imageScale;
            cv::resize(im, im, cv::Size(width, height));
#ifdef REGISTER_TIMES
    #ifdef COMPILEDWITHC11
            std::chrono::steady_clock::time_point t_End_Resize = std::chrono::steady_clock::now();
    #else
            std::chrono::monotonic_clock::time_point t_End_Resize = std::chrono::monotonic_clock::now();
    #endif
            t_resize = std::chrono::duration_cast<std::chrono::duration<double,std::milli> >(t_End_Resize - t_Start_Resize).count();
            SLAM.InsertResizeTime(t_resize);
#endif
        }

#ifdef COMPILEDWITHC11
        std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();
#else
        std::chrono::monotonic_clock::time_point t1 = std::chrono::monotonic_clock::now();
#endif

        dynFilter.SetFrame(vstrImageFilenames[ni], im.size());

        // Pass the image to the SLAM system
        SLAM.TrackMonocular(im,tframe);

#ifdef COMPILEDWITHC11
        std::chrono::steady_clock::time_point t2 = std::chrono::steady_clock::now();
#else
        std::chrono::monotonic_clock::time_point t2 = std::chrono::monotonic_clock::now();
#endif

#ifdef REGISTER_TIMES
            t_track = t_resize + std::chrono::duration_cast<std::chrono::duration<double,std::milli> >(t2 - t1).count();
            SLAM.InsertTrackTime(t_track);
#endif

        double ttrack= std::chrono::duration_cast<std::chrono::duration<double> >(t2 - t1).count();

        vTimesTrack[ni]=ttrack;
        const ORB_SLAM3::DynamicFilterStats stats = dynFilter.LastStats();
        everTracked = everTracked || SLAM.GetTrackingState() == 2;
        frameLog << ni << ',' << setprecision(6) << tframe << ',' << SLAM.GetTrackingState() << ','
                 << stats.total << ',' << stats.removed << ',' << setprecision(3) << ttrack * 1e3 << ','
                 << stats.checked << ',' << stats.restored << ',' << stats.geoOk << endl;

        if(SLAM.GetTrackingState() == 2)
        {
            const auto mps = SLAM.GetTrackedMapPoints();
            const auto kps = SLAM.GetTrackedKeyPointsUn();
            for(size_t i=0; i<mps.size() && i<kps.size(); i++)
            {
                if(!mps[i] || seen.count(mps[i])) continue;
                std::vector<cv::Point3f> ray{cv::Point3f((kps[i].pt.x-K.at<double>(0,2))/K.at<double>(0,0),
                                                         (kps[i].pt.y-K.at<double>(1,2))/K.at<double>(1,1), 1.f)};
                std::vector<cv::Point2f> px;
                cv::projectPoints(ray, cv::Vec3d(0,0,0), cv::Vec3d(0,0,0), K, dist, px);
                const int x = std::min(std::max(cvRound(px[0].x),0), im.cols-1);
                const int y = std::min(std::max(cvRound(px[0].y),0), im.rows-1);
                seen[mps[i]] = Seen{ni, im.at<cv::Vec3b>(y,x), px[0]};
            }
        }

        // Wait to load the next frame
        double T=0;
        if(ni<nImages-1)
            T = vTimestamps[ni+1]-tframe;
        else if(ni>0)
            T = tframe-vTimestamps[ni-1];

        if(ttrack<T)
            usleep((T-ttrack)*1e6);
    }

    // Stop all threads
    SLAM.Shutdown();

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

    // Save camera trajectory
    SLAM.SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");
    // per-frame trajectory (largest map; timestamps in ns). Must not be called if never initialised.
    if(everTracked)
        SLAM.SaveTrajectoryEuRoC("FrameTrajectory.txt");

    // keep only the map with the most points
    std::map<ORB_SLAM3::Map*, int> perMap;
    for(auto& kv : seen) if(!kv.first->isBad()) perMap[kv.first->GetMap()]++;
    ORB_SLAM3::Map* best = nullptr; int most = 0;
    for(auto& kv : perMap) if(kv.second > most) { most = kv.second; best = kv.first; }
    std::set<ORB_SLAM3::KeyFrame*> kfs;
    ofstream pts("points.csv");
    pts << "x,y,z,r,g,b,first_frame,observations,u,v" << endl;
    for(auto& kv : seen)
    {
        ORB_SLAM3::MapPoint* p = kv.first;
        if(p->isBad() || p->GetMap() != best) continue;
        const Eigen::Vector3f w = p->GetWorldPos();
        pts << w.x() << ',' << w.y() << ',' << w.z() << ',' << int(kv.second.bgr[2]) << ',' << int(kv.second.bgr[1])
            << ',' << int(kv.second.bgr[0]) << ',' << kv.second.frame << ',' << p->Observations() << ',' << kv.second.px.x << ',' << kv.second.px.y << endl;
        for(auto& o : p->GetObservations()) if(!o.first->isBad()) kfs.insert(o.first);
    }
    // keyframe poses in the map frame (quaternion x y z w)
    ofstream kf("keyframes.csv");
    kf << "id,timestamp,x,y,z,qx,qy,qz,qw" << endl << fixed << setprecision(7);
    for(auto* f : kfs)
    {
        const Sophus::SE3f Twc = f->GetPoseInverse();
        const Eigen::Vector3f c = Twc.translation(); const Eigen::Quaternionf q = Twc.unit_quaternion();
        kf << f->mnId << ',' << f->mTimeStamp << ',' << c.x() << ',' << c.y() << ',' << c.z() << ','
           << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << endl;
    }
    cout << "maps " << perMap.size() << " points_in_best " << most << " keyframes " << kfs.size() << endl;

    return 0;
}

void LoadImages(const string &strFile, vector<string> &vstrImageFilenames, vector<double> &vTimestamps)
{
    ifstream f;
    f.open(strFile.c_str());

    // skip first three lines
    string s0;
    getline(f,s0);
    getline(f,s0);
    getline(f,s0);

    while(!f.eof())
    {
        string s;
        getline(f,s);
        if(!s.empty())
        {
            stringstream ss;
            ss << s;
            double t;
            string sRGB;
            ss >> t;
            vTimestamps.push_back(t);
            ss >> sRGB;
            vstrImageFilenames.push_back(sRGB);
        }
    }
}
