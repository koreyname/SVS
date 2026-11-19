/**
* This file is a modified version of ORB-SLAM2.<https://github.com/raulmur/ORB_SLAM2>
*
* This file is part of DynaSLAM.
* Copyright (C) 2018 Berta Bescos <bbescos at unizar dot es> (University of Zaragoza)
* For more information see <https://github.com/bertabescos/DynaSLAM>.
*
*/


#include<iostream>
#include<algorithm>
#include<fstream>
#include<chrono>
#include <unistd.h>
#include<opencv2/core/core.hpp>

#include "Geometry.h"
#ifdef DYNA_SLAM_WITH_MASKRCNN
#include "MaskNet.h"
#endif
#include<System.h>

using namespace std;

void LoadImages(const string &strFile, vector<string> &vstrImageFilenames,
                vector<double> &vTimestamps);

int main(int argc, char **argv)
{
#ifndef DYNA_SLAM_WITH_MASKRCNN
    if(argc == 5)
    {
        cerr << endl << "This build of DynaSLAM was compiled without Mask R-CNN support." << endl;
        cerr << "Rebuild with -DDYNA_SLAM_WITH_MASKRCNN=ON to enable (path_to_masks)." << endl;
        return 1;
    }
#endif

    if(argc != 4 && argc != 5)
    {
        cerr << endl << "Usage: ./mono_tum path_to_vocabulary path_to_settings path_to_sequence (path_to_masks)" << endl;
        return 1;
    }

    // Retrieve paths to images
    vector<string> vstrImageFilenames;
    vector<double> vTimestamps;
    string strFile = string(argv[3])+"/rgb.txt";
    LoadImages(strFile, vstrImageFilenames, vTimestamps);

    int nImages = vstrImageFilenames.size();
    if(vstrImageFilenames.empty())
    {
        cerr << endl << "No images found in provided path." << endl;
        return 1;
    }

    // Initialize Mask R-CNN
#ifdef DYNA_SLAM_WITH_MASKRCNN
    DynaSLAM::SegmentDynObject* MaskNet = nullptr;
    if (argc==5)
    {
        cout << "Preparing semantic mask source..." << endl;
        MaskNet = new DynaSLAM::SegmentDynObject();
        cout << "Mask source ready; network loads on first cache miss." << endl;
    }
#endif

    // Create SLAM system. It initializes all system threads and gets ready to process frames.
#ifdef DYNA_SLAM_HEADLESS
    const bool useViewer = false;
#else
    const bool useViewer = true;
#endif
    ORB_SLAM2::System SLAM(argv[1],argv[2],ORB_SLAM2::System::MONOCULAR,useViewer);

    // Vector for tracking time statistics
    vector<float> vTimesTrack;
    vTimesTrack.resize(nImages);

    cout << endl << "-------" << endl;
    cout << "Start processing sequence ..." << endl;
    cout << "Images in the sequence: " << nImages << endl << endl;

    // Main loop
    cv::Mat im;

    // Dilation settings
    int dilation_size = 15;
    cv::Mat kernel = getStructuringElement(cv::MORPH_ELLIPSE,
                                        cv::Size( 2*dilation_size + 1, 2*dilation_size+1 ),
                                        cv::Point( dilation_size, dilation_size ) );

    for(int ni=0; ni<nImages; ni++)
    {
        // Read image from file
        im = cv::imread(string(argv[3])+"/"+vstrImageFilenames[ni],cv::IMREAD_UNCHANGED);
        double tframe = vTimestamps[ni];

        if(im.empty())
        {
            cerr << endl << "Failed to load image at: "
                 << string(argv[3]) << "/" << vstrImageFilenames[ni] << endl;
            return 1;
        }

#ifdef COMPILEDWITHC11
        std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();
#else
        std::chrono::monotonic_clock::time_point t1 = std::chrono::monotonic_clock::now();
#endif

        // Segment out the images
        cv::Mat mask = cv::Mat::ones(im.size(),CV_8U);
#ifdef DYNA_SLAM_WITH_MASKRCNN
        if(argc == 5)
        {
            cv::Mat maskRCNN;
            const string imageName = vstrImageFilenames[ni].substr(vstrImageFilenames[ni].find_last_of('/') + 1);
            maskRCNN = MaskNet->GetSegmentation(im,string(argv[4]),imageName); //0 background y 1 foreground
            cv::Mat maskRCNNdil = maskRCNN.clone();
            cv::dilate(maskRCNN,maskRCNNdil, kernel);
            mask = mask - maskRCNNdil;
        }
#endif

        // Pass the image to the SLAM system
        SLAM.TrackMonocular(im, mask, tframe);

#ifdef COMPILEDWITHC11
        std::chrono::steady_clock::time_point t2 = std::chrono::steady_clock::now();
#else
        std::chrono::monotonic_clock::time_point t2 = std::chrono::monotonic_clock::now();
#endif

        double ttrack= std::chrono::duration_cast<std::chrono::duration<double> >(t2 - t1).count();

        vTimesTrack[ni]=ttrack;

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

#ifdef DYNA_SLAM_WITH_MASKRCNN
    delete MaskNet;
#endif

    return 0;
}

void LoadImages(const string &strFile, vector<string> &vstrImageFilenames, vector<double> &vTimestamps)
{
    ifstream f;
    f.open(strFile.c_str());

    string s;
    while(getline(f,s))
    {
        if(!s.empty() && s[0] != '#')
        {
            stringstream ss(s);
            double t;
            string sRGB;
            if(ss >> t >> sRGB)
            {
                vTimestamps.push_back(t);
                vstrImageFilenames.push_back(sRGB);
            }
        }
    }
}
