/*
 * Coded by thegoodhen 2019, theegodhen@gmail.com
 * Released under GNU GPL 3, see file LICENCE for more info.
 *
 * Focal length estimation based on "Using Vanishing Points for Camera Calibration and Coarse 3D Reconstruction from a Single Image" by E. Guillou, D. Meneveaux, E. Maisel, K. Bouatouch.
 * Based around the AprilTags library by University of Michigan.
 * Copyright notice from AprilTags library below:
 * */


/* Copyright (C) 2013-2016, The Regents of The University of Michigan.
All rights reserved.

This software was developed in the APRIL Robotics Lab under the
direction of Edwin Olson, ebolson@umich.edu. This software may be
available under alternative licensing terms; contact the address above.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this
   list of conditions and the following disclaimer.
2. Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the documentation
   and/or other materials provided with the distribution.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR
ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

The views and conclusions contained in the software and documentation are those
of the authors and should not be interpreted as representing official policies,
either expressed or implied, of the Regents of The University of Michigan.
*/


#include <algorithm>
#include <atomic>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <memory>
#include <mutex>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "solver.h"

extern "C"{
#include "apriltag.h"
#include "tag16h5.h"
#include "tag25h9.h"
#include "tag36h10.h"
#include "tag36h11.h"
#include "tagCircle21h7.h"
#include "tagCircle49h12.h"
#include "tagCustom48h12.h"
#include "tagStandard41h12.h"
#include "tagStandard52h13.h"

#include "common/getopt.h"
#include "common/g2d.h"
#include "common/zarray.h"
}

struct Family
{
  const char* name;
  apriltag_family_t* (*create)();
  void (*destroy)(apriltag_family_t*);
  int bitsCorrected;
};

const Family FAMILIES[]={
  {"tag36h11", tag36h11_create, tag36h11_destroy, 1},
  {"tag36h10", tag36h10_create, tag36h10_destroy, 1},
  {"tag25h9", tag25h9_create, tag25h9_destroy, 1},
  {"tag16h5", tag16h5_create, tag16h5_destroy, 0},//with so few bits, correcting errors would find tags everywhere
  {"tagCircle21h7", tagCircle21h7_create, tagCircle21h7_destroy, 1},
  {"tagCircle49h12", tagCircle49h12_create, tagCircle49h12_destroy, 1},
  {"tagCustom48h12", tagCustom48h12_create, tagCustom48h12_destroy, 1},
  {"tagStandard41h12", tagStandard41h12_create, tagStandard41h12_destroy, 1},
  {"tagStandard52h13", tagStandard52h13_create, tagStandard52h13_destroy, 1},
};

struct Frame
{
  std::string name;//empty for videos
  long long number;//the number in the filename or the position in the video, which is also the frame number in the track
  bool loaded=false;
  bool blurry=false;//the tag was only found after scaling the image down
  cv::Size size;
  std::vector<Observation> tags;
};

struct Footage
{
  std::string path;//a video, or a folder ending with a slash
  bool isVideo;
  std::deque<Frame> frames;//for a video, this is filled while reading it for the first time

  /** Return the path for a file we create; it is placed in the folder with the images, or next to the video. */
  std::string outputPath(const std::string &name) const
  {
    return isVideo ? std::filesystem::path(path).replace_extension().string()+"_"+name : path+name;
  }
};

struct Settings
{
  const Family* family;
  int threads;
  bool quick;
};

/**
 * Given two vanishing points (m, n) of perpendicular directions and the principal point (usually the center of the image), calculate the focal length in pixels and return it.
 * The result is NaN if the points are not consistent with any focal length.
 * Focal length estimation based on "Using Vanishing Points for Camera Calibration and Coarse 3D Reconstruction from a Single Image" by E. Guillou, D. Meneveaux, E. Maisel, K. Bouatouch.
 * */
double getPixelFFromIntersections(const double* principal, const double* m, const double* n)
{
  return sqrt(-(m[0]-principal[0])*(n[0]-principal[0])-(m[1]-principal[1])*(n[1]-principal[1]));
}

/*
 * Calculate the pixel focal length, based on the observed tag and the principal point. Return -1 if this view of the tag doesn't allow it.
 * */
double getPixelF(const Observation &tag, const double* principal)
{
  double p[4][2];
  double c[2]={0,0};
  for(int i=0; i<4; i++)
  {
    for(int j=0; j<2; j++)
    {
      p[i][j]=tag.corners[i][j];
      c[j]+=p[i][j]/4;
    }
  }
  g2d_line_t lAB, lCD, lAD, lBC;
  g2d_line_init_from_points(&lAB, p[0], p[1]);
  g2d_line_init_from_points(&lCD, p[2], p[3]);
  g2d_line_init_from_points(&lAD, p[0], p[3]);
  g2d_line_init_from_points(&lBC, p[1], p[2]);

  double m[2];
  double n[2];
  if(!g2d_line_intersect_line(&lAB, &lCD, m) || !g2d_line_intersect_line(&lAD, &lBC, n))
  {
    return -1;
  }

  //If the intersections are "too far", this suggest the lines being close to parallel. In such cases, the result is numerically unstable and should be discarded.
  double dist1=hypot(c[0]-m[0], c[1]-m[1]);
  double dist2=hypot(c[0]-n[0], c[1]-n[1]);
  double thres=5*principal[0];//since the principal point is in the middle of the image, we can use it to dynamically adjust the threshold based on the resolution
  if(dist1>=thres || dist2>=thres)
  {
    return -1;
  }
  double pixelF=getPixelFFromIntersections(principal, m, n);
  return pixelF>0 ? pixelF : -1;
}

/**
 * Given a non-empty std::vector of double values, calculate the median value and return it.
 * */
double calculateMedian(std::vector<double> theVec)
{
  std::sort(theVec.begin(),theVec.end());
  size_t mid=theVec.size()/2;
  return theVec.size()%2==0 ? (theVec[mid-1]+theVec[mid])/2 : theVec[mid];
}

/**
 * Given a filename, decide whether it is acceptable as a frame of a sequence. To pass the test, the file needs to have a valid image suffix and has to contain a number.
 * The last number is the frame number, just like in Blender: "shot2_0013.png" is frame 13.
 * */
bool parseFrame(const std::string &fileName, Frame* frame)
{
  size_t dot=fileName.rfind('.');
  if(dot==std::string::npos)
  {
    return false;
  }
  std::string suffix=fileName.substr(dot+1);
  std::transform(suffix.begin(),suffix.end(),suffix.begin(),[](unsigned char c){return tolower(c);});
  const std::vector<std::string> suffixes={"jpg","jpeg","jp2","png","bmp","dib"};
  if(std::find(suffixes.begin(),suffixes.end(),suffix)==suffixes.end())
  {
    return false;
  }

  std::string stem=fileName.substr(0,dot);
  size_t last=stem.find_last_of("0123456789");
  if(last==std::string::npos)
  {
    return false;
  }
  size_t beforeFirst=stem.find_last_not_of("0123456789",last);
  size_t first=beforeFirst==std::string::npos ? 0 : beforeFirst+1;
  frame->name=fileName;
  frame->number=strtoll(stem.substr(first,last-first+1).c_str(),NULL,10);
  return true;
}

/**
 * Given a path to some folder, find the images that contain a number in their name and return them, sorted by that number.
 * */
std::deque<Frame> getSortedFrames(const std::string &path)
{
  std::deque<Frame> frames;
  std::error_code error;
  for(std::filesystem::directory_iterator it(path,error), end; !error && it!=end; it.increment(error))
  {
    Frame frame;
    if(parseFrame(it->path().filename().string(),&frame))
    {
      frames.push_back(frame);
    }
  }
  if(error)
  {
    fprintf(stderr,"ERROR: couldn't read the folder %s: %s\n",path.c_str(),error.message().c_str());
  }
  std::sort(frames.begin(),frames.end(),[](const Frame &a, const Frame &b)
  {
    return a.number!=b.number ? a.number<b.number : a.name<b.name;
  });
  return frames;
}

/**
 * Goes through the images of the footage. Can be used from several threads at once.
 * */
class FrameReader
{
public:
  FrameReader(Footage &footage, int imreadFlags) : footage(footage), imreadFlags(imreadFlags)
  {
    if(footage.isVideo)
    {
      video.open(footage.path);
    }
  }

  double fps()
  {
    double fps=footage.isVideo ? video.get(cv::CAP_PROP_FPS) : 0;
    return fps>0 ? fps : 24;
  }

  /** Return the next frame, or NULL at the end. The image is empty if it couldn't be loaded. */
  Frame* next(cv::Mat &img)
  {
    Frame* frame;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if(footage.isVideo)
      {
        cv::Mat decoded;
        if(!video.isOpened() || !video.read(decoded))
        {
          return NULL;
        }
        img=decoded;
        if(position==footage.frames.size())
        {
          Frame added;
          added.number=(long long)position+1;
          footage.frames.push_back(added);
        }
      }
      if(position==footage.frames.size())
      {
        return NULL;
      }
      frame=&footage.frames[position++];//a deque doesn't move its elements when it grows
    }
    if(!footage.isVideo)
    {
      img=cv::imread(footage.path+frame->name, imreadFlags);
    }
    return frame;
  }

private:
  Footage &footage;
  int imreadFlags;
  cv::VideoCapture video;
  size_t position=0;
  std::mutex mutex;
};

/**
 * Call the function with the number of the thread, the frame and its image for all frames, in parallel.
 * */
void forEachFrame(Footage &footage, int imreadFlags, int threadCount, const char* progress, const std::function<void(int,Frame&,cv::Mat&)> &function)
{
  FrameReader reader(footage, imreadFlags);
  std::mutex progressMutex;
  size_t done=0;
  std::vector<std::thread> threads;
  for(int i=0; i<threadCount; i++)
  {
    threads.emplace_back([&,i]()
    {
      cv::Mat img;
      while(Frame* frame=reader.next(img))
      {
        function(i, *frame, img);
        std::lock_guard<std::mutex> lock(progressMutex);
        printf("\r%s %zu images",progress,++done);
        fflush(stdout);
      }
    });
  }
  for(std::thread &thread : threads)
  {
    thread.join();
  }
  printf("\n");
}

/**
 *
 * Convert rotation matrix to Euler angles (x, y, z).
 **/
cv::Vec3d getEulers(const cv::Matx33d &R)
{
  if(fabs(R(2,0))<1)
  {
    return cv::Vec3d(atan2(R(2,1),R(2,2)), asin(-R(2,0)), atan2(R(1,0),R(0,0)));
  }
  return cv::Vec3d(0, R(2,0)<0 ? CV_PI/2 : -CV_PI/2, atan2(-R(0,1),R(1,1)));//gimbal lock
}

/**
 * The detectors for all threads. They can't be shared, but the tables for decoding the tags can.
 * */
class Detectors
{
public:
  explicit Detectors(const Settings &settings) : settings(settings), tf(settings.family->create())
  {
    for(int i=0; i<settings.threads; i++)
    {
      apriltag_detector_t* td=apriltag_detector_create();
      apriltag_detector_add_family_bits(td, tf, settings.family->bitsCorrected);
      td->nthreads=1;//we run one detector per core instead, which scales better
      detectors.push_back(td);
    }
  }
  Detectors(const Detectors&)=delete;
  ~Detectors()
  {
    for(apriltag_detector_t* td : detectors)
    {
      apriltag_detector_destroy(td);
    }
    settings.family->destroy(tf);
  }

  /**
   * Attempt to detect the tag with the given id (or any tags, if the id is -1) in the image at 100% scale (50% in quick mode). If this fails, scale the image down twice and attempt to do it again.
   * If it still fails, scale down to quarter the original size and reattempt.
   * Detecting the tag on a lower resolution image is more robust to motion blur, but yields less accurate results.
   *
   * Store the tags in the frame.
   * */
  void detect(int thread, const cv::Mat &img, int tagId, Frame &frame)
  {
    frame.loaded=!img.empty();
    if(img.empty())
    {
      return;
    }
    frame.size=img.size();
    cv::Mat gray=img;
    if(img.channels()!=1)
    {
      cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    }
    image_u8_t im={gray.cols, gray.rows, (int32_t)gray.step, gray.data};
    apriltag_detector_t* td=detectors[thread];
    const int firstDecimate=settings.quick ? 2 : 1;
    for(int decimate=firstDecimate; decimate<=4 && frame.tags.empty(); decimate*=2)
    {
      td->quad_decimate=(float)decimate;
      zarray_t* detections=apriltag_detector_detect(td, &im);
      float clarity=0;
      for(int i=0; i<zarray_size(detections); i++)
      {
        apriltag_detection_t* det;
        zarray_get(detections,i,&det);
        Observation tag;
        tag.id=det->id;
        const double margin=img.cols/200.0;
        tag.nearEdge=false;
        for(int j=0; j<4; j++)
        {
          tag.corners[j]=cv::Vec2d(det->p[j][0],det->p[j][1]);
          tag.nearEdge=tag.nearEdge || det->p[j][0]<margin || det->p[j][1]<margin || det->p[j][0]>img.cols-margin || det->p[j][1]>img.rows-margin;
        }
        //The detections are sorted by id. If there are several with the same one, only the clearest is the tag.
        bool isCopy=!frame.tags.empty() && frame.tags.back().id==det->id;
        if((tagId==-1 || det->id==tagId) && !isCopy)
        {
          frame.tags.push_back(tag);
          clarity=det->decision_margin;
        }
        else if(isCopy && det->decision_margin>clarity)
        {
          frame.tags.back()=tag;
          clarity=det->decision_margin;
        }
      }
      apriltag_detections_destroy(detections);
      frame.blurry=decimate!=firstDecimate;
    }
  }

private:
  const Settings &settings;
  apriltag_family_t* tf;
  std::vector<apriltag_detector_t*> detectors;
};

/**
 * Removes the lens distortion from images.
 * */
class Undistorter
{
public:
  Undistorter(const Camera &camera, cv::Size size) : size(size)
  {
    //for OpenCV, the center of the first pixel is at 0, for AprilTag at 0.5
    cv::Matx33d K(camera.f,0,camera.cx-0.5, 0,camera.f,camera.cy-0.5, 0,0,1);
    cv::initUndistortRectifyMap(K, cv::Vec4d(camera.k1,camera.k2,0,0), cv::noArray(), K, size, CV_16SC2, mapX, mapY);
  }

  /** Images of a different size are left alone. */
  void apply(cv::Mat &img) const
  {
    if(img.size()==size)
    {
      cv::Mat undistorted;
      cv::remap(img, undistorted, mapX, mapY, cv::INTER_CUBIC);
      img=undistorted;
    }
  }

private:
  cv::Size size;
  cv::Mat mapX;
  cv::Mat mapY;
};

/**
 * Write the images as a camera without lens distortion would have taken them. Return the path to the first tracked one, or an empty string on failure.
 * */
std::string writeUndistorted(Footage &footage, const Undistorter &undistorter, cv::Size size, int threads, long long firstTracked)
{
  std::string folder=footage.outputPath("undistorted/");
  std::error_code error;
  std::filesystem::create_directories(folder, error);
  auto getName=[&](const Frame &frame)
  {
    if(!frame.name.empty())
    {
      return folder+frame.name.substr(0,frame.name.rfind('.'))+".png";
    }
    char name[32];
    snprintf(name,sizeof(name),"%04lld.png",frame.number);
    return folder+name;
  };

  std::atomic<bool> failed{false};
  std::string first;
  forEachFrame(footage, cv::IMREAD_COLOR|cv::IMREAD_ANYDEPTH, threads, "Undistorted", [&](int, Frame &frame, cv::Mat &img)
  {
    if(img.size()!=size)
    {
      return;
    }
    undistorter.apply(img);
    std::string name=getName(frame);
    if(!cv::imwrite(name, img))
    {
      failed=true;
    }
    if(frame.number==firstTracked)
    {
      first=name;
    }
  });
  if(failed)
  {
    fprintf(stderr,"ERROR: couldn't write the undistorted images to %s\n",folder.c_str());
    return "";
  }
  return first;
}

/**
 * Write a folder which COLMAP and Meshroom can turn into a 3D model, without having to find out where the camera was: some of the images without lens distortion, and the cameras in the formats of both programs.
 * One unit is one meter, and the first tag is the origin. Return whether it worked.
 * */
bool writePhotogrammetry(Footage &footage, const Undistorter* undistorter, const Camera &camera, cv::Size size, double fmm, double sensorWidth, int threads, const CameraPoses &poses, size_t maxImages)
{
  std::vector<size_t> tracked, sharp;
  for(size_t i=0; i<poses.size(); i++)
  {
    if(poses[i])
    {
      tracked.push_back(i);
      if(!footage.frames[i].blurry)
      {
        sharp.push_back(i);
      }
    }
  }
  const std::vector<size_t> chosen=pickEvenly(sharp.empty() ? tracked : sharp, maxImages);
  auto getName=[](size_t position)
  {
    char name[32];
    snprintf(name,sizeof(name),"%06zu.jpg",position+1);//COLMAP numbers the images in the order of their names, starting at 1
    return std::string(name);
  };
  std::map<const Frame*,size_t> positions;
  for(size_t i=0; i<chosen.size(); i++)
  {
    positions[&footage.frames[chosen[i]]]=i;
  }

  //Images from a previous run would end up in the 3D model.
  const std::string folder=footage.outputPath("photogrammetry");
  if(std::filesystem::exists(folder))
  {
    fprintf(stderr,"ERROR: %s already exists. Delete or rename it first.\n",folder.c_str());
    return false;
  }
  std::error_code error;
  std::filesystem::create_directories(folder+"/images", error);
  std::filesystem::create_directories(folder+"/sparse/0", error);
  std::atomic<bool> failed{false};
  forEachFrame(footage, cv::IMREAD_COLOR, threads, "Exported", [&](int, Frame &frame, cv::Mat &img)
  {
    std::map<const Frame*,size_t>::const_iterator position=positions.find(&frame);
    if(position!=positions.end())
    {
      if(undistorter!=NULL)
      {
        undistorter->apply(img);
      }
      if(!cv::imwrite(folder+"/images/"+getName(position->second), img, {cv::IMWRITE_JPEG_QUALITY,95}))
      {
        failed=true;
      }
    }
  });

  std::ofstream cameras(folder+"/sparse/0/cameras.txt"), images(folder+"/sparse/0/images.txt"), points(folder+"/sparse/0/points3D.txt"), sfm(folder+"/cameras.sfm"), scene(folder+"/meshroom.mg");
  std::string absolute;//Meshroom doesn't support relative paths
  for(char c : std::filesystem::absolute(folder, error).generic_string())
  {
    absolute+=c=='"' || c=='\\' ? std::string("\\")+c : std::string(1,c);
  }
  for(std::ofstream* file : {&cameras,&images,&sfm})
  {
    file->precision(12);
  }
  cameras<<"1 PINHOLE "<<size.width<<" "<<size.height<<" "<<camera.f<<" "<<camera.f<<" "<<camera.cx<<" "<<camera.cy<<"\n";
  sfm<<"{\n\"version\": [1,2,11],\n\"intrinsics\": [{\"intrinsicId\": 1, \"width\": "<<size.width<<", \"height\": "<<size.height
     <<", \"sensorWidth\": "<<sensorWidth<<", \"sensorHeight\": "<<sensorWidth*size.height/size.width
     <<", \"serialNumber\": \"AprilTools\", \"type\": \"pinhole\", \"distortionType\": \"none\", \"undistortionType\": \"none\", \"initializationMode\": \"calibrated\", \"initialFocalLength\": "<<fmm<<", \"focalLength\": "<<fmm
     <<", \"pixelRatio\": 1, \"pixelRatioLocked\": true, \"offsetLocked\": true, \"scaleLocked\": true, \"principalPoint\": [0,0], \"distortionParams\": \"\", \"undistortionParams\": \"\", \"undistortionOffset\": [0,0], \"locked\": true}],\n\"views\": [";
  for(size_t i=0; i<chosen.size(); i++)
  {
    sfm<<(i>0 ? ",\n" : "\n")<<"{\"viewId\": "<<i+1<<", \"poseId\": "<<i+1<<", \"frameId\": "<<i+1<<", \"intrinsicId\": 1, \"path\": \""<<absolute<<"/images/"<<getName(i)
       <<"\", \"width\": "<<size.width<<", \"height\": "<<size.height<<"}";
  }
  sfm<<"],\n\"poses\": [";
  for(size_t i=0; i<chosen.size(); i++)
  {
    const Pose &pose=*poses[chosen[i]];
    cv::Vec3d axis;
    cv::Rodrigues(pose.R, axis);
    double angle=cv::norm(axis);
    cv::Vec3d q=angle>0 ? axis*(sin(angle/2)/angle) : axis;
    //the second line is for the features, which COLMAP finds itself
    images<<i+1<<" "<<cos(angle/2)<<" "<<q[0]<<" "<<q[1]<<" "<<q[2]<<" "<<pose.t[0]<<" "<<pose.t[1]<<" "<<pose.t[2]<<" 1 "<<getName(i)<<"\n\n";

    cv::Vec3d center=pose.inverse().t;
    sfm<<(i>0 ? ",\n" : "\n")<<"{\"poseId\": "<<i+1<<", \"pose\": {\"transform\": {\"rotation\": [";
    for(int j=0; j<9; j++)
    {
      sfm<<(j>0 ? "," : "")<<pose.R(j%3,j/3);//column by column
    }
    sfm<<"], \"center\": ["<<center[0]<<","<<center[1]<<","<<center[2]<<"]}, \"locked\": true}}";
  }
  sfm<<"]\n}\n";

  //Meshroom's default pipeline, but starting with our cameras instead of estimating them
  scene<<R"({"header": {"releaseVersion": "2025.1.0", "fileVersion": "2.0", "template": true, "nodesVersions": {
"FeatureExtraction": "1.3", "ImageMatching": "2.0", "FeatureMatching": "2.0", "SfMTriangulation": "1.0", "PrepareDenseScene": "3.1", "DepthMap": "5.0", "DepthMapFilter": "4.0", "Meshing": "7.0", "MeshFiltering": "3.0", "Texturing": "6.0"}},
"graph": {
"FeatureExtraction_1": {"nodeType": "FeatureExtraction", "position": [0,0], "inputs": {"input": ")"<<absolute<<R"(/cameras.sfm"}},
"ImageMatching_1": {"nodeType": "ImageMatching", "position": [200,0], "inputs": {"input": "{FeatureExtraction_1.input}", "featuresFolders": ["{FeatureExtraction_1.output}"]}},
"FeatureMatching_1": {"nodeType": "FeatureMatching", "position": [400,0], "inputs": {"input": "{ImageMatching_1.input}", "featuresFolders": "{ImageMatching_1.featuresFolders}", "imagePairsList": "{ImageMatching_1.output}", "describerTypes": "{FeatureExtraction_1.describerTypes}"}},
"SfMTriangulation_1": {"nodeType": "SfMTriangulation", "position": [600,0], "inputs": {"input": "{FeatureMatching_1.input}", "featuresFolders": "{FeatureMatching_1.featuresFolders}", "matchesFolders": ["{FeatureMatching_1.output}"], "describerTypes": "{FeatureMatching_1.describerTypes}"}},
"PrepareDenseScene_1": {"nodeType": "PrepareDenseScene", "position": [800,0], "inputs": {"input": "{SfMTriangulation_1.output}"}},
"DepthMap_1": {"nodeType": "DepthMap", "position": [1000,0], "inputs": {"input": "{PrepareDenseScene_1.input}", "imagesFolder": "{PrepareDenseScene_1.output}"}},
"DepthMapFilter_1": {"nodeType": "DepthMapFilter", "position": [1200,0], "inputs": {"input": "{DepthMap_1.input}", "depthMapsFolder": "{DepthMap_1.output}"}},
"Meshing_1": {"nodeType": "Meshing", "position": [1400,0], "inputs": {"input": "{DepthMapFilter_1.input}", "depthMapsFolder": "{DepthMapFilter_1.output}"}},
"MeshFiltering_1": {"nodeType": "MeshFiltering", "position": [1600,0], "inputs": {"inputMesh": "{Meshing_1.outputMesh}"}},
"Texturing_1": {"nodeType": "Texturing", "position": [1800,0], "inputs": {"input": "{Meshing_1.output}", "imagesFolder": "{DepthMap_1.imagesFolder}", "inputMesh": "{MeshFiltering_1.outputMesh}"}}
}}
)";
  for(std::ofstream* file : {&cameras,&images,&points,&sfm,&scene})
  {
    file->close();
    failed=failed || file->fail();
  }
  if(failed)
  {
    fprintf(stderr,"ERROR: couldn't write everything to %s\n",folder.c_str());
    return false;
  }
  printf("Exported %zu images and their cameras for COLMAP and Meshroom to: %s\n",chosen.size(),folder.c_str());
  return true;
}

/**
 * Write a video that shows where the tags are according to the track. Return whether it worked.
 * */
bool writePreview(Footage &footage, const Camera &camera, const Undistorter* undistorter, cv::Size size, const TagMap &tags, const CameraPoses &poses, double tagSize)
{
  std::string path=footage.outputPath("preview.mp4");
  double scale=std::min(1.0, 1920.0/std::max(size.width,size.height));
  cv::Size outputSize(cvRound(size.width*scale/2)*2, cvRound(size.height*scale/2)*2);
  FrameReader reader(footage, cv::IMREAD_COLOR);
  cv::VideoWriter writer(path, cv::VideoWriter::fourcc('m','p','4','v'), reader.fps(), outputSize);
  if(!writer.isOpened())
  {
    fprintf(stderr,"ERROR: couldn't write %s\n",path.c_str());
    return false;
  }

  const std::vector<cv::Vec3d> corners=tagCorners(tagSize);
  const int thickness=std::max(1,outputSize.width/640);
  const cv::Scalar green(0,255,0), yellow(0,255,255), red(0,0,255);
  cv::Mat img;
  cv::Mat output;
  size_t i=0;
  while(Frame* frame=reader.next(img))
  {
    const std::optional<Pose> &pose=poses[i++];
    if(img.empty())
    {
      continue;
    }
    if(undistorter!=NULL)
    {
      undistorter->apply(img);
    }
    cv::resize(img, output, outputSize, 0, 0, cv::INTER_AREA);
    auto line=[&](const cv::Vec3d &from, const cv::Vec3d &to, const cv::Scalar &color)
    {
      std::optional<cv::Vec2d> a=camera.project(*pose*from);
      std::optional<cv::Vec2d> b=camera.project(*pose*to);
      if(a && b && cv::norm(*a)<1e5 && cv::norm(*b)<1e5)
      {
        cv::line(output, cv::Point2d(*a*scale), cv::Point2d(*b*scale), color, thickness, cv::LINE_AA);
      }
    };
    auto text=[&](const std::string &string, cv::Point position, const cv::Scalar &color)
    {
      cv::putText(output, string, position, cv::FONT_HERSHEY_SIMPLEX, 0.6*thickness, cv::Scalar(0,0,0), thickness*3, cv::LINE_AA);
      cv::putText(output, string, position, cv::FONT_HERSHEY_SIMPLEX, 0.6*thickness, color, thickness, cv::LINE_AA);
    };
    if(pose)
    {
      //yellow tags are hidden or weren't detected, but this is where they should be
      for(const std::pair<const int,Pose> &tag : tags)
      {
        bool seen=std::any_of(frame->tags.begin(),frame->tags.end(),[&](const Observation &o){return o.id==tag.first;});
        for(int corner=0; corner<4; corner++)
        {
          line(tag.second*corners[corner], tag.second*corners[(corner+1)%4], seen ? green : yellow);
        }
        std::optional<cv::Vec2d> center=camera.project(*pose*tag.second.t);
        if(center && cv::norm(*center)<1e5)
        {
          text(std::to_string(tag.first), cv::Point2d(*center*scale), seen ? green : yellow);
        }
      }
      line({0,0,0}, {tagSize,0,0}, red);
      line({0,0,0}, {0,-tagSize,0}, green);
      line({0,0,0}, {0,0,-tagSize}, cv::Scalar(255,0,0));
    }
    text(std::to_string(frame->number)+(pose ? "" : " NOT TRACKED"), cv::Point(10*thickness,25*thickness), pose ? green : red);
    writer.write(output);
  }
  writer.release();
  printf("Preview saved to: %s\n",path.c_str());
  return true;
}

/**
 * Write the track in the format our Blender plugin understands. Return whether it worked.
 * */
bool writeTrack(const std::string &path, const std::string &firstImage, double fmm, double sensorWidth, double tagSize, const std::deque<Frame> &frames, const CameraPoses &poses)
{
  FILE* fptr=fopen(path.c_str(),"w");
  if(fptr==NULL)
  {
    perror(("ERROR: couldn't write "+path).c_str());
    return false;
  }
  fprintf(fptr,"%s\n",firstImage.c_str());
  fprintf(fptr,"%.6f,%.6f,%.6f,0,0,0,0\n",fmm,sensorWidth,tagSize);//padding for easier import
  for(size_t i=0; i<frames.size(); i++)
  {
    if(poses[i])
    {
      cv::Vec3d e=getEulers(poses[i]->R);
      const cv::Vec3d &t=poses[i]->t;
      fprintf(fptr,"%lld,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",frames[i].number,e[2],e[1],e[0],t[0],t[1],t[2]);
    }
  }
  bool writeFailed=ferror(fptr);
  if(fclose(fptr)!=0 || writeFailed)
  {
    fprintf(stderr,"ERROR: couldn't write %s, the track is incomplete.\n",path.c_str());
    return false;
  }
  printf("Camera track saved to: %s\n",path.c_str());
  return true;
}

/**
 * Read a numeric option, which has to be positive if specified. Return -1 if it was not.
 * */
double getPositiveOption(getopt_t* getopt, const char* name)
{
  if(!getopt_was_specified(getopt,name))
  {
    return -1;
  }
  double value=getopt_get_double(getopt,name);
  if(!(value>0))
  {
    fprintf(stderr,"ERROR: --%s has to be a positive number.\n",name);
    exit(1);
  }
  return value;
}

/**
 * Return whether the tag looks like it was cut off by the edge of the image. In that case, its corners are not where they would be for a square.
 * */
bool isCutOff(const Observation &tag, const Camera &camera, double tagSize)
{
  if(!tag.nearEdge)
  {
    return false;
  }
  std::vector<View> view={{0,{tag}}};
  TagMap single;
  single[tag.id]=Pose();
  CameraPoses pose=solvePoses(view, single, camera, tagSize);
  return !(medianError(view, single, pose, camera, tagSize)<camera.f/2000);
}

/**
 * Estimate the focal length and optionally the lens distortion, and print them. Return the exit code.
 * */
int estimateLens(std::vector<View> views, int referenceId, bool multiTag, bool distortion, Camera camera, const char* program)
{
  double principal[2]={camera.cx, camera.cy};
  std::vector<double> focalLengths;
  std::vector<View> singles;//each tag on its own
  for(View &view : views)
  {
    //without knowing the lens, we can't tell if they are cut off
    view.tags.erase(std::remove_if(view.tags.begin(),view.tags.end(),[](const Observation &tag){return tag.nearEdge;}),view.tags.end());
    for(const Observation &tag : view.tags)
    {
      singles.push_back({view.frame, {tag}});
      singles.back().tags[0].id=0;
      double pixelF=getPixelF(tag, principal);
      if(pixelF>0)
      {
        focalLengths.push_back(pixelF);
      }
    }
  }
  if(!distortion)
  {
    if(focalLengths.empty())
    {
      fprintf(stderr,"ERROR: couldn't estimate the focal length. Use footage where the tag is seen at an angle, not straight on.\n");
      return 1;
    }
    camera.f=calculateMedian(focalLengths);
    printf("Focal length estimation complete, based on %zu views of a tag. Best guess: %.2f px. Use %s --path PATH_TO_FOOTAGE --focal-length-pixels %.2f --tag-size TAG_SQUARE_SIZE_IN_MILLIMETERS to track your footage now.\n", focalLengths.size(), camera.f, program, camera.f);
    return 0;
  }

  const double tagSize=1;//the size doesn't matter for the lens
  LensUncertainty uncertainty;
  double bestError=INFINITY;
  const Camera unknown=camera;
  for(double guess : {0.5,0.75,1.0,1.5,2.5,4.0})//from wide-angle to telephoto lenses
  {
    Camera candidate=unknown;
    candidate.f=guess*2*std::max(camera.cx,camera.cy);
    LensUncertainty candidateUncertainty;
    TagMap single;
    single[0]=Pose();
    CameraPoses poses=solvePoses(singles, single, candidate, tagSize);
    refineAll(singles, 0, single, poses, candidate, tagSize, &candidateUncertainty);
    double error=medianError(singles, single, poses, candidate, tagSize);
    if(error<bestError)
    {
      bestError=error;
      camera=candidate;
      uncertainty=candidateUncertainty;
    }
  }
  if(multiTag)
  {
    TagMap tags=buildTagMap(views, referenceId, camera, tagSize);
    CameraPoses poses=solvePoses(views, tags, camera, tagSize);
    refineAll(views, referenceId, tags, poses, camera, tagSize, &uncertainty);
  }
  printf("Focal length: %.2f px (+- %.2f)\n",camera.f,uncertainty.f);
  printf("Distortion: k1 = %.5f (+- %.5f), k2 = %.5f (+- %.5f)\n",camera.k1,uncertainty.k1,camera.k2,uncertainty.k2);
  if(!(uncertainty.f<0.01*camera.f && uncertainty.k1<0.02))
  {
    fprintf(stderr,"ERROR: this is too uncertain to be useful. Use footage where the tag fills a large part of the image, gets close to its corners and is seen from many angles.\n");
    return 1;
  }
  printf("Use %s --path PATH_TO_FOOTAGE --focal-length-pixels %.2f --distortion %.5f,%.5f --undistort --tag-size TAG_SQUARE_SIZE_IN_MILLIMETERS to track your footage now.\n",program,camera.f,camera.k1,camera.k2);
  return 0;
}

int main(int argc, char *argv[])
{
  getopt_t *getopt = getopt_create();

  getopt_add_bool(getopt, 'h', "help", 0, "Show this help");
  getopt_add_string(getopt, 'p', "path", "", "Path to the video, or to the folder with the image sequence");
  getopt_add_double(getopt, 'f', "focal-length-mm", "-1", "Focal length in mm");
  getopt_add_double(getopt, 'F', "focal-length-pixels", "-1", "Focal length in pixels");
  getopt_add_double(getopt, 'w', "sensor-width", "-1", "Camera sensor width in mm");
  getopt_add_double(getopt, 's', "tag-size", "-1", "Tag size (black border, side of the square) in mm");
  getopt_add_string(getopt, 'a', "family", FAMILIES[0].name, "Tag family");
  getopt_add_bool(getopt, 'm', "multi-tag", 0, "Track the camera using all tags together. They have to be the same size and must not move relative to each other.");
  getopt_add_string(getopt, 'd', "distortion", "", "Lens distortion as K1,K2 (the radial distortion coefficients used by OpenCV)");
  getopt_add_bool(getopt, 'u', "undistort", 0, "Write a copy of the images without the lens distortion and use it as the footage in Blender");
  getopt_add_bool(getopt, 'v', "preview", 0, "Write a video that shows the tracked tags");
  getopt_add_bool(getopt, 'g', "photogrammetry", 0, "Write a folder for making a 3D model with COLMAP or Meshroom");
  getopt_add_int(getopt, 'i', "max-images", "200", "Maximum number of images for --photogrammetry");
  getopt_add_bool(getopt, 'e', "estimate-focal-length", 0, "Do not track the marker; instead, estimate the camera focal length in pixels from the provided footage.");
  getopt_add_bool(getopt, 'l', "estimate-lens", 0, "Like --estimate-focal-length, but estimate the lens distortion, too");
  getopt_add_bool(getopt, 'q', "quick", 0, "Speed up the process at the expense of reduced accuracy.");
  getopt_add_int(getopt, 't', "threads", "0", "Number of threads; the default is one per core, but at most 8");

  bool parsed=getopt_parse(getopt, argc, argv, 1);
  if(!parsed || getopt_get_bool(getopt, "help"))
  {
    printf("Usage: %s --path FOLDER_OR_VIDEO [options]\n", argv[0]);
    getopt_do_usage(getopt);
    return parsed ? 0 : 1;
  }

  Footage footage;
  footage.path=getopt_get_string(getopt, "path");
  Settings settings;
  settings.quick=getopt_get_bool(getopt, "quick");
  settings.threads=getopt_get_int(getopt, "threads");
  std::string familyName=getopt_get_string(getopt, "family");
  std::string distortion=getopt_get_string(getopt, "distortion");
  bool multiTag=getopt_get_bool(getopt, "multi-tag");
  bool undistort=getopt_get_bool(getopt, "undistort");
  bool preview=getopt_get_bool(getopt, "preview");
  bool photogrammetry=getopt_get_bool(getopt, "photogrammetry");
  int maxImages=getopt_get_int(getopt, "max-images");
  bool estimateDistortion=getopt_get_bool(getopt, "estimate-lens");
  bool estimate=estimateDistortion || getopt_get_bool(getopt, "estimate-focal-length");
  Camera camera;
  camera.f=getPositiveOption(getopt, "focal-length-pixels");
  double tagSize=getPositiveOption(getopt, "tag-size");
  double fmm=getPositiveOption(getopt, "focal-length-mm");
  double sensorWidth=getPositiveOption(getopt, "sensor-width");//in mm
  bool threadsSpecified=getopt_was_specified(getopt, "threads");
  getopt_destroy(getopt);

  if(threadsSpecified ? settings.threads<1 || settings.threads>1024 : settings.threads!=0)
  {
    fprintf(stderr,"ERROR: --threads has to be between 1 and 1024.\n");
    return 1;
  }
  if(maxImages<2)
  {
    fprintf(stderr,"ERROR: --max-images has to be at least 2.\n");
    return 1;
  }
  if(!threadsSpecified)
  {
    //each thread needs about 230 MB for 4K footage
    settings.threads=(int)std::clamp(std::thread::hardware_concurrency(),1u,8u);
  }
  cv::setNumThreads(settings.threads);

  const Family* family=std::find_if(std::begin(FAMILIES),std::end(FAMILIES),[&](const Family &f){return familyName==f.name;});
  if(family==std::end(FAMILIES))
  {
    fprintf(stderr,"ERROR: unknown tag family %s. Use one of:",familyName.c_str());
    for(const Family &f : FAMILIES)
    {
      fprintf(stderr," %s",f.name);
    }
    fprintf(stderr,"\n");
    return 1;
  }
  settings.family=family;

  if(!distortion.empty())
  {
    char rest;
    if(sscanf(distortion.c_str(),"%lf,%lf%c",&camera.k1,&camera.k2,&rest)!=2 || !std::isfinite(camera.k1) || !std::isfinite(camera.k2))
    {
      fprintf(stderr,"ERROR: --distortion has to be two numbers separated by a comma, like -0.12,0.03\n");
      return 1;
    }
    if(!undistort && !estimate)
    {
      printf("INFO: Blender's camera has no lens distortion, so the track won't quite match the footage near the edges. Use --undistort to get matching footage.\n");
    }
  }
  else if(undistort)
  {
    fprintf(stderr,"ERROR: --undistort needs the lens distortion (--distortion). To estimate it from your footage, use --estimate-lens.\n");
    return 1;
  }

  if(footage.path.empty())
  {
    fprintf(stderr,"ERROR: no path specified. Use --path to specify a video or a folder with the image sequence. For more options, see --help.\n");
    return 1;
  }

  if(!estimate)
  {
    if(fmm==-1 && camera.f==-1)
    {
      fprintf(stderr,"ERROR: you need to specify either a pair of focal length in mm (--focal-length-mm) and the sensor width (--sensor-width), or specify the focal length in pixels (--focal-length-pixels).\n");
      fprintf(stderr,"To estimate the focal length from your footage, first run %s --path PATH_TO_FOOTAGE --estimate-focal-length, then rerun it on your desired footage, providing the newly obtained estimate using the parameter --focal-length-pixels.\n",argv[0]);
      return 1;
    }
    if(fmm!=-1 && camera.f==-1 && sensorWidth==-1)
    {
      fprintf(stderr,"ERROR: when providing the focal length in millimeters, you also need to provide the sensor width (using the --sensor-width parameter). You can also use this tool to estimate the focal length in pixels and then use that instead.\n");
      return 1;
    }
    if(fmm!=-1 && camera.f!=-1 && sensorWidth!=-1)
    {
      fprintf(stderr,"ERROR: task was overconstrained. You may only specify 2 of the following at the same time: {focal-length-mm, focal-length-pixels, sensor-width}.\n");
      return 1;
    }
    if(fmm==-1 && sensorWidth==-1)
    {
      sensorWidth=36;
      printf("INFO: sensor width was not specified, defaulting to %.1f mm.\n", sensorWidth);
    }
    if(tagSize==-1)
    {
      printf("WARNING: TAG SIZE UNSPECIFIED. DEFAULTING TO 173mm, but this is only true if your tag was printed at 100%% !!\n");
      tagSize=173;
    }
  }

  std::error_code error;
  footage.isVideo=std::filesystem::is_regular_file(footage.path,error);
  if(!footage.isVideo)
  {
    if(footage.path.back()!='/' && footage.path.back()!='\\')
    {
      footage.path+="/";
    }
    footage.frames=getSortedFrames(footage.path);
    if(footage.frames.empty())
    {
      fprintf(stderr,"ERROR: no images found in %s. The file names are expected to contain a number and end with .jpg, .jp2, .jpeg, .png, .bmp or .dib.\n",footage.path.c_str());
      return 1;
    }
    printf("Found %zu images in the specified folder.\n",footage.frames.size());
    settings.threads=(int)std::min<size_t>(settings.threads,footage.frames.size());
  }

  //Fill the remaining intrinsic parameters of the camera, given the known ones.
  const bool knowsMm=fmm!=-1;
  const bool knowsPixels=camera.f!=-1;
  auto setIntrinsics=[&](cv::Size imageSize)
  {
    camera.cx=imageSize.width/2.0;
    camera.cy=imageSize.height/2.0;
    if(knowsMm && knowsPixels)
    {
      sensorWidth=imageSize.width*fmm/camera.f;
    }
    else if(knowsMm)
    {
      camera.f=imageSize.width*fmm/sensorWidth;
    }
    else
    {
      fmm=camera.f*sensorWidth/imageSize.width;
    }
  };

  //The first tag we see is the origin of the scene. Without --multi-tag, we lock on to it, so that the track doesn't jump if other tags are in the shot.
  int referenceId=-1;
  std::unique_ptr<Undistorter> undistorter;
  {
    Detectors detectors(settings);
    FrameReader reader(footage, cv::IMREAD_GRAYSCALE);
    cv::Mat img;
    while(Frame* frame=referenceId==-1 ? reader.next(img) : NULL)
    {
      if(!undistorter && !estimate && !distortion.empty() && !img.empty())
      {
        setIntrinsics(img.size());
        undistorter=std::make_unique<Undistorter>(camera, img.size());
      }
      if(undistorter)
      {
        undistorter->apply(img);//the tags are found more precisely if their edges are straight
      }
      detectors.detect(0, img, -1, *frame);
      if(!frame->tags.empty())
      {
        referenceId=frame->tags[0].id;
      }
    }
    if(footage.frames.empty())
    {
      fprintf(stderr,"ERROR: couldn't read the video %s\n",footage.path.c_str());
      return 1;
    }
    if(referenceId==-1)
    {
      fprintf(stderr,"ERROR: no tag was found in any of the images.\n");
      return 1;
    }

    forEachFrame(footage, cv::IMREAD_GRAYSCALE, settings.threads, "Processed", [&](int thread, Frame &frame, cv::Mat &image)
    {
      frame.tags.clear();
      if(undistorter)
      {
        undistorter->apply(image);
      }
      detectors.detect(thread, image, multiTag ? -1 : referenceId, frame);
    });
  }

  std::deque<Frame> &frames=footage.frames;
  const Frame &first=*std::find_if(frames.begin(),frames.end(),[](const Frame &frame){return !frame.tags.empty();});
  const cv::Size size=first.size;
  size_t found=0;
  size_t blurry=0;
  std::vector<View> views;
  for(Frame &frame : frames)
  {
    if(frame.loaded && frame.size!=size)
    {
      printf("Skipping frame %lld, because the size of the image is different\n",frame.number);
      frame.tags.clear();
    }
    else if(frame.tags.empty())
    {
      printf("%s frame %lld%s%s\n", frame.loaded ? "No tag detected on" : "Couldn't load", frame.number, frame.name.empty() ? "" : ": ", frame.name.c_str());
    }
    else
    {
      found++;
      blurry+=frame.blurry;
    }
    views.push_back({frame.number, frame.tags});
  }
  printf("The tag was found in %zu/%zu images, %zu of which are blurry (?).\n",found,frames.size(),blurry);

  setIntrinsics(size);
  if(estimate)
  {
    return estimateLens(views, referenceId, multiTag, estimateDistortion, camera, argv[0]);
  }
  camera.k1=0;//the images were undistorted before looking for tags
  camera.k2=0;

  const double tagSizeMeters=tagSize/1000;
  for(View &view : views)
  {
    view.tags.erase(std::remove_if(view.tags.begin(),view.tags.end(),[&](const Observation &tag){return isCutOff(tag, camera, tagSizeMeters);}),view.tags.end());
  }
  TagMap tags;
  tags[referenceId]=Pose();
  if(multiTag)
  {
    tags=buildTagMap(views, referenceId, camera, tagSizeMeters);
    std::map<int,size_t> unplaced;
    for(const View &view : views)
    {
      for(const Observation &tag : view.tags)
      {
        if(!tags.count(tag.id))
        {
          unplaced[tag.id]++;
        }
      }
    }
    for(const std::pair<const int,size_t> &tag : unplaced)
    {
      printf("WARNING: ignoring tag %d, seen in %zu images. It either isn't seen together with the others, moves, or has a different size.\n",tag.first,tag.second);
    }
  }
  int flipsAvoided;
  CameraPoses poses=solvePoses(views, tags, camera, tagSizeMeters, &flipsAvoided);
  refineAll(views, referenceId, tags, poses, camera, tagSizeMeters);
  size_t tracked=std::count_if(poses.begin(),poses.end(),[](const std::optional<Pose> &pose){return pose.has_value();});
  if(tracked==0)
  {
    fprintf(stderr,"ERROR: the camera couldn't be tracked in any of the images, because the tag is always cut off.\n");
    return 1;
  }
  printf("The camera was tracked in %zu/%zu images.\n",tracked,frames.size());
  printf("Tracked %zu tag%s; tag %d is the origin of the scene.\n",tags.size(),tags.size()==1 ? "" : "s",referenceId);
  printf("Typical error: %.2f px\n",medianError(views, tags, poses, camera, tagSizeMeters));
  if(flipsAvoided>0)
  {
    printf("Prevented the tag from flipping in %d images.\n",flipsAvoided);
  }

  std::string firstImage=footage.isVideo ? footage.path : footage.path+first.name;
  if(undistort)
  {
    firstImage=writeUndistorted(footage, *undistorter, size, settings.threads, first.number);
    if(firstImage.empty())
    {
      return 1;
    }
  }
  if(!writeTrack(footage.outputPath("track.txt"), firstImage, fmm, sensorWidth, tagSize, frames, poses))
  {
    return 1;
  }
  if(preview && !writePreview(footage, camera, undistorter.get(), size, tags, poses, tagSizeMeters))
  {
    return 1;
  }
  if(photogrammetry && !writePhotogrammetry(footage, undistorter.get(), camera, size, fmm, sensorWidth, settings.threads, poses, maxImages))
  {
    return 1;
  }
  printf("Focal length: %.2f mm (%.2f px); sensor width: %.2f mm\n",fmm,camera.f,sensorWidth);
  printf("Open Blender and go to File -> Import -> AprilTools tracking data (install the plugin if you haven't already) to import the tracking data.\n");
  return 0;
}
