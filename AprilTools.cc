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
  size_t index=0;//position in the footage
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
  for(size_t i=0; i<frames.size(); i++)
  {
    frames[i].index=i;
  }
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

  /** Continue with the frame at this position, which has to be one that was already read. */
  void restartAt(size_t newPosition)
  {
    position=newPosition;
    if(footage.isVideo)
    {
      video.open(footage.path);
      for(size_t i=0; i<position; i++)
      {
        video.grab();
      }
    }
  }

  double fps()
  {
    double fps=footage.isVideo ? video.get(cv::CAP_PROP_FPS) : 0;
    return fps>0 ? fps : 24;
  }

  /** Get up to the given number of consecutive frames, or none at the end. For a video, this includes their images. */
  void next(size_t count, std::vector<Frame*> &frames, std::vector<cv::Mat> &images)
  {
    frames.clear();
    images.clear();
    std::lock_guard<std::mutex> lock(mutex);
    while(frames.size()<count)
    {
      if(footage.isVideo)
      {
        cv::Mat img;
        if(!video.isOpened() || !video.read(img))
        {
          return;
        }
        images.push_back(img);
        if(position==footage.frames.size())
        {
          Frame added;
          added.number=(long long)position+1;
          added.index=position;
          footage.frames.push_back(added);
        }
      }
      if(position==footage.frames.size())
      {
        return;
      }
      frames.push_back(&footage.frames[position++]);//a deque doesn't move its elements when it grows
    }
  }

  /** Return the image of a frame from next(). It is empty if it couldn't be loaded. */
  cv::Mat load(size_t i, const std::vector<Frame*> &frames, const std::vector<cv::Mat> &images) const
  {
    return footage.isVideo ? images[i] : cv::imread(footage.path+frames[i]->name, imreadFlags);
  }

private:
  Footage &footage;
  int imreadFlags;
  cv::VideoCapture video;
  size_t position=0;
  std::mutex mutex;
};

/**
 * Call the function for all remaining frames, in parallel. Its arguments are the number of the thread, the frame, its image, and the previous frame if this thread has just processed it, or NULL.
 * Each thread takes blockSize consecutive frames at once. If stop is given, don't start with more frames once it is set.
 * */
void forEachFrame(FrameReader &reader, int threadCount, size_t blockSize, const char* progress, const std::function<void(int,Frame&,cv::Mat&,const Frame*)> &function, const std::atomic<bool>* stop=NULL)
{
  std::mutex progressMutex;
  size_t done=0;
  std::vector<std::thread> threads;
  for(int i=0; i<threadCount; i++)
  {
    threads.emplace_back([&,i]()
    {
      std::vector<Frame*> frames;
      std::vector<cv::Mat> images;
      while(stop==NULL || !*stop)
      {
        reader.next(blockSize, frames, images);
        if(frames.empty())
        {
          return;
        }
        for(size_t j=0; j<frames.size(); j++)
        {
          cv::Mat img=reader.load(j, frames, images);
          function(i, *frames[j], img, j>0 ? frames[j-1] : NULL);
          std::lock_guard<std::mutex> lock(progressMutex);
          printf("\r%s %zu images",progress,++done);
          fflush(stdout);
        }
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

  bool fits(const cv::Mat &img) const
  {
    return img.size()==size;
  }

  /** Images of a different size are left alone. */
  void apply(cv::Mat &img) const
  {
    if(fits(img))
    {
      img=getPart(img, cv::Rect(cv::Point(),size));
    }
  }

  /** Return a part of the undistorted version of an image, which has to be of the right size. */
  cv::Mat getPart(const cv::Mat &img, const cv::Rect &area) const
  {
    cv::Mat undistorted;
    cv::remap(img, undistorted, mapX(area), mapY(area), cv::INTER_CUBIC);
    return undistorted;
  }

private:
  cv::Size size;
  cv::Mat mapX;
  cv::Mat mapY;
};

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
   * Find the tag with the given id (or all tags, if the id is -1) and store it in the frame. The undistorter is optional.
   * If the previous frame is given, look around the tags in there first. If thorough, search the whole image in full resolution.
   *
   * Blurry tags can't be found in full resolution, but in a smaller version of the image. This yields less accurate results.
   * */
  void detect(int thread, const cv::Mat &img, const Undistorter* undistorter, int tagId, const Frame* previous, bool thorough, Frame &frame)
  {
    frame.loaded=!img.empty();
    if(img.empty())
    {
      return;
    }
    frame.size=img.size();
    Search search{detectors[thread], img, undistorter!=NULL && undistorter->fits(img) ? undistorter : NULL, tagId, {}, false};
    if(search.img.channels()!=1)
    {
      cv::cvtColor(img, search.img, cv::COLOR_BGR2GRAY);
    }
    auto followPrevious=[&]()
    {
      if(previous!=NULL)
      {
        for(const Observation &tag : previous->tags)
        {
          if(!search.found.count(tag.id))
          {
            lookAround(search, tag, 0.3);
          }
        }
      }
    };
    if(tagId!=-1)
    {
      followPrevious();
    }

    const cv::Rect everything(cv::Point(), img.size());
    const int finest=settings.quick ? 2 : 1;
    if(previous==NULL && (thorough || settings.family->bitsCorrected==0))//with so few bits, there are too many false detections to rely on a part of the image
    {
      for(int decimate=finest; decimate<=4 && search.found.empty(); decimate*=2)
      {
        search.found=run(search, everything, decimate);
        search.blurry=decimate>finest;
      }
    }
    else
    {
      //Large tags can be found quickly in a small version of the image.
      for(int decimate=4; decimate>=finest && (search.found.empty() || (tagId==-1 && decimate==4)); decimate/=2)
      {
        for(const std::pair<const int,Detection> &candidate : run(search, everything, decimate))
        {
          if(search.found.count(candidate.first))
          {
            continue;
          }
          if(getDecimate(candidate.second.tag)>=decimate)
          {
            search.found.insert(candidate);
          }
          else if(!lookAround(search, candidate.second.tag, 0.15) && tagId!=-1)
          {
            search.found.insert(candidate);
            search.blurry=true;
          }
        }
        if(tagId==-1 && decimate==4)
        {
          followPrevious();//these are too small for this resolution
        }
      }
    }
    frame.blurry=search.blurry;
    for(const std::pair<const int,Detection> &detection : search.found)
    {
      frame.tags.push_back(detection.second.tag);
    }
  }

private:
  struct Detection
  {
    Observation tag;
    float clarity;
  };

  struct Search
  {
    apriltag_detector_t* td;
    cv::Mat img;//gray
    const Undistorter* undistorter;
    int tagId;
    std::map<int,Detection> found;
    bool blurry;
  };

  /**
   * Return how much the image can be scaled down to find this tag without losing accuracy. The corners are always refined in full resolution.
   * */
  int getDecimate(const Observation &tag) const
  {
    double side=INFINITY;
    for(int i=0; i<4; i++)
    {
      side=std::min(side, cv::norm(tag.corners[i]-tag.corners[(i+1)%4]));
    }
    return side>=400 ? 4 : side>=160 || settings.quick ? 2 : 1;
  }

  /**
   * Search the area around the tag, with a margin relative to its size. Return whether the tag was found there.
   * */
  bool lookAround(Search &search, const Observation &tag, double relativeMargin)
  {
    cv::Vec2d low=tag.corners[0];
    cv::Vec2d high=low;
    for(const cv::Vec2d &corner : tag.corners)
    {
      for(int i=0; i<2; i++)
      {
        low[i]=std::min(low[i],corner[i]);
        high[i]=std::max(high[i],corner[i]);
      }
    }
    //The detector works in blocks of 4x4 pixels of the scaled image. Keep them in the same place to get the same result as for the whole image.
    const double margin=relativeMargin*std::max(high[0]-low[0],high[1]-low[1])+16;
    const int block=16;
    cv::Point from(cvFloor((low[0]-margin)/block)*block, cvFloor((low[1]-margin)/block)*block);
    cv::Point to(cvCeil((high[0]+margin)/block)*block, cvCeil((high[1]+margin)/block)*block);
    cv::Rect area=cv::Rect(from,to) & cv::Rect(cv::Point(),search.img.size());
    if(area.width<block || area.height<block)
    {
      return false;
    }
    const int best=getDecimate(tag);
    for(int decimate=best; decimate<=(search.tagId==-1 ? best : 4); decimate*=2)
    {
      std::map<int,Detection> detections=run(search, area, decimate);
      std::map<int,Detection>::iterator found=detections.find(tag.id);
      if(found==detections.end())
      {
        continue;
      }
      //The size may have changed since the previous image. The result shouldn't depend on it.
      int actual=getDecimate(found->second.tag);
      if(decimate==best && actual!=best)
      {
        std::map<int,Detection> again=run(search, area, actual);
        if(again.count(tag.id))
        {
          found->second=again[tag.id];
        }
      }
      search.found[tag.id]=found->second;
      search.blurry=search.blurry || decimate>best;
      return true;
    }
    return false;
  }

  /**
   * Detect the wanted tags in a part of the image.
   * */
  std::map<int,Detection> run(Search &search, const cv::Rect &area, int decimate)
  {
    const cv::Size size=search.img.size();
    cv::Mat part;
    if(search.undistorter==NULL)
    {
      part=search.img(area);
    }
    else
    {
      part=search.undistorter->getPart(search.img, area);//the tags are found more precisely if their edges are straight
    }
    image_u8_t im={part.cols, part.rows, (int32_t)part.step, part.data};
    search.td->quad_decimate=(float)decimate;
    zarray_t* detections=apriltag_detector_detect(search.td, &im);
    std::map<int,Detection> found;
    for(int i=0; i<zarray_size(detections); i++)
    {
      apriltag_detection_t* det;
      zarray_get(detections,i,&det);
      if(search.tagId!=-1 && det->id!=search.tagId)
      {
        continue;
      }
      Detection detection;
      detection.clarity=det->decision_margin;
      Observation &tag=detection.tag;
      tag.id=det->id;
      tag.nearEdge=false;
      bool isInside=true;
      for(int j=0; j<4; j++)
      {
        double x=det->p[j][0]+area.x;
        double y=det->p[j][1]+area.y;
        tag.corners[j]=cv::Vec2d(x,y);
        const double margin=size.width/200.0;
        tag.nearEdge=tag.nearEdge || x<margin || y<margin || x>size.width-margin || y>size.height-margin;
        //the tag may be cut off by the edge of the area
        const double border=4;
        isInside=isInside && (area.x==0 || x>area.x+border) && (area.y==0 || y>area.y+border) && (area.br().x==size.width || x<area.br().x-border) && (area.br().y==size.height || y<area.br().y-border);
      }
      //If there are several with the same id, only the clearest is the tag.
      std::map<int,Detection>::iterator other=found.find(tag.id);
      if(isInside && (other==found.end() || detection.clarity>other->second.clarity))
      {
        found[tag.id]=detection;
      }
    }
    apriltag_detections_destroy(detections);
    return found;
  }

  const Settings &settings;
  apriltag_family_t* tf;
  std::vector<apriltag_detector_t*> detectors;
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
  FrameReader reader(footage, cv::IMREAD_COLOR|cv::IMREAD_ANYDEPTH);
  forEachFrame(reader, threads, 1, "Undistorted", [&](int, Frame &frame, cv::Mat &img, const Frame*)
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
  FrameReader reader(footage, cv::IMREAD_COLOR);
  forEachFrame(reader, threads, 1, "Exported", [&](int, Frame &frame, cv::Mat &img, const Frame*)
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
bool writePreview(Footage &footage, const Camera &camera, const Undistorter* undistorter, cv::Size size, int threads, const TagMap &tags, const CameraPoses &poses, double tagSize)
{
  std::string path=footage.outputPath("preview.mp4");
  double scale=std::min(1.0, 1280.0/std::max(size.width,size.height));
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
  auto draw=[&](const Frame &frame, cv::Mat &img)
  {
    const std::optional<Pose> &pose=poses[frame.index];
    cv::Mat output;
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
        bool seen=std::any_of(frame.tags.begin(),frame.tags.end(),[&](const Observation &o){return o.id==tag.first;});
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
    text(std::to_string(frame.number)+(pose ? "" : " NOT TRACKED"), cv::Point(10*thickness,25*thickness), pose ? green : red);
    return output;
  };

  std::mutex writerMutex;
  std::map<size_t,cv::Mat> finished;//images waiting for the ones before them
  size_t written=0;
  forEachFrame(reader, threads, 1, "Previewed", [&](int, Frame &frame, cv::Mat &img, const Frame*)
  {
    cv::Mat output;
    if(!img.empty())
    {
      output=draw(frame, img);
    }
    std::lock_guard<std::mutex> lock(writerMutex);
    finished[frame.index]=output;
    for(std::map<size_t,cv::Mat>::iterator next=finished.begin(); next!=finished.end() && next->first==written; next=finished.erase(next))
    {
      if(!next->second.empty())
      {
        writer.write(next->second);
      }
      written++;
    }
  });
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
  getopt_add_int(getopt, 't', "threads", "0", "Number of threads; the default is one per core, but at most 16");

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
    //each thread can need about 230 MB for 4K footage
    settings.threads=(int)std::clamp(std::thread::hardware_concurrency(),1u,16u);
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
    std::atomic<bool> stop{false};
    std::mutex undistorterMutex;
    forEachFrame(reader, settings.threads, 1, "Searched", [&](int thread, Frame &frame, cv::Mat &image, const Frame*)
    {
      if(!estimate && !distortion.empty() && !image.empty())
      {
        std::lock_guard<std::mutex> lock(undistorterMutex);
        if(!undistorter)
        {
          setIntrinsics(image.size());
          undistorter=std::make_unique<Undistorter>(camera, image.size());
        }
      }
      detectors.detect(thread, image, undistorter.get(), -1, NULL, false, frame);
      if(!frame.tags.empty())
      {
        stop=true;
      }
    }, &stop);
    if(footage.frames.empty())
    {
      fprintf(stderr,"ERROR: couldn't read the video %s\n",footage.path.c_str());
      return 1;
    }
    std::deque<Frame>::iterator firstTracked=std::find_if(footage.frames.begin(),footage.frames.end(),[](const Frame &frame){return !frame.tags.empty();});
    if(firstTracked==footage.frames.end())
    {
      fprintf(stderr,"ERROR: no tag was found in any of the images.\n");
      return 1;
    }
    referenceId=firstTracked->tags[0].id;
    std::vector<Observation> &firstTags=firstTracked->tags;
    if(!multiTag)
    {
      firstTags.resize(1);
    }
    //How many images after it were searched depends on the number of threads, but the result shouldn't.
    for(std::deque<Frame>::iterator frame=firstTracked+1; frame!=footage.frames.end(); frame++)
    {
      frame->tags.clear();
    }
    reader.restartAt(firstTracked->index+1);

    //The threads get consecutive images, because the tag is usually close to where it was in the previous one. The images of a video have to be kept in memory.
    forEachFrame(reader, settings.threads, footage.isVideo ? 4 : 8, "Processed", [&](int thread, Frame &frame, cv::Mat &image, const Frame* previous)
    {
      detectors.detect(thread, image, undistorter.get(), multiTag ? -1 : referenceId, previous, multiTag, frame);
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
  if(preview && !writePreview(footage, camera, undistorter.get(), size, settings.threads, tags, poses, tagSizeMeters))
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
