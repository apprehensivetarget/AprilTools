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
#include <filesystem>
#include <math.h>
#include <mutex>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

extern "C"{
#include "apriltag.h"
#include "tag36h11.h"
#include "apriltag_pose.h"

#include "common/getopt.h"
#include "common/g2d.h"
#include "common/zarray.h"
}

struct Frame
{
  std::string name;
  long long number;//the number in the filename, which is also the frame number in the track
};

struct Settings
{
  std::string path;//always ends with a slash
  bool quick;
  bool estimateF;
  int tagId;
  double fpx;//focal length in px
  double tagSize;//in mm
};

struct FrameResult
{
  bool loaded=false;
  bool found=false;
  bool blurry=false;//the tag was only found after scaling the image down
  double eulers[3];
  double translation[3];
  double pixelF=-1;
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
 * Calculate the pixel focal length, based on the detection object provided and the principal point. Return -1 if this view of the tag doesn't allow it.
 * */
double getPixelF(apriltag_detection_t* det, const double* principal)
{
  g2d_line_t lAB, lCD, lAD, lBC;
  g2d_line_init_from_points(&lAB, det->p[0], det->p[1]);
  g2d_line_init_from_points(&lCD, det->p[2], det->p[3]);
  g2d_line_init_from_points(&lAD, det->p[0], det->p[3]);
  g2d_line_init_from_points(&lBC, det->p[1], det->p[2]);

  double m[2];
  double n[2];
  if(!g2d_line_intersect_line(&lAB, &lCD, m) || !g2d_line_intersect_line(&lAD, &lBC, n))
  {
    return -1;
  }

  //If the intersections are "too far", this suggest the lines being close to parallel. In such cases, the result is numerically unstable and should be discarded.
  double dist1=hypot(det->c[0]-m[0], det->c[1]-m[1]);
  double dist2=hypot(det->c[0]-n[0], det->c[1]-n[1]);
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
std::vector<Frame> getSortedFrames(const std::string &path)
{
  std::vector<Frame> frames;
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
 *
 * Convert rotation matrix to Euler angles (x, y, z).
 **/
void getEulers(const matd_t* Mr, double* eulers)
{
  double r20=MATD_EL(Mr,2,0);
  if(fabs(r20)<1)
  {
    eulers[0]=atan2(MATD_EL(Mr,2,1),MATD_EL(Mr,2,2));
    eulers[1]=asin(-r20);
    eulers[2]=atan2(MATD_EL(Mr,1,0),MATD_EL(Mr,0,0));
  }
  else//gimbal lock
  {
    eulers[0]=0;
    eulers[1]=r20<0 ? M_PI/2 : -M_PI/2;
    eulers[2]=atan2(-MATD_EL(Mr,0,1),MATD_EL(Mr,1,1));
  }
}

/**
 * Attempt to detect the tag with the given id (or any tag, if the id is -1) in the image at 100% scale (50% in quick mode). If this fails, scale the image down twice and attempt to do it again.
 * If it still fails, scale down to quarter the original size and reattempt.
 * Detecting the tag on a lower resolution image is more robust to motion blur, but yields less accurate results.
 *
 * Return the detection, to be freed with apriltag_detection_destroy(), or NULL. Update the output argument, which indicates whether the image had to be rescaled.
 * */
apriltag_detection_t* detectTagRobust(apriltag_detector_t* td, const cv::Mat &img, bool quick, int tagId, bool* blurry)
{
  image_u8_t im={img.cols, img.rows, (int32_t)img.step, img.data};
  const int firstDecimate=quick ? 2 : 1;
  for(int decimate=firstDecimate; decimate<=4; decimate*=2)
  {
    td->quad_decimate=decimate;
    zarray_t* detections=apriltag_detector_detect(td, &im);
    apriltag_detection_t* found=NULL;
    for(int i=0; i<zarray_size(detections); i++)
    {
      apriltag_detection_t* det;
      zarray_get(detections,i,&det);
      if(found==NULL && (tagId==-1 || det->id==tagId))
      {
        found=det;
      }
      else
      {
        apriltag_detection_destroy(det);
      }
    }
    zarray_destroy(detections);
    if(found!=NULL)
    {
      *blurry=decimate!=firstDecimate;
      return found;
    }
  }
  return NULL;
}

/**
 * Owns a detector. Detectors can't be shared between threads, so each thread needs one of these.
 * */
struct Detector
{
  apriltag_family_t* tf=tag36h11_create();
  apriltag_detector_t* td=apriltag_detector_create();
  Detector()
  {
    apriltag_detector_add_family_bits(td, tf, 1);
    td->nthreads=1;//we run one detector per core instead, which scales better
  }
  Detector(const Detector&)=delete;
  ~Detector()
  {
    apriltag_detector_destroy(td);
    tag36h11_destroy(tf);
  }
};

FrameResult processFrame(apriltag_detector_t* td, const Settings &settings, const std::string &fileName)
{
  FrameResult result;
  cv::Mat img=cv::imread(settings.path+fileName, cv::IMREAD_GRAYSCALE);
  if(img.empty())
  {
    return result;
  }
  result.loaded=true;

  apriltag_detection_t* det=detectTagRobust(td, img, settings.quick, settings.tagId, &result.blurry);
  if(det==NULL)
  {
    return result;
  }
  result.found=true;

  double principal[2]={img.cols/2.0, img.rows/2.0};
  if(settings.estimateF)
  {
    result.pixelF=getPixelF(det, principal);
  }
  else
  {
    apriltag_detection_info_t info={det, settings.tagSize/1000.0, settings.fpx, settings.fpx, principal[0], principal[1]};
    apriltag_pose_t pose;
    estimate_tag_pose(&info, &pose);
    getEulers(pose.R, result.eulers);
    std::copy(pose.t->data, pose.t->data+3, result.translation);
    matd_destroy(pose.R);
    matd_destroy(pose.t);
  }
  apriltag_detection_destroy(det);
  return result;
}

/**
 * Process all the frames in parallel; the results are in the same order as the frames.
 * */
std::vector<FrameResult> processFrames(const Settings &settings, const std::vector<Frame> &frames)
{
  std::vector<FrameResult> results(frames.size());
  std::atomic<size_t> next{0};
  size_t done=0;
  std::mutex progressMutex;
  auto work=[&]()
  {
    Detector detector;
    for(size_t i=next++; i<frames.size(); i=next++)
    {
      results[i]=processFrame(detector.td, settings, frames[i].name);
      std::lock_guard<std::mutex> lock(progressMutex);
      printf("\rProcessed %zu/%zu files",++done,frames.size());
      fflush(stdout);
    }
  };
  std::vector<std::thread> threads;
  //shortcut: at most 8 threads, because each one needs about 230 MB for 4K footage; make it an option if somebody has the memory for more
  size_t threadCount=std::min<size_t>(std::clamp(std::thread::hardware_concurrency(),1u,8u),frames.size());
  for(size_t i=0; i<threadCount; i++)
  {
    threads.emplace_back(work);
  }
  for(std::thread &thread : threads)
  {
    thread.join();
  }
  printf("\n");
  return results;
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

int main(int argc, char *argv[])
{
  getopt_t *getopt = getopt_create();

  getopt_add_bool(getopt, 'h', "help", 0, "Show this help");
  getopt_add_string(getopt, 'p', "path", "", "Path to the folder with the source image sequence");
  getopt_add_double(getopt, 'f', "focal-length-mm", "-1", "Focal length in mm");
  getopt_add_double(getopt, 'F', "focal-length-pixels", "-1", "Focal length in pixels");
  getopt_add_double(getopt, 'w', "sensor-width", "-1", "Camera sensor width in mm");
  getopt_add_double(getopt, 's', "tag-size", "-1", "Tag size (black border, side of the square) in mm");
  getopt_add_bool(getopt, 'e', "estimate-focal-length", 0, "Do not track the marker; instead, estimate the camera focal length in pixels from the provided footage.");
  getopt_add_bool(getopt, 'q', "quick", 0, "Speed up the process at the expense of reduced accuracy.");

  bool parsed=getopt_parse(getopt, argc, argv, 1);
  if(!parsed || getopt_get_bool(getopt, "help"))
  {
    printf("Usage: %s --path FOLDER [options]\n", argv[0]);
    getopt_do_usage(getopt);
    return parsed ? 0 : 1;
  }

  Settings settings;
  settings.path=getopt_get_string(getopt, "path");
  settings.quick=getopt_get_bool(getopt, "quick");
  settings.estimateF=getopt_get_bool(getopt, "estimate-focal-length");
  settings.tagId=-1;
  settings.fpx=getPositiveOption(getopt, "focal-length-pixels");
  settings.tagSize=getPositiveOption(getopt, "tag-size");
  double fmm=getPositiveOption(getopt, "focal-length-mm");
  double sensorWidth=getPositiveOption(getopt, "sensor-width");//in mm
  getopt_destroy(getopt);

  if(settings.path.empty())
  {
    fprintf(stderr,"ERROR: no path specified. Use --path FOLDER to specify the folder with the image sequence. For more options, see --help.\n");
    return 1;
  }
  if(settings.path.back()!='/' && settings.path.back()!='\\')
  {
    settings.path+="/";
  }

  if(!settings.estimateF)
  {
    if(fmm==-1 && settings.fpx==-1)
    {
      fprintf(stderr,"ERROR: you need to specify either a pair of focal length in mm (--focal-length-mm) and the sensor width (--sensor-width), or specify the focal length in pixels (--focal-length-pixels).\n");
      fprintf(stderr,"To estimate the focal length from your footage, first run %s --path PATH_TO_FOOTAGE --estimate-focal-length, then rerun it on your desired footage, providing the newly obtained estimate using the parameter --focal-length-pixels.\n",argv[0]);
      return 1;
    }
    if(fmm!=-1 && settings.fpx==-1 && sensorWidth==-1)
    {
      fprintf(stderr,"ERROR: when providing the focal length in millimeters, you also need to provide the sensor width (using the --sensor-width parameter). You can also use this tool to estimate the focal length in pixels and then use that instead.\n");
      return 1;
    }
    if(fmm!=-1 && settings.fpx!=-1 && sensorWidth!=-1)
    {
      fprintf(stderr,"ERROR: task was overconstrained. You may only specify 2 of the following at the same time: {focal-length-mm, focal-length-pixels, sensor-width}.\n");
      return 1;
    }
    if(fmm==-1 && sensorWidth==-1)
    {
      sensorWidth=36;
      printf("INFO: sensor width was not specified, defaulting to %.1f mm.\n", sensorWidth);
    }
    if(settings.tagSize==-1)
    {
      printf("WARNING: TAG SIZE UNSPECIFIED. DEFAULTING TO 173mm, but this is only true if your tag was printed at 100%% !!\n");
      settings.tagSize=173;
    }
  }

  std::vector<Frame> frames=getSortedFrames(settings.path);
  if(frames.empty())
  {
    fprintf(stderr,"ERROR: no images found in %s. The file names are expected to contain a number and end with .jpg, .jp2, .jpeg, .png, .bmp or .dib.\n",settings.path.c_str());
    return 1;
  }
  printf("Found %zu images in the specified folder.\n",frames.size());

  //Lock on to the first tag we see, so that the track doesn't jump if other tags are in the shot.
  std::string firstTracked;
  double widthPx=0;
  {
    Detector detector;
    for(size_t i=0; i<frames.size() && firstTracked.empty(); i++)
    {
      cv::Mat img=cv::imread(settings.path+frames[i].name, cv::IMREAD_GRAYSCALE);
      bool blurry;
      apriltag_detection_t* det=img.empty() ? NULL : detectTagRobust(detector.td, img, settings.quick, -1, &blurry);
      if(det!=NULL)
      {
        firstTracked=frames[i].name;
        widthPx=img.cols;
        settings.tagId=det->id;
        apriltag_detection_destroy(det);
      }
    }
  }
  if(firstTracked.empty())
  {
    fprintf(stderr,"ERROR: no tag was found in any of the images.\n");
    return 1;
  }
  printf("Tracking the tag with id %d.\n",settings.tagId);

  if(fmm!=-1 && settings.fpx!=-1)
  {
    sensorWidth=widthPx*fmm/settings.fpx;
  }
  else if(fmm!=-1)
  {
    settings.fpx=widthPx*fmm/sensorWidth;
  }
  else
  {
    fmm=settings.fpx*sensorWidth/widthPx;
  }

  std::vector<FrameResult> results=processFrames(settings, frames);
  size_t found=0;
  size_t blurry=0;
  std::vector<double> focalLengths;
  for(size_t i=0; i<frames.size(); i++)
  {
    if(!results[i].found)
    {
      printf("%s %s%s\n", results[i].loaded ? "No tag detected on frame" : "Couldn't load", settings.path.c_str(), frames[i].name.c_str());
      continue;
    }
    found++;
    blurry+=results[i].blurry;
    if(results[i].pixelF>0)
    {
      focalLengths.push_back(results[i].pixelF);
    }
  }
  printf("The tag was found in %zu/%zu images, %zu of which are blurry (?).\n",found,frames.size(),blurry);

  if(settings.estimateF)
  {
    if(focalLengths.empty())
    {
      fprintf(stderr,"ERROR: couldn't estimate the focal length. Use footage where the tag is seen at an angle, not straight on.\n");
      return 1;
    }
    double med=calculateMedian(focalLengths);
    printf("Focal length estimation complete, based on %zu images. Best guess: %.2f px. Use %s --path PATH_TO_FOOTAGE --focal-length-pixels %.2f --tag-size TAG_SQUARE_SIZE_IN_MILLIMETERS to track your footage now.\n", focalLengths.size(), med, argv[0], med);
    return 0;
  }

  std::string trackPath=settings.path+"track.txt";
  FILE* fptr=fopen(trackPath.c_str(),"w");
  if(fptr==NULL)
  {
    perror(("ERROR: couldn't write "+trackPath).c_str());
    return 1;
  }
  fprintf(fptr,"%s%s\n",settings.path.c_str(),firstTracked.c_str());
  fprintf(fptr,"%.6f,%.6f,%.6f,0,0,0,0\n",fmm,sensorWidth,settings.tagSize);//padding for easier import
  for(size_t i=0; i<frames.size(); i++)
  {
    if(results[i].found)
    {
      const double* e=results[i].eulers;
      const double* t=results[i].translation;
      fprintf(fptr,"%lld,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",frames[i].number,e[2],e[1],e[0],t[0],t[1],t[2]);
    }
  }
  bool writeFailed=ferror(fptr);
  if(fclose(fptr)!=0 || writeFailed)
  {
    fprintf(stderr,"ERROR: couldn't write %s, the track is incomplete.\n",trackPath.c_str());
    return 1;
  }

  printf("Focal length: %.2f mm (%.2f px); sensor width: %.2f mm\n",fmm,settings.fpx,sensorWidth);
  printf("Camera track saved to: %s\n",trackPath.c_str());
  printf("Open Blender and go to File -> Import -> AprilTools tracking data (install the plugin if you haven't already) to import the tracking data.\n");
  return 0;
}
