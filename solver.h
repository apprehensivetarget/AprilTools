/*
 * The geometry behind AprilTools: where the camera and the tags are, given where the tag corners are in the images.
 * Released under GNU GPL 3, see file LICENSE for more info.
 * */
#pragma once

#include <map>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>

/** A rigid transformation, turning p into R*p+t. */
struct Pose
{
  cv::Matx33d R=cv::Matx33d::eye();
  cv::Vec3d t;

  cv::Vec3d operator*(const cv::Vec3d &p) const { return R*p+t; }
  Pose operator*(const Pose &other) const { return {R*other.R, R*other.t+t}; }
  Pose inverse() const { return {R.t(), -(R.t()*t)}; }
};

/** A pinhole camera with radial distortion (k1 and k2 of OpenCV's model). Everything else is in pixels. */
struct Camera
{
  double f;
  double cx;
  double cy;
  double k1=0;
  double k2=0;

  /** Return the pixel where the point (in the camera's coordinates) is seen, or nothing if it is behind the camera. */
  std::optional<cv::Vec2d> project(const cv::Vec3d &p) const;
};

struct Observation
{
  int id;
  cv::Vec2d corners[4];
  bool nearEdge;//the tag may be cut off by the edge of the image, so its corners could be wrong
};

/** The tags seen in one image. */
struct View
{
  long long frame;
  std::vector<Observation> tags;
};

typedef std::map<int,Pose> TagMap;//tag id -> pose of the tag in the world
typedef std::vector<std::optional<Pose>> CameraPoses;//for each view: from the world to the camera

struct LensUncertainty
{
  double f;
  double k1;
  double k2;
};

/** Return the median distance in pixels between where the tag corners were seen and where they should be. */
double medianError(const std::vector<View> &views, const TagMap &tags, const CameraPoses &poses, const Camera &camera, double tagSize);

/** Return at most the given number (at least 2) of elements, evenly spread. */
template<typename T> std::vector<T> pickEvenly(const std::vector<T> &all, size_t count)
{
  if(all.size()<=count)
  {
    return all;
  }
  std::vector<T> picked;
  for(size_t i=0; i<count; i++)
  {
    picked.push_back(all[i*(all.size()-1)/(count-1)]);
  }
  return picked;
}

/** Return the corners of a tag of the given size, in its own coordinates and in the order used by AprilTag. */
std::vector<cv::Vec3d> tagCorners(double tagSize);

/**
 * Find the camera pose for each view that has a tag from the map.
 * A tag that is small or far away looks almost the same when it is tilted the other way, so there may be two good poses. Out of these, pick the ones that make the movement smooth.
 * If flipsAvoided is given, set it to the number of views where this was not the pose that fits the view best.
 * */
CameraPoses solvePoses(const std::vector<View> &views, const TagMap &tags, const Camera &camera, double tagSize, int* flipsAvoided=NULL);

/**
 * Find out where the tags are relative to each other. The reference tag is the origin of the world.
 * Tags that can't be placed are missing from the result.
 * */
TagMap buildTagMap(const std::vector<View> &views, int referenceId, const Camera &camera, double tagSize);

/**
 * Bundle adjustment: refine all the poses at once, so that the tags are projected as close to their observations as possible. The reference tag stays in place.
 * If uncertainty is given, refine the focal length and the distortion of the camera, too, and set it to their standard deviations.
 * */
void refineAll(const std::vector<View> &views, int referenceId, TagMap &tags, CameraPoses &poses, Camera &camera, double tagSize, LensUncertainty* uncertainty=NULL);
