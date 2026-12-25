/*
 * Usage: make_footage SCENE OUTPUT_FOLDER [FAMILY]
 * Render footage of tags with a known camera track, which is written to truth.txt in the format of track.txt. The same footage is also written to video.mp4.
 * Scenes: "one" (one tag), "far" (one tag, so small that it is hard to say which way it is tilted), "many" (5 tags, not all visible at once), "moving" (like many, but one of them moves), and "lens" (like many, with lens distortion).
 * The tags are 100 mm, the focal length is 600 px.
 * */
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "solver.h"

extern "C"{
#include "apriltag.h"
#include "tag16h5.h"
#include "tag36h11.h"
#include "tagStandard41h12.h"
}

const double TAG_SIZE=0.1;

static Pose makePose(double rx, double ry, double rz, double x, double y, double z)
{
  cv::Matx33d X, Y, Z;
  cv::Rodrigues(cv::Vec3d(rx,0,0),X);
  cv::Rodrigues(cv::Vec3d(0,ry,0),Y);
  cv::Rodrigues(cv::Vec3d(0,0,rz),Z);
  return {Z*Y*X, cv::Vec3d(x,y,z)};
}

int main(int argc, char* argv[])
{
  if(argc<3)
  {
    fprintf(stderr,"Usage: %s SCENE OUTPUT_FOLDER [FAMILY]\n",argv[0]);
    return 1;
  }
  const std::string scene=argv[1];
  const std::string folder=std::string(argv[2])+"/";
  const std::string familyName=argc>3 ? argv[3] : "tag36h11";
  apriltag_family_t* family=familyName=="tag16h5" ? tag16h5_create() : familyName=="tagStandard41h12" ? tagStandard41h12_create() : tag36h11_create();

  const cv::Size size(640,480);
  Camera camera{600,320,240};
  if(scene=="lens")
  {
    camera.k1=-0.2;
    camera.k2=0.05;
  }
  std::vector<Pose> tags={Pose()};
  if(scene!="one" && scene!="far")
  {
    tags.push_back(makePose(0,0,0.3,0.16,0.02,0));
    tags.push_back(makePose(0,0.9,0,0.33,0,-0.05));//tilted towards the camera
    tags.push_back(makePose(-0.7,0,0.1,0.1,-0.17,-0.03));
    tags.push_back(makePose(0,0.5,-0.2,0.48,-0.05,-0.12));
  }
  std::vector<cv::Mat> textures;
  for(size_t i=0; i<tags.size(); i++)
  {
    image_u8_t* im=apriltag_to_image(family,(uint32_t)i);
    textures.push_back(cv::Mat(im->height,im->width,CV_8U,im->buf,im->stride).clone());
    image_u8_destroy(im);
  }

  //The direction of each pixel, with 2x2 samples per pixel. A coordinate of 0 is the center of the first pixel for OpenCV, but its edge for AprilTag.
  const int SAMPLES=2;
  std::vector<cv::Point2d> pixels, rays;
  for(int y=0; y<size.height*SAMPLES; y++)
  {
    for(int x=0; x<size.width*SAMPLES; x++)
    {
      pixels.push_back(cv::Point2d((x+0.5)/SAMPLES,(y+0.5)/SAMPLES));
    }
  }
  cv::Matx33d K(camera.f,0,camera.cx, 0,camera.f,camera.cy, 0,0,1);
  cv::undistortPoints(pixels, rays, K, cv::Vec4d(camera.k1,camera.k2,0,0));

  FILE* truth=fopen((folder+"truth.txt").c_str(),"w");
  if(truth==NULL)
  {
    perror((folder+"truth.txt").c_str());
    return 1;
  }
  fprintf(truth,"truth\n0,0,0,0,0,0,0\n");
  cv::VideoWriter video(folder+"video.mp4", cv::VideoWriter::fourcc('m','p','4','v'), 24, size);
  cv::RNG rng(1);
  const int FRAMES=60;
  for(int frame=1; frame<=FRAMES; frame++)
  {
    double a=2*CV_PI*frame/FRAMES;
    Pose pose;//of the first tag in the camera's coordinates
    if(scene=="one")
    {
      pose=makePose(0.6*sin(a),0.7*cos(a),0.5*a,0.05*cos(a),0.03*sin(2*a),0.45+0.1*sin(a));
    }
    else if(scene=="far")
    {
      pose=makePose(0.25+0.05*sin(a),0.1*cos(a),0.2*sin(a),0.2*cos(a),0.1*sin(a),3.8);
    }
    else
    {
      //pan along the tags and back, so that the first one leaves the image
      double pan=0.5-0.5*cos(a);
      pose=makePose(0.3*sin(2*a),0.45-0.8*pan,0.2*sin(a),0.1-0.55*pan,0.05+0.04*sin(3*a),0.42+0.1*pan);
    }
    if(scene=="moving")
    {
      tags[3].t=cv::Vec3d(0.1+0.03*sin(5*a),-0.17,-0.03);
    }

    cv::Mat big(size*SAMPLES,CV_8U,cv::Scalar(150));
    cv::parallel_for_(cv::Range(0,big.rows),[&](const cv::Range &range)
    {
      for(int y=range.start; y<range.end; y++)
      {
        for(int x=0; x<big.cols; x++)
        {
          const cv::Point2d &ray=rays[(size_t)y*big.cols+x];
          double nearest=INFINITY;
          for(size_t i=0; i<tags.size(); i++)
          {
            Pose inverse=(pose*tags[i]).inverse();
            cv::Vec3d direction=inverse.R*cv::Vec3d(ray.x,ray.y,1);
            double depth=-inverse.t[2]/direction[2];
            cv::Vec3d hit=inverse.t+direction*depth;
            double cell=TAG_SIZE/family->width_at_border;
            int col=cvFloor(hit[0]/cell+textures[i].cols/2.0);
            int row=cvFloor(hit[1]/cell+textures[i].rows/2.0);
            if(depth>0 && depth<nearest && col>=0 && row>=0 && col<textures[i].cols && row<textures[i].rows)
            {
              nearest=depth;
              big.at<uchar>(y,x)=textures[i].at<uchar>(row,col)>0 ? 220 : 30;
            }
          }
        }
      }
    });
    cv::Mat img, noise(size,CV_16S);
    cv::resize(big, img, size, 0, 0, cv::INTER_AREA);
    cv::GaussianBlur(img, img, cv::Size(3,3), 0.6);
    rng.fill(noise, cv::RNG::NORMAL, 0, 3);
    img.convertTo(img, CV_16S);
    img+=noise;
    img.convertTo(img, CV_8U);
    char name[32];
    snprintf(name,sizeof(name),"%04d.png",frame);
    cv::Mat color;
    cv::cvtColor(img, color, cv::COLOR_GRAY2BGR);
    video.write(color);
    if(!cv::imwrite(folder+name, img))
    {
      return 1;
    }

    const cv::Matx33d &R=pose.R;
    fprintf(truth,"%d,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n",frame,atan2(R(1,0),R(0,0)),asin(-R(2,0)),atan2(R(2,1),R(2,2)),pose.t[0],pose.t[1],pose.t[2]);
  }
  fclose(truth);
  return 0;
}
