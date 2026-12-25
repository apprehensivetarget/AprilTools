#include "solver.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <set>

#include <opencv2/calib3d.hpp>

typedef cv::Matx<double,6,6> Matx66;
typedef cv::Matx<double,6,1> Vec6;

const int LENS_PARAMETERS=3;//f, k1, k2

std::optional<cv::Vec2d> Camera::project(const cv::Vec3d &p) const
{
  if(p[2]<=1e-9)
  {
    return std::nullopt;
  }
  double x=p[0]/p[2];
  double y=p[1]/p[2];
  double r2=x*x+y*y;
  double d=1+k1*r2+k2*r2*r2;
  return cv::Vec2d(f*x*d+cx, f*y*d+cy);
}

std::vector<cv::Vec3d> tagCorners(double tagSize)
{
  double s=tagSize/2;
  return {{-s,s,0},{s,s,0},{s,-s,0},{-s,-s,0}};
}

/** Pixel error above which a corner is likely wrong and loses influence. It grows with the resolution, because blur does. */
static double outlierThreshold(const Camera &camera)
{
  return camera.f/1000;
}

static double huberCost(double error, double threshold)
{
  return error<=threshold ? error*error : threshold*(2*error-threshold);
}

static cv::Matx33d cross(const cv::Vec3d &v)
{
  return cv::Matx33d(0,-v[2],v[1], v[2],0,-v[0], -v[1],v[0],0);
}

/** Move the pose by a small rotation and translation. */
static Pose nudge(const Pose &pose, const Vec6 &delta)
{
  Pose step;
  cv::Rodrigues(cv::Vec3d(delta(0),delta(1),delta(2)), step.R);
  step.t=cv::Vec3d(delta(3),delta(4),delta(5));
  return step*pose;
}

static double rotationBetween(const Pose &a, const Pose &b)
{
  double c=(cv::trace(a.R.t()*b.R)-1)/2;
  return acos(std::clamp(c,-1.0,1.0))*180/CV_PI;
}

/** How far off a projected corner is, and how that changes with the parameters. */
struct Residual
{
  cv::Vec2d error;
  double weight;
  cv::Matx<double,2,6> byCamera;
  cv::Matx<double,2,6> byTag;
  cv::Matx<double,2,LENS_PARAMETERS> byLens;
};

static bool computeResidual(const Camera &camera, const Pose &pose, const Pose &tag, const cv::Vec3d &corner, const cv::Vec2d &seen, Residual* out)
{
  cv::Vec3d world=tag*corner;
  cv::Vec3d p=pose*world;
  std::optional<cv::Vec2d> projected=camera.project(p);
  if(!projected)
  {
    return false;
  }
  out->error=*projected-seen;
  double size=cv::norm(out->error);
  double threshold=outlierThreshold(camera);
  out->weight=size<=threshold ? 1 : threshold/size;

  double x=p[0]/p[2];
  double y=p[1]/p[2];
  double r2=x*x+y*y;
  double d=1+camera.k1*r2+camera.k2*r2*r2;
  double dd=2*camera.k1+4*camera.k2*r2;//derivative of d by x is dd*x, by y it is dd*y
  cv::Matx22d byNormalized(d+x*x*dd, x*y*dd, x*y*dd, d+y*y*dd);
  cv::Matx23d normalizedByPoint(1/p[2],0,-x/p[2], 0,1/p[2],-y/p[2]);
  cv::Matx23d byPoint=camera.f*(byNormalized*normalizedByPoint);

  cv::Matx23d byCameraRotation=byPoint*(-1.0*cross(p));
  cv::Matx23d byWorld=byPoint*pose.R;
  cv::Matx23d byTagRotation=byWorld*(-1.0*cross(world));
  for(int row=0; row<2; row++)
  {
    for(int col=0; col<3; col++)
    {
      out->byCamera(row,col)=byCameraRotation(row,col);
      out->byCamera(row,col+3)=byPoint(row,col);
      out->byTag(row,col)=byTagRotation(row,col);
      out->byTag(row,col+3)=byWorld(row,col);
    }
    double n=row==0 ? x : y;
    out->byLens(row,0)=n*d;
    out->byLens(row,1)=camera.f*n*r2;
    out->byLens(row,2)=camera.f*n*r2*r2;
  }
  return true;
}

/** Sum of the squared pixel errors of the tag, with less weight on outliers. */
static double tagCost(const Camera &camera, const Pose &pose, const Pose &tag, const Observation &seen, const std::vector<cv::Vec3d> &corners)
{
  double cost=0;
  for(int i=0; i<4; i++)
  {
    std::optional<cv::Vec2d> projected=camera.project(pose*(tag*corners[i]));
    cost+=projected ? huberCost(cv::norm(*projected-seen.corners[i]), outlierThreshold(camera)) : 1e9;
  }
  return cost;
}

static double viewCost(const Camera &camera, const Pose &pose, const TagMap &tags, const View &view, const std::vector<cv::Vec3d> &corners)
{
  double cost=0;
  for(const Observation &seen : view.tags)
  {
    TagMap::const_iterator tag=tags.find(seen.id);
    if(tag!=tags.end())
    {
      cost+=tagCost(camera, pose, tag->second, seen, corners);
    }
  }
  return cost;
}

struct Candidate
{
  Pose pose;
  double cost;
};

/** Refine the camera pose of one view using Levenberg-Marquardt. */
static Candidate refineView(const Camera &camera, Pose pose, const TagMap &tags, const View &view, const std::vector<cv::Vec3d> &corners)
{
  double cost=viewCost(camera, pose, tags, view, corners);
  double lambda=1e-4;
  for(int iteration=0; iteration<30 && lambda<1e6; iteration++)
  {
    Matx66 H=Matx66::zeros();
    Vec6 g=Vec6::zeros();
    for(const Observation &seen : view.tags)
    {
      TagMap::const_iterator tag=tags.find(seen.id);
      for(int i=0; tag!=tags.end() && i<4; i++)
      {
        Residual r;
        if(computeResidual(camera, pose, tag->second, corners[i], seen.corners[i], &r))
        {
          H+=r.weight*(r.byCamera.t()*r.byCamera);
          g+=r.weight*(r.byCamera.t()*r.error);
        }
      }
    }
    for(int i=0; i<6; i++)
    {
      H(i,i)*=1+lambda;
    }
    Vec6 delta;
    Pose moved;
    double newCost=INFINITY;
    if(cv::solve(H, -g, delta, cv::DECOMP_CHOLESKY))
    {
      moved=nudge(pose, delta);
      newCost=viewCost(camera, moved, tags, view, corners);
    }
    if(!(newCost<cost))
    {
      lambda*=10;
      continue;
    }
    bool converged=cost-newCost<1e-9*cost;
    pose=moved;
    cost=newCost;
    lambda/=10;
    if(converged)
    {
      break;
    }
  }
  return {pose, cost};
}

/** Return the poses the tag could have relative to the camera. */
static std::vector<Pose> solveTag(const Camera &camera, const Observation &seen, const std::vector<cv::Vec3d> &corners)
{
  std::vector<cv::Point3d> object;
  std::vector<cv::Point2d> image;
  for(int i=0; i<4; i++)
  {
    object.push_back(cv::Point3d(corners[i]));
    image.push_back(cv::Point2d(seen.corners[i]));
  }
  cv::Matx33d K(camera.f,0,camera.cx, 0,camera.f,camera.cy, 0,0,1);
  cv::Vec4d distortion(camera.k1,camera.k2,0,0);
  std::vector<cv::Vec3d> rotations, translations;
  cv::solvePnPGeneric(object, image, K, distortion, rotations, translations, false, cv::SOLVEPNP_IPPE_SQUARE);
  std::vector<Pose> poses;
  for(size_t i=0; i<rotations.size(); i++)
  {
    Pose pose;
    cv::Rodrigues(rotations[i], pose.R);
    pose.t=translations[i];
    if(cv::checkRange(pose.R) && cv::checkRange(pose.t))
    {
      poses.push_back(pose);
    }
  }
  return poses;
}

/** Return the possible camera poses for the view, best first. */
static std::vector<Candidate> solveView(const Camera &camera, const TagMap &tags, const View &view, const std::vector<cv::Vec3d> &corners)
{
  std::vector<const Observation*> known;
  for(const Observation &seen : view.tags)
  {
    if(tags.count(seen.id))
    {
      known.push_back(&seen);
    }
  }
  //The biggest tags give the best starting points.
  std::sort(known.begin(),known.end(),[](const Observation* a, const Observation* b)
  {
    return cv::norm(a->corners[0]-a->corners[2])>cv::norm(b->corners[0]-b->corners[2]);
  });
  known.resize(std::min<size_t>(known.size(),3));

  std::vector<Candidate> candidates;
  for(const Observation* seen : known)
  {
    Pose tagInverse=tags.at(seen->id).inverse();
    for(const Pose &pose : solveTag(camera, *seen, corners))
    {
      candidates.push_back(refineView(camera, pose*tagInverse, tags, view, corners));
    }
  }
  std::sort(candidates.begin(),candidates.end(),[](const Candidate &a, const Candidate &b){return a.cost<b.cost;});
  std::vector<Candidate> distinct;
  for(const Candidate &candidate : candidates)
  {
    bool isNew=std::none_of(distinct.begin(),distinct.end(),[&](const Candidate &other){return rotationBetween(candidate.pose,other.pose)<1;});
    if(isNew && candidate.cost<1e9)
    {
      distinct.push_back(candidate);
    }
  }
  return distinct;
}

CameraPoses solvePoses(const std::vector<View> &views, const TagMap &tags, const Camera &camera, double tagSize, int* flipsAvoided)
{
  const std::vector<cv::Vec3d> corners=tagCorners(tagSize);
  const double noise=camera.f*3e-4;//typical error of a corner in pixels
  const double usualRotation=5;//degrees per frame

  std::vector<std::vector<Candidate>> candidates(views.size());
  cv::parallel_for_(cv::Range(0,(int)views.size()),[&](const cv::Range &range)
  {
    for(int i=range.start; i<range.end; i++)
    {
      candidates[i]=solveView(camera, tags, views[i], corners);
    }
  });

  //Viterbi algorithm: find the sequence of candidates which both fits the images and doesn't rotate more than needed.
  std::vector<std::vector<double>> total(views.size());
  std::vector<std::vector<int>> previousChoice(views.size());
  int previous=-1;
  for(size_t i=0; i<views.size(); i++)
  {
    if(candidates[i].empty())
    {
      continue;
    }
    for(const Candidate &candidate : candidates[i])
    {
      double best=0;
      int bestChoice=-1;
      if(previous!=-1)
      {
        best=INFINITY;
        double allowed=usualRotation*std::max<double>(1,views[i].frame-views[previous].frame);
        for(size_t j=0; j<candidates[previous].size(); j++)
        {
          double cost=total[previous][j]+rotationBetween(candidate.pose,candidates[previous][j].pose)/allowed;
          if(cost<best)
          {
            best=cost;
            bestChoice=(int)j;
          }
        }
      }
      total[i].push_back(best+candidate.cost/(2*noise*noise));
      previousChoice[i].push_back(bestChoice);
    }
    previous=(int)i;
  }

  CameraPoses poses(views.size());
  int avoided=0;
  if(previous!=-1)
  {
    int choice=(int)(std::min_element(total[previous].begin(),total[previous].end())-total[previous].begin());
    for(int i=previous; i>=0; i--)
    {
      if(!candidates[i].empty())
      {
        poses[i]=candidates[i][choice].pose;
        avoided+=choice!=0;
        choice=previousChoice[i][choice];
      }
    }
  }
  if(flipsAvoided!=NULL)
  {
    *flipsAvoided=avoided;
  }
  return poses;
}

static double totalCost(const std::vector<View> &views, const TagMap &tags, const CameraPoses &poses, const Camera &camera, const std::vector<cv::Vec3d> &corners)
{
  double cost=0;
  for(size_t i=0; i<views.size(); i++)
  {
    if(poses[i])
    {
      cost+=viewCost(camera, *poses[i], tags, views[i], corners);
    }
  }
  return cost;
}

void refineAll(const std::vector<View> &views, int referenceId, TagMap &tags, CameraPoses &poses, Camera &camera, double tagSize, LensUncertainty* uncertainty)
{
  const std::vector<cv::Vec3d> corners=tagCorners(tagSize);
  const int lensSize=uncertainty!=NULL ? LENS_PARAMETERS : 0;
  std::map<int,int> column;//tag id -> where its parameters are in the shared system
  int sharedSize=lensSize;
  for(const std::pair<const int,Pose> &tag : tags)
  {
    if(tag.first!=referenceId)
    {
      column[tag.first]=sharedSize;
      sharedSize+=6;
    }
  }
  if(sharedSize==0)
  {
    return;//the camera poses don't depend on each other, so solvePoses() has already found the best ones
  }

  struct ViewSystem
  {
    Matx66 inverse;
    Vec6 g;
    cv::Mat_<double> coupling;//camera pose x shared parameters
  };
  double cost=totalCost(views, tags, poses, camera, corners);
  double lambda=1e-4;
  cv::Mat_<double> undamped;
  for(int iteration=0; iteration<50 && lambda<1e8; iteration++)
  {
    //The camera poses don't affect each other, so they can be eliminated from the system, leaving a small one for the tags and the lens (Schur complement).
    cv::Mat_<double> S=cv::Mat_<double>::zeros(sharedSize,sharedSize);
    cv::Mat_<double> b=cv::Mat_<double>::zeros(sharedSize,1);
    cv::Mat_<double> reduction=cv::Mat_<double>::zeros(sharedSize,sharedSize);
    std::vector<ViewSystem> systems(views.size());
    for(size_t v=0; v<views.size(); v++)
    {
      if(!poses[v])
      {
        continue;
      }
      ViewSystem &system=systems[v];
      system.g=Vec6::zeros();
      system.coupling=cv::Mat_<double>::zeros(6,sharedSize);
      Matx66 H=Matx66::zeros();
      for(const Observation &seen : views[v].tags)
      {
        TagMap::const_iterator tag=tags.find(seen.id);
        const int tagColumn=tag==tags.end() || seen.id==referenceId ? -1 : column[seen.id];
        for(int i=0; tag!=tags.end() && i<4; i++)
        {
          Residual r;
          if(!computeResidual(camera, *poses[v], tag->second, corners[i], seen.corners[i], &r))
          {
            continue;
          }
          H+=r.weight*(r.byCamera.t()*r.byCamera);
          system.g+=r.weight*(r.byCamera.t()*r.error);
          cv::Matx<double,2,LENS_PARAMETERS+6> J;
          const int used=lensSize+(tagColumn!=-1 ? 6 : 0);
          for(int a=0; a<used; a++)
          {
            for(int row=0; row<2; row++)
            {
              J(row,a)=a<lensSize ? r.byLens(row,a) : r.byTag(row,a-lensSize);
            }
          }
          for(int a=0; a<used; a++)
          {
            int ca=a<lensSize ? a : tagColumn+a-lensSize;
            b(ca)+=r.weight*(J(0,a)*r.error[0]+J(1,a)*r.error[1]);
            for(int c=0; c<used; c++)
            {
              int cc=c<lensSize ? c : tagColumn+c-lensSize;
              S(ca,cc)+=r.weight*(J(0,a)*J(0,c)+J(1,a)*J(1,c));
            }
            for(int c=0; c<6; c++)
            {
              system.coupling(c,ca)+=r.weight*(r.byCamera(0,c)*J(0,a)+r.byCamera(1,c)*J(1,a));
            }
          }
        }
      }
      for(int i=0; i<6; i++)
      {
        H(i,i)*=1+lambda;
      }
      system.inverse=H.inv(cv::DECOMP_CHOLESKY);
      cv::Mat_<double> projected=system.coupling.t()*cv::Mat(system.inverse);
      reduction+=projected*system.coupling;
      b-=projected*cv::Mat(system.g);
    }
    undamped=S-reduction;
    for(int i=0; i<sharedSize; i++)
    {
      S(i,i)*=1+lambda;
    }
    cv::Mat_<double> shared;
    if(!cv::solve(S-reduction, -b, shared, cv::DECOMP_CHOLESKY))
    {
      lambda*=10;
      continue;
    }

    TagMap newTags=tags;
    for(const std::pair<const int,int> &entry : column)
    {
      Vec6 delta((double*)shared.ptr<double>(entry.second));
      newTags[entry.first]=nudge(tags[entry.first], delta);
    }
    Camera newCamera=camera;
    if(lensSize>0)
    {
      newCamera.f+=shared(0);
      newCamera.k1+=shared(1);
      newCamera.k2+=shared(2);
    }
    CameraPoses newPoses=poses;
    for(size_t v=0; v<views.size(); v++)
    {
      if(poses[v])
      {
        cv::Mat_<double> coupled=systems[v].coupling*shared;
        Vec6 delta=systems[v].inverse*(-(systems[v].g+Vec6((double*)coupled.ptr<double>())));
        newPoses[v]=nudge(*poses[v], delta);
      }
    }
    double newCost=newCamera.f>0 ? totalCost(views, newTags, newPoses, newCamera, corners) : INFINITY;
    if(!(newCost<cost))
    {
      lambda*=10;
      continue;
    }
    bool converged=cost-newCost<1e-7*cost;
    tags=newTags;
    camera=newCamera;
    poses=newPoses;
    cost=newCost;
    lambda/=10;
    if(converged)
    {
      break;
    }
  }

  if(uncertainty!=NULL)
  {
    size_t measurements=0;
    size_t parameters=sharedSize;
    for(size_t v=0; v<views.size(); v++)
    {
      if(poses[v])
      {
        parameters+=6;
        for(const Observation &seen : views[v].tags)
        {
          measurements+=tags.count(seen.id)*8;
        }
      }
    }
    cv::Mat_<double> covariance=undamped.inv(cv::DECOMP_SVD);
    double variance=measurements>parameters ? cost/(measurements-parameters) : INFINITY;
    uncertainty->f=sqrt(variance*covariance(0,0));
    uncertainty->k1=sqrt(variance*covariance(1,1));
    uncertainty->k2=sqrt(variance*covariance(2,2));
  }
}

double medianError(const std::vector<View> &views, const TagMap &tags, const CameraPoses &poses, const Camera &camera, double tagSize)
{
  const std::vector<cv::Vec3d> corners=tagCorners(tagSize);
  std::vector<double> errors;
  for(size_t v=0; v<views.size(); v++)
  {
    for(const Observation &seen : views[v].tags)
    {
      TagMap::const_iterator tag=tags.find(seen.id);
      for(int i=0; poses[v] && tag!=tags.end() && i<4; i++)
      {
        std::optional<cv::Vec2d> projected=camera.project(*poses[v]*(tag->second*corners[i]));
        errors.push_back(projected ? cv::norm(*projected-seen.corners[i]) : INFINITY);
      }
    }
  }
  if(errors.empty())
  {
    return INFINITY;
  }
  std::nth_element(errors.begin(),errors.begin()+errors.size()/2,errors.end());
  return errors[errors.size()/2];
}

static bool seesAny(const View &view, const TagMap &tags)
{
  return std::any_of(view.tags.begin(),view.tags.end(),[&](const Observation &seen){return tags.count(seen.id)>0;});
}

TagMap buildTagMap(const std::vector<View> &allViews, int referenceId, const Camera &camera, double tagSize)
{
  const std::vector<cv::Vec3d> corners=tagCorners(tagSize);

  //A few dozen views of each pair of tags are enough to place them.
  std::map<std::pair<int,int>,std::vector<size_t>> pairs;
  for(size_t v=0; v<allViews.size(); v++)
  {
    for(const Observation &a : allViews[v].tags)
    {
      for(const Observation &b : allViews[v].tags)
      {
        if(a.id<b.id)
        {
          pairs[{a.id,b.id}].push_back(v);
        }
      }
    }
  }
  std::set<size_t> chosen;
  for(const auto &pair : pairs)
  {
    for(size_t v : pickEvenly(pair.second,30))
    {
      chosen.insert(v);
    }
  }
  std::vector<View> views;
  for(size_t v : chosen)
  {
    views.push_back(allViews[v]);
  }

  TagMap tags;
  tags[referenceId]=Pose();
  std::set<int> rejected;
  while(true)
  {
    //Next, place the tag that is most often seen together with the ones we have.
    std::map<int,std::vector<const View*>> shared;
    for(const View &view : views)
    {
      if(seesAny(view, tags))
      {
        for(const Observation &seen : view.tags)
        {
          if(!tags.count(seen.id) && !rejected.count(seen.id))
          {
            shared[seen.id].push_back(&view);
          }
        }
      }
    }
    int id=-1;
    size_t most=2;//a false detection is unlikely to repeat in 3 views
    for(const auto &entry : shared)
    {
      if(entry.second.size()>most)
      {
        most=entry.second.size();
        id=entry.first;
      }
    }
    if(id==-1)
    {
      return tags;
    }

    //Each view suggests a few poses. The right one agrees with all the views.
    std::vector<Pose> suggestions;
    for(const View* view : pickEvenly(shared[id],10))
    {
      const Observation &seen=*std::find_if(view->tags.begin(),view->tags.end(),[&](const Observation &o){return o.id==id;});
      for(const Candidate &candidate : solveView(camera, tags, *view, corners))
      {
        for(const Pose &pose : solveTag(camera, seen, corners))
        {
          suggestions.push_back(candidate.pose.inverse()*pose);
        }
      }
    }
    std::vector<const View*> judges=pickEvenly(shared[id],20);
    std::vector<double> costs(suggestions.size());
    std::atomic<double> lowest{INFINITY};
    cv::parallel_for_(cv::Range(0,(int)suggestions.size()),[&](const cv::Range &range)
    {
      for(int i=range.start; i<range.end; i++)
      {
        TagMap extended=tags;
        extended[id]=suggestions[i];
        for(const View* view : judges)
        {
          std::vector<Candidate> candidates=solveView(camera, extended, *view, corners);
          costs[i]+=candidates.empty() ? 1e9 : candidates[0].cost;
          if(costs[i]>lowest)
          {
            break;//most suggestions are wrong, which shows after a few views
          }
        }
        double previous=lowest;
        while(costs[i]<previous && !lowest.compare_exchange_weak(previous,costs[i])) {}
      }
    });
    if(suggestions.empty())
    {
      rejected.insert(id);
      continue;
    }
    TagMap extended=tags;
    extended[id]=suggestions[std::min_element(costs.begin(),costs.end())-costs.begin()];
    CameraPoses poses=solvePoses(views, extended, camera, tagSize);
    Camera fixedCamera=camera;
    refineAll(views, referenceId, extended, poses, fixedCamera, tagSize);

    //A tag which moves or has a different size doesn't fit anywhere.
    std::vector<double> errors;
    for(size_t v=0; v<views.size(); v++)
    {
      for(const Observation &seen : views[v].tags)
      {
        if(seen.id==id && poses[v] && seesAny(views[v], tags))
        {
          errors.push_back(tagCost(camera, *poses[v], extended[id], seen, corners)/4);
        }
      }
    }
    if(errors.empty())
    {
      rejected.insert(id);
      continue;
    }
    std::nth_element(errors.begin(),errors.begin()+errors.size()/2,errors.end());
    double threshold=outlierThreshold(camera);
    if(errors[errors.size()/2]>huberCost(2*threshold,threshold))
    {
      rejected.insert(id);
      continue;
    }
    tags=extended;
  }
}
