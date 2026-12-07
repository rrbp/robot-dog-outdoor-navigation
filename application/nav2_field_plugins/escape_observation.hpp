#pragma once
#include "escape_sweep.hpp"
#include <array>
#include <vector>
namespace outdoor_navigation::escape {
struct Ray {double x,y,dx,dy;};
// Coverage uses recent lower-hemisphere rays in nav_odom and the actual
// rectangles occupied by the robot over the same sensor timeout. Reproject
// onto each transverse strip of newly entered body area at costmap resolution.
inline double rearObserved(const std::vector<Ray>& rays,const std::vector<Pose>& trail,
  Pose body, Rect rect, double res, double limit)
{
  double c=std::cos(body.yaw),s=std::sin(body.yaw);
  const int bins=std::max(1,int(std::ceil((rect.left-rect.right)/res)));
  std::vector<Ray> local;local.reserve(rays.size());
  for(const auto &r:rays){
    double x=r.x-body.x,y=r.y-body.y;
    local.push_back({c*x+s*y,-s*x+c*y,c*r.dx+s*r.dy,-s*r.dx+c*r.dy});
  }
  const int steps=std::max(1,int(std::ceil(limit/res-1e-6)));
  for(int i=1;i<=steps;++i){
    const double distance=limit*i/steps, x=rect.rear-distance;
    std::vector<bool> seen(bins);
    for(const auto &r:local){
      if(std::abs(r.dx)<1e-6)continue;
      double f=(x-r.x)/r.dx;
      if(f<=0||f>1)continue;
      double y=r.y+f*r.dy;
      int bin=std::floor((y-rect.right)/(rect.left-rect.right)*bins);
      if(bin>=0&&bin<bins)seen[bin]=true;
    }
    for(int j=0;j<bins;++j){
      if(seen[j])continue;
      double y=rect.right+(j+.5)/bins*(rect.left-rect.right);
      double X=body.x+c*x-s*y,Y=body.y+s*x+c*y;
      bool crossed=false;
      for(const auto &q:trail){
        double C=std::cos(q.yaw),S=std::sin(q.yaw);
        double fx=C*(X-q.x)+S*(Y-q.y),fy=-S*(X-q.x)+C*(Y-q.y);
        if(fx>=rect.rear&&fx<=rect.front&&fy>=rect.right&&fy<=rect.left){crossed=true;break;}
      }
      if(!crossed)return limit*(i-1)/steps;
    }
  }
  return limit;
}
}
