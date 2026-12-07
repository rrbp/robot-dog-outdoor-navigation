#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

// For a straight translation at fixed yaw, the exact swept rectangle is the
// union of the start and end rectangles and every cross-section between them.
// Compare each occupied grid *square*, including its area, with that rectangle.
namespace outdoor_navigation::escape
{
struct Rect {double rear, front, right, left;};
struct Pose {double x, y, yaw;};
struct Map {int nx, ny; double resolution, ox, oy; const uint8_t * data;};

inline bool intersects(const Rect & b, double x, double y, double c, double s, double r)
{
  const double dx=x-(b.front+b.rear)/2, dy=y-(b.left+b.right)/2;
  const double hx=(b.front-b.rear)/2, hy=(b.left-b.right)/2;
  const double margin=r*(std::abs(c)+std::abs(s))/2;
  return std::abs(dx)<=hx+margin && std::abs(dy)<=hy+margin &&
    std::abs(c*dx-s*dy)<=std::abs(c)*hx+std::abs(s)*hy+r/2 &&
    std::abs(s*dx+c*dy)<=std::abs(s)*hx+std::abs(c)*hy+r/2;
}
inline Rect sweep(Rect rect, double d)
{
  rect.front+=std::max(0.,d);
  rect.rear+=std::min(0.,d);
  return rect;
}
struct Result {bool clear=true, padding_contact=false;};

// Permit departure from existing padding contact only when the complete body
// stays free, the padding does not acquire new contacts, and ends fully free.
inline Result corridor(const Map & m, Pose p, Rect pad, double padding, double d)
{
  Rect body{pad.rear+padding,pad.front-padding,pad.right+padding,pad.left-padding};
  const Rect swept=sweep(pad,d), physical=sweep(body,d);
  Rect end=pad; end.front+=d; end.rear+=d;
  const double c=std::cos(p.yaw),s=std::sin(p.yaw),r=m.resolution;
  const double radius=std::hypot(std::max(-swept.rear,swept.front),std::max(-swept.right,swept.left))+r;
  Result result;
  for(int iy=std::floor((p.y-radius-m.oy)/r);iy<=std::floor((p.y+radius-m.oy)/r);++iy){
    for(int ix=std::floor((p.x-radius-m.ox)/r);ix<=std::floor((p.x+radius-m.ox)/r);++ix){
      const int cost=(ix<0||iy<0||ix>=m.nx||iy>=m.ny)?255:m.data[iy*m.nx+ix];
      if(cost<254){continue;} // 1..253 encode distance costs, not occupied squares.
      double dx=m.ox+(ix+.5)*r-p.x,dy=m.oy+(iy+.5)*r-p.y;
      const double x=c*dx+s*dy,y=-s*dx+c*dy;
      if(!intersects(swept,x,y,c,s,r)){continue;}
      const bool current=intersects(pad,x,y,c,s,r);
      result.padding_contact |= current;
      if(cost==255 || !current || intersects(physical,x,y,c,s,r) || intersects(end,x,y,c,s,r) ||
        (d>0 && x>body.front) || (d<0 && x<body.rear)){result.clear=false;}
    }
  }
  return result;
}
}
