from pathlib import Path
O=Path('/home/zhaolab/outdoor_navigation/runs/nov17_evening_review_20261117/tracking')
s=(O/'baseline.cpp').read_text()
s=s.replace('stages_.clear();stage_=0;full_path_=path;', 'const bool replacing=!stages_.empty();\n    stages_.clear();stage_=0;full_path_=path;')
s=s.replace('    loadStage();\n  }\n  geometry_msgs', '    handoff_pending_=replacing;\n    loadStage();\n  }\n  geometry_msgs')
s=s.replace('    const bool correction=mapCorrection(pose,wz_max);','    if(handoff_pending_) {handoff_pending_=false;connectReplacement(pose,wz_max);}\n    const bool correction=mapCorrection(pose,wz_max);')
marker='  bool mapCorrection(const geometry_msgs::msg::PoseStamped & pose,double wz_max) {'
function=r'''  // A replacement's first in-place turn was computed at an earlier position.
  // While already driving, join its translation from the current body tangent.
  // Keep the native pivot if no forward, body-clear connection exists.
  bool connectReplacement(const geometry_msgs::msg::PoseStamped & pose,double wz_max) {
    if(stage_!=0||stages_.size()<2||!stages_[0].rotation||stages_[1].rotation) return false;
    const auto & path=stages_[1].path;if(path.poses.size()<2)return false;
    std::vector<geometry_msgs::msg::PoseStamped> p;std::vector<double> arc(path.poses.size(),0.);
    for(size_t i=0;i<path.poses.size();++i) {p.push_back(inFrame(path.poses[i],pose.header.frame_id));if(i)arc[i]=arc[i-1]+std::hypot(p[i].pose.position.x-p[i-1].pose.position.x,p[i].pose.position.y-p[i-1].pose.position.y);}
    const double px=pose.pose.position.x,py=pose.pose.position.y,heading=tf2::getYaw(pose.pose.orientation);
    double best=std::numeric_limits<double>::infinity(),nearest_arc=0.;
    for(size_t i=0;i+1<p.size();++i) {
      const auto & a=p[i].pose.position;const auto & b=p[i+1].pose.position;
      const double dx=b.x-a.x,dy=b.y-a.y,l2=dx*dx+dy*dy;if(l2<1e-12)continue;
      const double u=std::clamp(((px-a.x)*dx+(py-a.y)*dy)/l2,0.,1.);const double d=std::hypot(px-a.x-u*dx,py-a.y-u*dy);
      if(d<best) {best=d;nearest_arc=arc[i]+u*std::sqrt(l2);}
    }
    auto node=parent_.lock();double min_speed=.15;node->get_parameter(name_+".regulated_linear_scaling_min_speed",min_speed);
    // Search the nearby replacement prefix, leaving its later turns and goal intact.
    for(double join=.5;join<=3.01;join+=.5) {
      const size_t j=std::min<size_t>(std::lower_bound(arc.begin(),arc.end(),std::min(arc.back(),nearest_arc+join))-arc.begin(),p.size()-1);
      const auto & end=p[j].pose.position;const double eh=tf2::getYaw(p[j].pose.orientation);
      const double d=std::hypot(end.x-px,end.y-py);
      if(d<1e-3||(end.x-px)*std::cos(heading)+(end.y-py)*std::sin(heading)<=0)continue;
      const double ax=d*std::cos(heading),ay=d*std::sin(heading),bx=d*std::cos(eh),by=d*std::sin(eh);
      nav_msgs::msg::Path connected;connected.header=path.header;connected.header.stamp=node->now();
      const int n=std::max(2,int(std::ceil(2*d/.01)));bool valid=true;double previous_yaw=heading;
      for(int k=0;k<=n;++k) {
        const double u=double(k)/n,u2=u*u,u3=u2*u;
        const double x=(2*u3-3*u2+1)*px+(u3-2*u2+u)*ax+(-2*u3+3*u2)*end.x+(u3-u2)*bx;
        const double y=(2*u3-3*u2+1)*py+(u3-2*u2+u)*ay+(-2*u3+3*u2)*end.y+(u3-u2)*by;
        const double dx=(6*u2-6*u)*px+(3*u2-4*u+1)*ax+(-6*u2+6*u)*end.x+(3*u2-2*u)*bx;
        const double dy=(6*u2-6*u)*py+(3*u2-4*u+1)*ay+(-6*u2+6*u)*end.y+(3*u2-2*u)*by;
        const double ddx=(12*u-6)*px+(6*u-4)*ax+(-12*u+6)*end.x+(6*u-2)*bx;
        const double ddy=(12*u-6)*py+(6*u-4)*ay+(-12*u+6)*end.y+(6*u-2)*by;
        const double speed=std::hypot(dx,dy),curvature=(dx*ddy-dy*ddx)/std::max(1e-12,speed*speed*speed),yaw=std::atan2(dy,dx);
        if(dx*(end.x-px)+dy*(end.y-py)<=0||std::abs(curvature)*min_speed>wz_max||std::abs(angle(yaw-previous_yaw))>.02) {valid=false;break;}
        auto sample=pose;sample.pose.position.x=x;sample.pose.position.y=y;sample.pose.position.z=0;
        sample.pose.orientation.x=sample.pose.orientation.y=0;sample.pose.orientation.z=std::sin(yaw/2);sample.pose.orientation.w=std::cos(yaw/2);
        if(collisionAlongCommand(sample,geometry_msgs::msg::Twist(),0.)) {valid=false;break;}
        sample=inFrame(sample,path.header.frame_id);sample.header=connected.header;connected.poses.push_back(sample);previous_yaw=yaw;
      }
      if(!valid)continue;
      connected.poses.insert(connected.poses.end(),path.poses.begin()+j+1,path.poses.end());
      stages_[1].path=connected;stage_=1;loadStage();
      RCLCPP_INFO(node->get_logger(),"Replacement path joined continuously: %.3f m connector, %zu samples; skipped stale initial pivot",d,connected.poses.size());return true;
    }
    return false;
  }
'''
assert marker in s;s=s.replace(marker,function+marker)
s=s.replace('  bool map_transform_initialized_=false;', '  bool handoff_pending_=false;\n  bool map_transform_initialized_=false;')
(O/'candidate.cpp').write_text(s)
