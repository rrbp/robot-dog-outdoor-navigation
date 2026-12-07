#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <mutex>
#include <vector>
#include <limits>
#include "nav2_core/controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_loader.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/header.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"

namespace outdoor_navigation {
static double angle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

// Intermediate lattice rotations must be reached more accurately than the
// application's final arrival tolerance. Otherwise a .25m goal tolerance stops
// a translation before its validated rotation footprint has been reached.
class SegmentGoalChecker : public nav2_core::GoalChecker {
public:
  void initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr &, const std::string &,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {}
  void reset() override {}
  bool isGoalReached(const geometry_msgs::msg::Pose & a, const geometry_msgs::msg::Pose & b,
    const geometry_msgs::msg::Twist &) override {
    return std::hypot(a.position.x-b.position.x,a.position.y-b.position.y)<.025 &&
      std::abs(angle(tf2::getYaw(a.orientation)-tf2::getYaw(b.orientation)))<.025;
  }
  bool getTolerances(geometry_msgs::msg::Pose & p, geometry_msgs::msg::Twist & v) override {
    p.position.x=p.position.y=.025; p.orientation.w=std::cos(.025/2);
    p.orientation.z=std::sin(.025/2); v=geometry_msgs::msg::Twist();return true;
  }
};

class ForwardSegmentController : public nav2_core::Controller {
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
      std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
      std::shared_ptr<nav2_costmap_2d::Costmap2DROS> cm) override {
    parent_=parent;name_=name;tf_=tf;cm_=cm;auto node=parent.lock();
    const auto declare=[&](const std::string & key, auto value) {
      nav2_util::declare_parameter_if_not_declared(node,name+"."+key,rclcpp::ParameterValue(value));
    };
    declare("tracking_plugin",std::string("nav2_mppi_controller::MPPIController"));
    declare("pivot_xy_tolerance",.07);declare("pivot_yaw_tolerance",.04);
    declare("pivot_stop_velocity",.04);declare("pivot_gain",1.5);
    declare("collision_projection_time",1.0);declare("vx_max",1.0);declare("desired_linear_vel",1.0);declare("wz_max",.4);
    declare("vy_max",0.);declare("time_steps",56);declare("model_dt",.05);declare("prune_distance",3.0);
    declare("map_correction_lateral_threshold",.10);declare("map_correction_join_distance",2.0);
    node->get_parameter(name+".tracking_plugin",tracking_plugin_);
    node->get_parameter(name+".pivot_xy_tolerance",xy_tolerance_);
    node->get_parameter(name+".pivot_yaw_tolerance",yaw_tolerance_);
    node->get_parameter(name+".pivot_stop_velocity",stop_velocity_);
    node->get_parameter(name+".pivot_gain",pivot_gain_);
    node->get_parameter(name+".collision_projection_time",projection_time_);
    loader_=std::make_unique<pluginlib::ClassLoader<nav2_core::Controller>>("nav2_core","nav2_core::Controller");
    tracking_=loader_->createSharedInstance(tracking_plugin_);
    tracking_->configure(parent,name,tf,cm);
    rejected_path_ = node->create_publisher<std_msgs::msg::Header>(
      "/navigation/control_rejected_path", rclcpp::QoS(1).reliable());
    diagnostics_=node->create_publisher<std_msgs::msg::String>("/navigation/controller_diagnostics",10);
    reference_=node->create_publisher<nav_msgs::msg::Path>("/navigation/controller_reference",rclcpp::QoS(1).transient_local());
    corrections_=node->create_publisher<std_msgs::msg::String>("/navigation/map_correction",10);
  }
  void cleanup() override {tracking_->cleanup();rejected_path_.reset();diagnostics_.reset();reference_.reset();corrections_.reset();tracking_.reset();loader_.reset();}
  void activate() override {tracking_->activate();rejected_path_->on_activate();diagnostics_->on_activate();reference_->on_activate();corrections_->on_activate();}
  void deactivate() override {tracking_->deactivate();rejected_path_->on_deactivate();diagnostics_->on_deactivate();reference_->on_deactivate();corrections_->on_deactivate();}
  void reset() override {tracking_->reset();stages_.clear();stage_=0;}
  // ControllerServer publishes zero and resets immediately when cancel returns true.
  bool cancel() override {return true;}
  void setSpeedLimit(const double & speed, const bool & percentage) override {
    std::lock_guard<std::mutex> lock(command_mutex_);
    external_limit_=speed;external_percentage_=percentage;tracking_->setSpeedLimit(speed,percentage);
  }
  void setPlan(const nav_msgs::msg::Path & path) override {
    if(path.poses.empty()) throw nav2_core::InvalidPath("Empty forward path");
    rejection_notified_ = false;
    const bool replacing=!stages_.empty();
    stages_.clear();stage_=0;full_path_=path;
    map_transform_initialized_=false;
    size_t first=0,i=0;
    while(i+1<path.poses.size()) {
      if(rotationEdge(path.poses[i],path.poses[i+1])) {
        if(i>first) addTranslation(path,first,i);
        const auto start=i;
        while(i+1<path.poses.size() && rotationEdge(path.poses[i],path.poses[i+1])) ++i;
        Stage s;s.rotation=true;s.first=start;s.last=i;s.path.header=path.header;
        s.path.poses={path.poses[start],path.poses[i]};
        for(size_t j=start;j<i;++j) s.turn+=angle(tf2::getYaw(path.poses[j+1].pose.orientation)-tf2::getYaw(path.poses[j].pose.orientation));
        stages_.push_back(s);first=i;
      } else ++i;
    }
    if(first+1<path.poses.size()) addTranslation(path,first,path.poses.size()-1);
    if(stages_.empty()) {Stage s;s.path=path;s.first=0;s.last=path.poses.size()-1;stages_.push_back(s);}
    handoff_pending_=replacing;
    loadStage();
  }
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
      const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
      nav2_core::GoalChecker * final_checker) override {
    std::lock_guard<std::mutex> lock(command_mutex_);
    try {
      auto command = checkedVelocity(pose, velocity, final_checker);
      rejection_notified_ = false;
      return command;
    } catch (const nav2_core::NoValidControl &) {
      // RPP can reject a collision before the wrapper's final footprint sweep.
      // The controller server retains its normal zero-command/braking behavior.
      if (!rejection_notified_) {
        rejected_path_->publish(full_path_.header);
        rejection_notified_ = true;
      }
      throw;
    }
  }

private:
  geometry_msgs::msg::TwistStamped checkedVelocity(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * final_checker)
  {
    if(stages_.empty()) throw nav2_core::InvalidPath("Forward controller has no path");
    auto node=parent_.lock();double vx_max,wz_max;
    node->get_parameter(name_+".vx_max",vx_max);node->get_parameter(name_+".wz_max",wz_max);
    // Existing web speed controls keep using FollowPath.vx_max with either delegate.
    if(external_limit_>0) vx_max=std::min(vx_max,external_percentage_?vx_max*external_limit_/100:external_limit_);
    tracking_->setSpeedLimit(vx_max,false);
    if(handoff_pending_) {handoff_pending_=false;connectReplacement(pose,wz_max);}
    const bool correction=mapCorrection(pose,wz_max);
    auto & s=stages_[stage_];auto end=inFrame(s.path.poses.back(),pose.header.frame_id);
    double distance=std::hypot(end.pose.position.x-pose.pose.position.x,end.pose.position.y-pose.pose.position.y);
    double heading=angle(tf2::getYaw(end.pose.orientation)-tf2::getYaw(pose.pose.orientation));
    geometry_msgs::msg::TwistStamped cmd;cmd.header=pose.header;cmd.header.frame_id=cm_->getBaseFrameID();
    std::string mode=s.rotation?"pivot":(correction?"map_correction":"track");
    if(s.rotation) {
      // A terminal pivot stays anchored to the requested arrival position.
      if(stage_+1==stages_.size() && distance>std::max(.45,xy_tolerance_*3.5))
        throw nav2_core::InvalidPath("Final pivot moved from goal position; replan from current pose");
      // The replacement plan may have been computed while the old one was
      // still driving. Finish braking before judging its fixed pivot position.
      if(!pivot_started_ && std::hypot(velocity.linear.x,velocity.linear.y)>stop_velocity_) {
        if(collisionAlongCommand(pose,cmd.twist)) throw nav2_core::NoValidControl("Body overlaps obstacle while braking for pivot");
        publish("braking_for_pivot",distance,heading,cmd.twist);return cmd;
      }
      if(!pivot_started_ && distance>xy_tolerance_*2) {
        throw nav2_core::InvalidPath("Replacement pivot is behind stopped body; replan from current pose");
      }
      const double current_yaw=tf2::getYaw(pose.pose.orientation);
      if(!rotation_initialized_) {
        const auto start=inFrame(s.path.poses.front(),pose.header.frame_id);
        rotation_remaining_=s.turn+angle(tf2::getYaw(start.pose.orientation)-current_yaw);
        rotation_initialized_=true;
      } else {
        rotation_remaining_-=angle(current_yaw-rotation_previous_yaw_);
        // Keep the selected signed turn while a map localization correction
        // changes its target orientation in the local navigation frame.
        rotation_remaining_+=angle(tf2::getYaw(end.pose.orientation)-rotation_previous_end_yaw_);
      }
      rotation_previous_end_yaw_=tf2::getYaw(end.pose.orientation);
      rotation_previous_yaw_=current_yaw;heading=rotation_remaining_;
      // A legged in-place turn can translate the body slightly. Revalidate the
      // complete remaining rotation at its actual position before rebasing the
      // rotation point. The following segment remains the native forward-only
      // controller, whose actual command sweep is checked below on every cycle.
      if(!pivot_started_ || distance>xy_tolerance_*2) {
        auto turn=cmd.twist;turn.angular.z=std::copysign(std::max(.01,wz_max),heading);
        const double turn_duration=std::abs(heading)>yaw_tolerance_?std::abs(heading)/std::max(.01,wz_max):0.;
        if(collisionAlongCommand(pose,turn,turn_duration)) {
          throw nav2_core::NoValidControl("Remaining pivot footprint overlaps obstacle at current pose");
        }
        if(stage_+1<stages_.size()) {
          auto anchor=inFrame(pose,s.path.header.frame_id);
          s.path.poses.front().pose.position=anchor.pose.position;
          s.path.poses.back().pose.position=anchor.pose.position;
          distance=0;
        }
      }
      // A transit pivot may re-anchor after a checked body shift. A terminal
      // pivot must keep the requested goal position, so retain its settling rule.
      if((!pivot_started_ || stage_+1==stages_.size()) && std::hypot(velocity.linear.x,velocity.linear.y)>stop_velocity_) mode="braking_for_pivot";
      else {pivot_started_=true;
        if(std::abs(heading)>yaw_tolerance_) {
          const double raw=std::clamp(pivot_gain_*heading,-wz_max,wz_max);
          const double min_wz=std::min(wz_max,std::abs(heading)>=.15?.40:.28);
          cmd.twist.angular.z=std::abs(raw)<min_wz?std::copysign(min_wz,heading):raw;
        }
        else if(std::abs(velocity.angular.z)>.06) mode="settling_pivot";
        else if(stage_+1<stages_.size()) {++stage_;loadStage();mode="pivot_complete";}
        else {
          const auto goal=inFrame(full_path_.poses.back(),pose.header.frame_id);
          if(!final_checker->isGoalReached(pose.pose,goal.pose,velocity))
            throw nav2_core::InvalidPath("Final pivot drifted outside goal tolerance; replan from current pose");
          mode="complete";
        }
      }
    } else if(stage_+1<stages_.size() && distance<=xy_tolerance_) {
      mode="braking_for_pivot";
      if(std::hypot(velocity.linear.x,velocity.linear.y)<=stop_velocity_) {++stage_;loadStage();}
    } else {
      auto checker=stage_+1<stages_.size()?static_cast<nav2_core::GoalChecker *>(&segment_checker_):final_checker;
      bool receding=false;
      try {
        cmd=tracking_->computeVelocityCommands(pose,velocity,checker);
        cmd.twist.linear.y=0;cmd.twist.linear.x=std::clamp(cmd.twist.linear.x,0.,vx_max);
        // Preserve commanded curvature when the yaw interface saturates.
        if(std::abs(cmd.twist.angular.z)>wz_max) {
          const double scale=wz_max/std::abs(cmd.twist.angular.z);
          cmd.twist.linear.x*=scale;cmd.twist.angular.z*=scale;
        }
        // Prevent short-segment approach scaling from stalling inside Lite3's trot deadzone.
        const double min_track_vx=std::min(vx_max,.22);
        if(cmd.twist.linear.x>.01 && cmd.twist.linear.x<min_track_vx && distance>xy_tolerance_) {
          const double boost=min_track_vx/cmd.twist.linear.x;
          cmd.twist.linear.x=min_track_vx;
          cmd.twist.angular.z=std::clamp(cmd.twist.angular.z*boost,-wz_max,wz_max);
        }
      } catch (const nav2_core::NoValidControl &) {
        geometry_msgs::msg::Twist escape_cmd;
        escape_cmd.linear.x=std::min(.20,vx_max);
        escape_cmd.angular.z=0.;
        if(std::abs(localPathHeadingError(pose,s.path))<.75 && canRecedeForward(pose,escape_cmd)) {
          cmd.twist=escape_cmd;
          mode="forward_recede";
          receding=true;
        } else {
          throw;
        }
      }
      if(!receding && collisionAlongCommand(pose,cmd.twist)) {
        geometry_msgs::msg::Twist escape_cmd;
        escape_cmd.linear.x=std::min(.20,vx_max);
        escape_cmd.angular.z=0.;
        if(std::abs(localPathHeadingError(pose,s.path))<.75 && canRecedeForward(pose,escape_cmd)) {
          cmd.twist=escape_cmd;
          mode="forward_recede";
          receding=true;
        } else {
          publish("collision_stop",distance,heading,geometry_msgs::msg::Twist());
          throw nav2_core::NoValidControl("Forward command or pivot footprint overlaps obstacle");
        }
      }
    }
    if(s.rotation && collisionAlongCommand(pose,cmd.twist)) {
      publish("collision_stop",distance,heading,geometry_msgs::msg::Twist());
      throw nav2_core::NoValidControl("Forward command or pivot footprint overlaps obstacle");
    }
    publish(mode,distance,heading,cmd.twist);return cmd;
  }
private:
  struct Stage {bool rotation=false;double turn=0;size_t first=0,last=0;nav_msgs::msg::Path path;};
  static bool rotationEdge(const geometry_msgs::msg::PoseStamped & a,const geometry_msgs::msg::PoseStamped & b) {
    return std::hypot(a.pose.position.x-b.pose.position.x,a.pose.position.y-b.pose.position.y)<1e-5 &&
      std::abs(angle(tf2::getYaw(a.pose.orientation)-tf2::getYaw(b.pose.orientation)))>1e-5;
  }
  void addTranslation(const nav_msgs::msg::Path & p,size_t first,size_t last) {
    Stage s;s.first=first;s.last=last;s.path.header=p.header;
    s.path.poses.assign(p.poses.begin()+first,p.poses.begin()+last+1);stages_.push_back(s);
  }
  void loadStage() {rotation_initialized_=false;pivot_started_=false;tracking_->reset();if(!stages_[stage_].rotation) tracking_->setPlan(stages_[stage_].path);reference_->publish(stages_[stage_].path);}
  // A replacement's first in-place turn was computed at an earlier position.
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
    for(double join=3.;join>=.49;join-=.5) {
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
  bool mapCorrection(const geometry_msgs::msg::PoseStamped & pose,double wz_max) {
    auto & stage=stages_[stage_];const auto & path=stage.path;
    if(path.header.frame_id.empty()||path.header.frame_id==pose.header.frame_id) return false;
    const auto tr=tf_->lookupTransform(pose.header.frame_id,path.header.frame_id,tf2::TimePointZero);
    const double tx=tr.transform.translation.x,ty=tr.transform.translation.y,th=tf2::getYaw(tr.transform.rotation);
    const double c=std::cos(th),s=std::sin(th),px=pose.pose.position.x,py=pose.pose.position.y,heading=tf2::getYaw(pose.pose.orientation);
    double lateral=0.;
    if(map_transform_initialized_) {
      // Compare the same local robot position under the old and new map TF.
      const double dx=px-map_tx_,dy=py-map_ty_,oc=std::cos(map_th_),os=std::sin(map_th_);
      const double x=oc*dx+os*dy,y=-os*dx+oc*dy;
      lateral=-std::sin(heading)*(tx+c*x-s*y-px)+std::cos(heading)*(ty+s*x+c*y-py);
    }
    const double old_tx=map_tx_,old_ty=map_ty_,old_th=map_th_;
    const bool had_transform=map_transform_initialized_;
    auto node=parent_.lock();double threshold,join_distance;node->get_parameter(name_+".map_correction_lateral_threshold",threshold);node->get_parameter(name_+".map_correction_join_distance",join_distance);
    if(had_transform&&stage.rotation) return false;
    if(!had_transform||std::abs(lateral)<=threshold||path.poses.size()<2) {
      map_tx_=tx;map_ty_=ty;map_th_=th;map_transform_initialized_=true;return false;
    }
    struct P {double x,y,h;};std::vector<P> points;std::vector<double> arc(path.poses.size(),0.);
    for(size_t i=0;i<path.poses.size();++i) {
      const auto & p=path.poses[i].pose;points.push_back({tx+c*p.position.x-s*p.position.y,ty+s*p.position.x+c*p.position.y,angle(th+tf2::getYaw(p.orientation))});
      if(i) arc[i]=arc[i-1]+std::hypot(points[i].x-points[i-1].x,points[i].y-points[i-1].y);
    }
    double best=std::numeric_limits<double>::infinity(),nearest_arc=0.;
    for(size_t i=0;i+1<points.size();++i) {
      const double dx=points[i+1].x-points[i].x,dy=points[i+1].y-points[i].y,l2=dx*dx+dy*dy;if(l2<1e-12) continue;
      const double u=std::clamp(((px-points[i].x)*dx+(py-points[i].y)*dy)/l2,0.,1.);
      const double d=std::hypot(px-points[i].x-u*dx,py-points[i].y-u*dy);
      if(d<best) {best=d;nearest_arc=arc[i]+u*std::sqrt(l2);}
    }
    const auto j=std::min<size_t>(std::lower_bound(arc.begin(),arc.end(),std::min(arc.back(),nearest_arc+join_distance))-arc.begin(),points.size()-1);
    const auto end=points[j];const double d=std::hypot(end.x-px,end.y-py);
    if(d<1e-3) return false;
    const double m0x=d*std::cos(heading),m0y=d*std::sin(heading),m1x=d*std::cos(end.h),m1y=d*std::sin(end.h);
    const int n=std::max(2,int(std::ceil(2*d/.025)));nav_msgs::msg::Path corrected;corrected.header=path.header;corrected.header.stamp=node->now();
    double min_speed=.15;node->get_parameter(name_+".regulated_linear_scaling_min_speed",min_speed);
    for(int i=0;i<=n;++i) {
      const double u=double(i)/n,u2=u*u,u3=u2*u;
      const double x=(2*u3-3*u2+1)*px+(u3-2*u2+u)*m0x+(-2*u3+3*u2)*end.x+(u3-u2)*m1x;
      const double y=(2*u3-3*u2+1)*py+(u3-2*u2+u)*m0y+(-2*u3+3*u2)*end.y+(u3-u2)*m1y;
      const double dx=(6*u2-6*u)*px+(3*u2-4*u+1)*m0x+(-6*u2+6*u)*end.x+(3*u2-2*u)*m1x;
      const double dy=(6*u2-6*u)*py+(3*u2-4*u+1)*m0y+(-6*u2+6*u)*end.y+(3*u2-2*u)*m1y;
      const double ddx=(12*u-6)*px+(6*u-4)*m0x+(-12*u+6)*end.x+(6*u-2)*m1x;
      const double ddy=(12*u-6)*py+(6*u-4)*m0y+(-12*u+6)*end.y+(6*u-2)*m1y;
      const double speed=std::hypot(dx,dy),curvature=(dx*ddy-dy*ddx)/std::max(1e-12,speed*speed*speed);
      if(dx*(end.x-px)+dy*(end.y-py)<=0||std::abs(curvature)*min_speed>wz_max)
        throw nav2_core::InvalidPath("Map correction connector requires infeasible forward curvature");
      auto sample=pose;sample.pose.position.x=x;sample.pose.position.y=y;sample.pose.position.z=0;
      const double yaw=std::atan2(dy,dx);sample.pose.orientation.x=sample.pose.orientation.y=0.;sample.pose.orientation.z=std::sin(yaw/2);sample.pose.orientation.w=std::cos(yaw/2);
      if(collisionAlongCommand(sample,geometry_msgs::msg::Twist(),0.)) throw nav2_core::NoValidControl("Map correction connector body footprint overlaps obstacle");
      sample.header=corrected.header;sample.pose.position.x=c*(x-tx)+s*(y-ty);sample.pose.position.y=-s*(x-tx)+c*(y-ty);
      sample.pose.orientation.z=std::sin((yaw-th)/2);sample.pose.orientation.w=std::cos((yaw-th)/2);corrected.poses.push_back(sample);
    }
    corrected.poses.insert(corrected.poses.end(),path.poses.begin()+j+1,path.poses.end());
    tracking_->setPlan(corrected);reference_->publish(corrected);
    map_tx_=tx;map_ty_=ty;map_th_=th;map_transform_initialized_=true;
    std::ostringstream detail;detail<<std::setprecision(12)<<"{\"lateral_correction_m\":"<<lateral<<",\"old_map_to_local\":["<<old_tx<<","<<old_ty<<","<<old_th<<"],\"new_map_to_local\":["<<tx<<","<<ty<<","<<th<<"],\"body_pose\":["<<px<<","<<py<<","<<heading<<"],\"tf_stamp_sec\":"<<tr.header.stamp.sec<<",\"tf_stamp_nanosec\":"<<tr.header.stamp.nanosec<<",\"join_index\":"<<j<<",\"connector_samples\":"<<n+1<<",\"path_frame\":\""<<path.header.frame_id<<"\",\"local_frame\":\""<<pose.header.frame_id<<"\"}";
    std_msgs::msg::String event;event.data=detail.str();corrections_->publish(event);RCLCPP_INFO(node->get_logger(),"Map correction connection: %s",event.data.c_str());return true;
  }
  geometry_msgs::msg::PoseStamped inFrame(geometry_msgs::msg::PoseStamped p,const std::string & frame) {
    if(p.header.frame_id.empty()) p.header.frame_id=full_path_.header.frame_id;
    if(p.header.frame_id==frame) return p;
    p.header.stamp=builtin_interfaces::msg::Time();
    try {return tf_->transform(p,frame,tf2::durationFromSec(.1));}
    catch(const tf2::TransformException & e) {throw nav2_core::ControllerTFError(e.what());}
  }
  bool collisionAlongCommand(const geometry_msgs::msg::PoseStamped & pose,const geometry_msgs::msg::Twist & cmd,double duration=-1.) {
    auto p=inFrame(pose,cm_->getGlobalFrameID());auto * map=cm_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    const auto & f=cm_->getRobotFootprint();
    double front=-1e9,rear=1e9,left=-1e9,right=1e9;
    for(const auto & v:f) {front=std::max(front,v.x);rear=std::min(rear,v.x);left=std::max(left,v.y);right=std::min(right,v.y);}
    const double cx=(front+rear)/2,cy=(left+right)/2,hx=(front-rear)/2,hy=(left-right)/2;
    double x=p.pose.position.x,y=p.pose.position.y,yaw=tf2::getYaw(p.pose.orientation);
    const double res=map->getResolution(),max_dt=std::min(.05,res/std::max(.1,std::abs(cmd.linear.x)+std::abs(cmd.angular.z)*std::hypot(hx,hy)));
    const double horizon=duration<0?projection_time_:duration;
    const int steps=std::max(1,int(std::ceil(horizon/max_dt)));
    const double dt=duration<0?max_dt:horizon/steps;
    for(int k=0;k<=steps;++k) {
      const double c=std::cos(yaw),s=std::sin(yaw),ac=std::abs(c),as=std::abs(s);
      const double bx=x+cx*c-cy*s,by=y+cx*s+cy*c;
      unsigned int mx0,my0,mx1,my1;
      if(!map->worldToMap(bx-hx*ac-hy*as,by-hx*as-hy*ac,mx0,my0)||
         !map->worldToMap(bx+hx*ac+hy*as,by+hx*as+hy*ac,mx1,my1)) return true;
      for(auto my=my0;my<=my1;++my) for(auto mx=mx0;mx<=mx1;++mx) {
        const auto cost=map->getCost(mx,my);if(cost!=nav2_costmap_2d::LETHAL_OBSTACLE&&cost!=nav2_costmap_2d::NO_INFORMATION) continue;
        double wx,wy;map->mapToWorld(mx,my,wx,wy);wx-=bx;wy-=by;
        const double cell=res*.5*(ac+as);
        if(std::abs(wx*c+wy*s)<=hx+cell && std::abs(-wx*s+wy*c)<=hy+cell) return true;
      }
      const double w=cmd.angular.z;
      if(std::abs(w)>1e-6) {x+=cmd.linear.x/w*(std::sin(yaw+w*dt)-s);y-=cmd.linear.x/w*(std::cos(yaw+w*dt)-c);}
      else {x+=cmd.linear.x*c*dt;y+=cmd.linear.x*s*dt;}
      yaw+=w*dt;
    }
    return false;
  }
  double localPathHeadingError(const geometry_msgs::msg::PoseStamped & pose,const nav_msgs::msg::Path & path) {
    if(path.poses.size()<2) return 0.;
    const std::string pframe=path.header.frame_id.empty()?full_path_.header.frame_id:path.header.frame_id;
    const auto p_in_path=inFrame(pose,pframe);
    const double px=p_in_path.pose.position.x,py=p_in_path.pose.position.y;
    const double yaw=tf2::getYaw(p_in_path.pose.orientation);
    size_t best=0;double best_d2=std::numeric_limits<double>::infinity();
    for(size_t i=0;i<path.poses.size();++i) {
      const auto & q=path.poses[i].pose.position;
      const double dx=q.x-px,dy=q.y-py,d2=dx*dx+dy*dy;
      if(d2<best_d2) {best_d2=d2;best=i;}
    }
    size_t target=best;double acc=0.;
    for(size_t i=best+1;i<path.poses.size();++i) {
      const auto & a=path.poses[i-1].pose.position;
      const auto & b=path.poses[i].pose.position;
      acc+=std::hypot(b.x-a.x,b.y-a.y);
      target=i;
      if(acc>=.8) break;
    }
    const auto & tp=path.poses[target].pose;
    const double dx=tp.position.x-px,dy=tp.position.y-py;
    if(std::hypot(dx,dy)<.15) return angle(tf2::getYaw(tp.orientation)-yaw);
    return angle(std::atan2(dy,dx)-yaw);
  }
  bool canRecedeForward(const geometry_msgs::msg::PoseStamped & pose,const geometry_msgs::msg::Twist & cmd) {
    if(cmd.linear.x<=.01) return false;
    auto p=inFrame(pose,cm_->getGlobalFrameID());auto * map=cm_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    const auto & f=cm_->getRobotFootprint();
    double front=-1e9,rear=1e9,left=-1e9,right=1e9;
    for(const auto & v:f) {front=std::max(front,v.x);rear=std::min(rear,v.x);left=std::max(left,v.y);right=std::min(right,v.y);}
    const double cx=(front+rear)/2,cy=(left+right)/2,hx=(front-rear)/2,hy=(left-right)/2;
    double x=p.pose.position.x,y=p.pose.position.y,yaw=tf2::getYaw(p.pose.orientation);
    const double res=map->getResolution(),dt=.05;
    // Only recede forward when encroachment is behind robot midpoint AND the forward
    // corridor (0 .. front + 0.85m, padded width + 0.05m) has ZERO inscribed/lethal obstacles.
    const int steps=30;
    const double c0=std::cos(yaw),s0=std::sin(yaw),ac0=std::abs(c0),as0=std::abs(s0);
    const double f_cx=(front+.85)/2,f_hx=(front+.85)/2,f_hy=hy+.05;
    const double fbx=x+f_cx*c0-cy*s0,fby=y+f_cx*s0+cy*c0;
    unsigned int mx0,my0,mx1,my1;
    if(!map->worldToMap(fbx-f_hx*ac0-f_hy*as0,fby-f_hx*as0-f_hy*ac0,mx0,my0)||
       !map->worldToMap(fbx+f_hx*ac0+f_hy*as0,fby+f_hx*as0+f_hy*ac0,mx1,my1)) return false;
    const double cell0=res*.5*(ac0+as0);
    for(auto my=my0;my<=my1;++my) for(auto mx=mx0;mx<=mx1;++mx) {
      const auto cost=map->getCost(mx,my);
      if(cost<nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) continue;
      double wx,wy;map->mapToWorld(mx,my,wx,wy);wx-=fbx;wy-=fby;
      if(std::abs(wx*c0+wy*s0)<=f_hx+cell0 && std::abs(-wx*s0+wy*c0)<=f_hy+cell0) return false;
    }
    // Confirm the current obstruction actually touches the rear half (x_local in [rear, 0]).
    bool rear_encroached=false;
    const double r_cx=rear/2,r_hx=std::abs(rear)/2;
    const double rbx=x+r_cx*c0-cy*s0,rby=y+r_cx*s0+cy*c0;
    if(map->worldToMap(rbx-r_hx*ac0-hy*as0,rby-r_hx*as0-hy*ac0,mx0,my0)&&
       map->worldToMap(rbx+r_hx*ac0+hy*as0,rby+r_hx*as0+hy*ac0,mx1,my1)) {
      for(auto my=my0;my<=my1&&!rear_encroached;++my) for(auto mx=mx0;mx<=mx1;++mx) {
        const auto cost=map->getCost(mx,my);
        if(cost<nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) continue;
        double wx,wy;map->mapToWorld(mx,my,wx,wy);wx-=rbx;wy-=rby;
        if(std::abs(wx*c0+wy*s0)<=r_hx+cell0 && std::abs(-wx*s0+wy*c0)<=hy+cell0) {rear_encroached=true;break;}
      }
    }
    if(!rear_encroached) return false;
    // 2) After advancing 0.30m forward along cmd, the ENTIRE footprint (front + rear) must be free.
    for(int k=1;k<=steps;++k) {
      x+=cmd.linear.x*std::cos(yaw)*dt;y+=cmd.linear.x*std::sin(yaw)*dt;yaw+=cmd.angular.z*dt;
    }
    const double c=std::cos(yaw),s=std::sin(yaw),ac=std::abs(c),as=std::abs(s);
    const double bx=x+cx*c-cy*s,by=y+cx*s+cy*c;
    if(!map->worldToMap(bx-hx*ac-hy*as,by-hx*as-hy*ac,mx0,my0)||
       !map->worldToMap(bx+hx*ac+hy*as,by+hx*as+hy*ac,mx1,my1)) return false;
    const double cell=res*.5*(ac+as);
    for(auto my=my0;my<=my1;++my) for(auto mx=mx0;mx<=mx1;++mx) {
      const auto cost=map->getCost(mx,my);
      if(cost<nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) continue;
      double wx,wy;map->mapToWorld(mx,my,wx,wy);wx-=bx;wy-=by;
      if(std::abs(wx*c+wy*s)<=hx+cell && std::abs(-wx*s+wy*c)<=hy+cell) return false;
    }
    return true;
  }
  void publish(const std::string & mode,double distance,double heading,const geometry_msgs::msg::Twist & cmd) {
    std::ostringstream o;o<<std::setprecision(7)<<"{\"mode\":\""<<mode<<"\",\"controller\":\""<<tracking_plugin_
      <<"\",\"stage\":"<<stage_<<",\"stage_count\":"<<stages_.size()<<",\"path_start_index\":"<<stages_[stage_].first
      <<",\"path_end_index\":"<<stages_[stage_].last<<",\"distance_to_stage_end\":"<<distance
      <<",\"heading_error\":"<<heading<<",\"vx\":"<<cmd.linear.x<<",\"vy\":"<<cmd.linear.y<<",\"wz\":"<<cmd.angular.z<<"}";
    std_msgs::msg::String msg;msg.data=o.str();diagnostics_->publish(msg);
  }
  bool rejection_notified_ = false;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Header>::SharedPtr rejected_path_;
  std::mutex command_mutex_;
  rclcpp_lifecycle::LifecycleNode::WeakPtr parent_;
  std::string name_,tracking_plugin_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> cm_;
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::Controller>> loader_;
  nav2_core::Controller::Ptr tracking_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr diagnostics_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr reference_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr corrections_;
  bool handoff_pending_=false;
  bool map_transform_initialized_=false;double map_tx_=0,map_ty_=0,map_th_=0;
  nav_msgs::msg::Path full_path_;std::vector<Stage> stages_;size_t stage_=0;
  SegmentGoalChecker segment_checker_;
  double xy_tolerance_=.07,yaw_tolerance_=.04,stop_velocity_=.04,pivot_gain_=1.5,projection_time_=1.;
  double external_limit_=0;bool external_percentage_=false;
  bool rotation_initialized_=false,pivot_started_=false;double rotation_remaining_=0,rotation_previous_yaw_=0,rotation_previous_end_yaw_=0;
};
}
PLUGINLIB_EXPORT_CLASS(outdoor_navigation::ForwardSegmentController,nav2_core::Controller)

