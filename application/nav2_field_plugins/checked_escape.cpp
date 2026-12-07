#include "escape_observation.hpp"
#include <deque>
#include <mutex>
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

#include <array>
#include <chrono>
#include <limits>
#include <optional>
#include "nav2_behaviors/timed_behavior.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace outdoor_navigation {
using Action = nav2_msgs::action::DriveOnHeading;
using Grid = nav2_msgs::srv::GetCostmap;
using Params = rcl_interfaces::srv::GetParameters;
using Status = nav2_behaviors::Status;
using Result = nav2_behaviors::ResultStatus;
using namespace std::chrono_literals;

class CheckedEscape : public nav2_behaviors::TimedBehavior<Action> {
  struct View {
    std::shared_ptr<Grid::Response> response;
    escape::Pose pose;
    escape::Result check(escape::Rect pad,double padding,double d) const {
      const auto & g=response->map; const auto & m=g.metadata;
      return escape::corridor({int(m.size_x),int(m.size_y),m.resolution,m.origin.position.x,
        m.origin.position.y,g.data.data()},pose,pad,padding,d);
    }
  };
  void onConfigure() override {
    auto node=node_.lock();
    group_=node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    executor_.add_callback_group(group_,node->get_node_base_interface());
    for (size_t i=0;i<2;++i) {
      maps_[i]=node->create_client<Grid>((i?"global_costmap":"local_costmap")+std::string("/get_costmap"),
        rclcpp::ServicesQoS(),group_);
    }
    dims_=node->create_client<Params>("local_costmap/local_costmap/get_parameters",rclcpp::ServicesQoS(),group_);
    // Live observations must include the seconds before a blockage. The behavior
    // thread only projects stored scans while an escape is actually requested.
    odom_sub_=node->create_subscription<nav_msgs::msg::Odometry>("/navigation/odom",rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m){std::lock_guard<std::mutex> l(mutex_);
        remember(trail_,m,15.0);});
    lidar_sub_=node->create_subscription<Cloud>("/sensors/lidar/points",rclcpp::SensorDataQoS().keep_last(1),
      [this](Cloud::ConstSharedPtr m){std::lock_guard<std::mutex> l(mutex_);remember(scans_,m);});
  }
  void onCleanup() override {
    executor_.remove_callback_group(group_);
    maps_={};dims_.reset();odom_sub_.reset();lidar_sub_.reset();group_.reset();
    std::lock_guard<std::mutex> l(mutex_);trail_.clear();scans_.clear();
  }
  nav2_core::CostmapInfoType getResourceInfo() override {return nav2_core::CostmapInfoType::NONE;}

  bool dimensions(){
    if (!dims_->service_is_ready()) return false;
    auto req=std::make_shared<Params::Request>(); req->names={"footprint","footprint_padding"};
    auto f=dims_->async_send_request(req);
    if(executor_.spin_until_future_complete(f,150ms)!=rclcpp::FutureReturnCode::SUCCESS){
      dims_->remove_pending_request(f);return false;
    }
    auto values=f.get()->values;
    std::vector<geometry_msgs::msg::Point> points;
    if(values.size()!=2 || values[1].type!=rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE ||
      !nav2_costmap_2d::makeFootprintFromString(values[0].string_value,points) || points.size()!=4)return false;
    double minx=points[0].x,maxx=minx,miny=points[0].y,maxy=miny;
    for(auto &p:points){
      minx=std::min(minx,p.x);maxx=std::max(maxx,p.x);miny=std::min(miny,p.y);maxy=std::max(maxy,p.y);
    }
    if(minx>=0||maxx<=0||miny>=0||maxy<=0)return false;
    for(auto &p:points){
      if((p.x!=minx&&p.x!=maxx)||(p.y!=miny&&p.y!=maxy))return false;
    }
    padding_=values[1].double_value;
    if(!std::isfinite(padding_) || padding_<0)return false;
    pad_={minx-padding_,maxx+padding_,miny-padding_,maxy+padding_};
    length_=maxx-minx;
    return true;
  }

  bool snapshot(std::array<View,2> &views){
    // Fetch consistent full snapshots from the servers, including rolling origins
    // and intervening incremental updates. Requests run concurrently.
    if(!maps_[0]->service_is_ready() || !maps_[1]->service_is_ready())return false;
    auto deadline=std::chrono::steady_clock::now()+500ms;
    auto req=std::make_shared<Grid::Request>();
    auto futures=std::array{maps_[0]->async_send_request(req),maps_[1]->async_send_request(req)};
    for(size_t i=0;i<2;++i){
      bool ok=executor_.spin_until_future_complete(futures[i],
        std::max(std::chrono::steady_clock::duration::zero(), deadline-std::chrono::steady_clock::now()))
        ==rclcpp::FutureReturnCode::SUCCESS;
      if(!ok){for(size_t k=i;k<2;++k)maps_[k]->remove_pending_request(futures[k]);return false;}
      views[i].response=futures[i].get();
    }
    for(auto &v:views){
      auto &g=v.response->map;auto &m=g.metadata;
      if(m.resolution<=0||m.size_x==0||g.data.size()!=size_t(m.size_x)*m.size_y||
        std::abs(tf2::getYaw(m.origin.orientation))>1e-5)return false;
      geometry_msgs::msg::PoseStamped pose;
      const double age=(clock_->now()-rclcpp::Time(g.header.stamp)).seconds();
      if(age<0||age>1.5 || !nav2_util::getCurrentPose(pose,*tf_,g.header.frame_id,
          robot_base_frame_,transform_tolerance_))return false;
      v.pose={pose.pose.position.x,pose.pose.position.y,tf2::getYaw(pose.pose.orientation)};
    }
    return true;
  }
  using Cloud=sensor_msgs::msg::PointCloud2;
  template<class T> static void remember(std::deque<T> &q,T m,double horizon=1.5){
    const rclcpp::Time now(m->header.stamp);
    if(!q.empty()&& now<rclcpp::Time(q.back()->header.stamp))q.clear();
    q.push_back(m);
    while(!q.empty() && (now-rclcpp::Time(q.front()->header.stamp)).seconds()>horizon)q.pop_front();
  }
  double observed(const View &local,double limit){
    std::deque<Cloud::ConstSharedPtr> scans;
    std::vector<escape::Pose> trail;
    const auto now=clock_->now();
    {std::lock_guard<std::mutex> lock(mutex_);scans=scans_;
      for(auto &m:trail_){
        const auto age=(now-rclcpp::Time(m->header.stamp)).seconds();
        if(m->header.frame_id!=local_frame_ || age<0 || age>15.)continue;
        auto &p=m->pose.pose;trail.push_back({p.position.x,p.position.y,tf2::getYaw(p.orientation)});
      }
    }
    while(!rays_.empty()&&(now-rays_.front().first).seconds()>1.)rays_.pop_front();
    std::vector<escape::Ray> rays;
    for(auto &m:scans){
      const rclcpp::Time t(m->header.stamp);
      if((now-t).seconds()<0 || (now-t).seconds()>1. || (!rays_.empty()&&t<=rays_.back().first))continue;
      geometry_msgs::msg::Transform transform;
      try{transform=tf_->lookupTransform(local_frame_,m->header.frame_id,t).transform;}
      catch(const tf2::TransformException &){continue;}
      tf2::Quaternion quat;tf2::fromMsg(transform.rotation,quat);
      tf2::Matrix3x3 rotation(quat);
      // Compress to one genuine longest downward or level beam per degree.
      std::array<double,360> length{};std::array<escape::Ray,360> bins{};
      sensor_msgs::PointCloud2ConstIterator<float> x(*m,"x"),y(*m,"y"),z(*m,"z");
      for(;x!=x.end();++x,++y,++z){
        const auto v=rotation*tf2::Vector3(*x,*y,*z);
        if(!std::isfinite(v.x())||!std::isfinite(v.y())||!std::isfinite(v.z())||v.z()>.00001)continue;
        const auto k=std::clamp(int((std::atan2(v.y(),v.x())+M_PI)*180./M_PI),0,359);
        const double squared=v.x()*v.x()+v.y()*v.y();
        if(squared>length[k]){length[k]=squared;bins[k]={transform.translation.x,transform.translation.y,v.x(),v.y()};}
      }
      std::vector<escape::Ray> scan;
      for(size_t k=0;k<length.size();++k)if(length[k]>0)scan.push_back(bins[k]);
      rays_.emplace_back(t,std::move(scan));
    }
    for(const auto &bundle:rays_)rays.insert(rays.end(),bundle.second.begin(),bundle.second.end());
    escape::Rect body{pad_.rear+padding_,pad_.front-padding_,pad_.right+padding_,pad_.left-padding_};
    return escape::rearObserved(rays,trail,local.pose,body,local.response->map.metadata.resolution,limit);
  }
  std::optional<double> choose(const std::array<View,2>& views){
    // Where only the padding touches a current obstacle, choose the shortest
    // straight exit. If the starting footprint is clear, only back out.
    // Prefer forward escape (full forward visibility) when padding is touched;
    // keep a 0.10 m rear observation margin when backing out so short recoveries
    // do not immediately abort on rear sensor blind spots.
    double best=0;
    const double safe_rear=std::max(0.,rear_observed_-0.05);
    for(const double sign:{1.,-1.}){
      const double limit=sign<0?safe_rear:length_;
      for(double distance=.05;distance<=limit+.0001;distance+=.05){
        auto a=views[0].check(pad_,padding_,sign*distance);
        auto b=views[1].check(pad_,padding_,sign*distance);
        if(!a.clear || !b.clear)continue;
        if(!a.padding_contact && !b.padding_contact){
          // Back out up to 0.35 m so the robot clears the front obstacle enough to pivot cleanly.
          if(sign<0 && distance<=.3501)best=-distance;
        }else{
          if(best==0 || distance<std::abs(best)-1e-6)best=sign*distance;
          break;
        }
      }
    }
    return best?std::optional<double>(best):std::nullopt;
  }
  Result onRun(const std::shared_ptr<const Action::Goal> cmd) override {
    selected_.reset();rays_.clear();
    max_reverse_=cmd->target.x;speed_=cmd->speed;
    if(!std::isfinite(max_reverse_) || max_reverse_<=0 || max_reverse_>.50001 ||
      !std::isfinite(speed_)||speed_<=0 || speed_>.10001 || !dimensions())
      return {Status::FAILED,Action::Result::INVALID_INPUT};
    deadline_=clock_->now()+rclcpp::Duration(cmd->time_allowance);
    return {Status::SUCCEEDED,0};
  }
  Result end(Status s,uint16_t code){stopRobot();return {s,code};}
  Result onCycleUpdate() override {
    if(clock_->now()>=deadline_)return end(Status::FAILED,Action::Result::TIMEOUT);
    executor_.spin_some();
    nav_msgs::msg::Odometry::ConstSharedPtr odom_;
    {std::lock_guard<std::mutex> lock(mutex_);if(!trail_.empty())odom_=trail_.back();}
    if(!odom_ || std::abs((clock_->now()-rclcpp::Time(odom_->header.stamp)).seconds())>.5){
      stopRobot();return {Status::RUNNING,0};
    }
    auto &v=odom_->twist.twist;
    if(!selected_ && (std::hypot(v.linear.x,v.linear.y)>.05 || std::abs(v.angular.z)>.10)){
      stopRobot();return {Status::RUNNING,0};
    }
    std::array<View,2> views;
    if(!snapshot(views))return end(Status::FAILED,Action::Result::TF_ERROR);
    if(!selected_){
      rear_observed_=observed(views[0],max_reverse_);
      selected_=choose(views);
      if(!selected_){
        RCLCPP_WARN(logger_,"Checked escape found no valid corridor (rear_observed=%.2f m, max_reverse=%.2f m)",rear_observed_,max_reverse_);
        return end(Status::FAILED,Action::Result::COLLISION_AHEAD);
      }
      start_=views[0].pose;
      RCLCPP_INFO(logger_,"Checked escape selected %.2f m at %.2f m/s",*selected_,speed_);
    }
    const auto &p=views[0].pose;
    const double direction=std::copysign(1.,*selected_);
    const double travel=direction*((p.x-start_.x)*std::cos(start_.yaw)+(p.y-start_.y)*std::sin(start_.yaw));
    const double left=std::abs(*selected_)-travel;
    if(left<=.005)return end(Status::SUCCEEDED,0);
    const double speed=std::max(speed_,std::abs(v.linear.x));
    const double brake=speed/cycle_frequency_+speed*speed/(2*.5);
    if(direction<0 && observed(views[0],brake)+.0001<brake){
      RCLCPP_INFO(logger_,"Stopping short recovery: rear braking envelope is no longer observed");
      return end(Status::FAILED,Action::Result::COLLISION_AHEAD);
    }
    for(const auto &view:views){
      // The entire remaining trip must stay free on both maps. Only the part
      // we will enter before stopping needs renewed direct observation.
      if(!view.check(pad_,padding_,direction*std::max(left,brake)).clear)
        return end(Status::FAILED,Action::Result::COLLISION_AHEAD);
    }
    if(action_server_->is_cancel_requested() || action_server_->is_preempt_requested()){
      stopRobot();return {Status::RUNNING,0};
    }
    auto cmd=std::make_unique<geometry_msgs::msg::TwistStamped>();
    cmd->header.stamp=clock_->now();cmd->header.frame_id=robot_base_frame_;
    cmd->twist.linear.x=direction*std::min(speed_,left*cycle_frequency_);
    vel_pub_->publish(std::move(cmd));
    auto feedback=std::make_shared<Action::Feedback>();feedback->distance_traveled=std::max(0.,travel);
    action_server_->publish_feedback(feedback);return {Status::RUNNING,0};
  }
  std::array<rclcpp::Client<Grid>::SharedPtr,2> maps_;
  rclcpp::Client<Params>::SharedPtr dims_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  std::mutex mutex_;
  std::deque<nav_msgs::msg::Odometry::ConstSharedPtr> trail_;
  rclcpp::Subscription<Cloud>::SharedPtr lidar_sub_;
  std::deque<Cloud::ConstSharedPtr> scans_;
  std::deque<std::pair<rclcpp::Time,std::vector<escape::Ray>>> rays_;
  double rear_observed_=0;
  std::optional<double> selected_;
  rclcpp::Time deadline_;
  escape::Pose start_{};
  escape::Rect pad_{};
  double padding_=0,length_=0,max_reverse_=0,speed_=0;
};
}
PLUGINLIB_EXPORT_CLASS(outdoor_navigation::CheckedEscape,nav2_core::Behavior)
