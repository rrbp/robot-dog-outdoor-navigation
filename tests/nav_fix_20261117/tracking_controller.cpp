#include <fstream>
#include <iomanip>
#include <iostream>
#include <xtensor/xrandom.hpp>
#include "nav2_core/controller.hpp"
#include "nav2_controller/plugins/simple_goal_checker.hpp"
#include "pluginlib/class_loader.hpp"
#include "tf2_ros/buffer.h"
int main(int argc,char ** argv) {
 rclcpp::init(argc,argv);xt::random::seed(11);
 {
 auto node=std::make_shared<rclcpp_lifecycle::LifecycleNode>("nov13_mppi");
 auto cm=std::make_shared<nav2_costmap_2d::Costmap2DROS>("audit_costmap");cm->configure();
 auto tf=std::make_shared<tf2_ros::Buffer>(node->get_clock());tf->setUsingDedicatedThread(true);
 pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core","nav2_core::Controller");
 auto ctl=loader.createSharedInstance(std::getenv("TRACK_PLUGIN")?std::getenv("TRACK_PLUGIN"):"outdoor_navigation::ForwardSegmentController");
 ctl->configure(node,"FollowPath",tf,cm);ctl->activate();
 nav2_controller::SimpleGoalChecker checker;checker.initialize(node,"goal_checker",cm);
 std::string file,previous;double t,x,y,yaw,vx,vy,wz,res,ox,oy;unsigned nx,ny,n;bool hasplan=false;
 std::cout<<std::setprecision(12);
 while(std::cin>>t>>x>>y>>yaw>>vx>>vy>>wz>>nx>>ny>>res>>ox>>oy>>file>>n) {
  auto grid=cm->getCostmap();if(file!=previous) {grid->resizeMap(nx,ny,res,ox,oy);std::ifstream f(file,std::ios::binary);if(!f.read(reinterpret_cast<char *>(grid->getCharMap()),nx*ny))return 3;previous=file;}
  geometry_msgs::msg::PoseStamped body;body.header.frame_id="nav_odom";body.header.stamp=rclcpp::Time(int64_t((1000+t)*1e9));
  body.pose.position.x=x;body.pose.position.y=y;body.pose.orientation.z=sin(yaw/2);body.pose.orientation.w=cos(yaw/2);
  geometry_msgs::msg::TransformStamped tr;tr.header=body.header;tr.child_frame_id="nav_base";
  tr.transform.translation.x=x;tr.transform.translation.y=y;tr.transform.rotation=body.pose.orientation;tf->setTransform(tr,"test",false);
  nav_msgs::msg::Path path;path.header=body.header;
  if(std::getenv("TRACK_MAP_SHIFT")) {
   geometry_msgs::msg::TransformStamped mt;mt.header=body.header;mt.child_frame_id="map";
   double shift=t>5?.17453292519943295:0.;mt.transform.rotation.z=sin(shift/2);mt.transform.rotation.w=cos(shift/2);tf->setTransform(mt,"test",false);
   path.header.frame_id="map";
  }
  for(unsigned i=0;i<n;++i){geometry_msgs::msg::PoseStamped p;p.header=path.header;double h;std::cin>>p.pose.position.x>>p.pose.position.y>>h;p.pose.orientation.z=sin(h/2);p.pose.orientation.w=cos(h/2);path.poses.push_back(p);}
  double gx,gy;std::cin>>gx>>gy;
  if(n) {ctl->setPlan(path);hasplan=true;}
  if(!hasplan)return 4;
  geometry_msgs::msg::Twist twist;twist.linear.x=vx;twist.linear.y=vy;twist.angular.z=wz;
  try {auto v=ctl->computeVelocityCommands(body,twist,&checker).twist;std::cout<<"OUTPUT "<<t<<" "<<v.linear.x<<" "<<v.linear.y<<" "<<v.angular.z<<std::endl;}
  catch(const std::exception &e){std::cout<<"ERROR "<<t<<" "<<e.what()<<std::endl;}
 }
 ctl->deactivate();ctl->cleanup();cm->cleanup();
 }
 rclcpp::shutdown();
}
