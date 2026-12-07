#include <fstream>
#include <iomanip>
#include <iostream>
#include "nav2_controller/plugins/simple_goal_checker.hpp"
#include "tf2_ros/buffer.h"
#include CONTROLLER_SOURCE
int main(int argc,char ** argv) {
 rclcpp::init(argc,argv);
 {
 auto node=std::make_shared<rclcpp_lifecycle::LifecycleNode>("native_nav17");
 std::ofstream references;
 if(std::getenv("REFERENCE_AUDIT"))references.open(std::getenv("REFERENCE_AUDIT"));
 auto reference_sub=node->create_subscription<nav_msgs::msg::Path>("/navigation/controller_reference",rclcpp::QoS(1).transient_local(),[&](const nav_msgs::msg::Path::SharedPtr m){
  if(!references)return;references<<std::setprecision(12)<<"{\"topic\":\"/navigation/controller_reference\",\"frame\":\""<<m->header.frame_id<<"\",\"points\":[";
  for(size_t i=0;i<m->poses.size();++i){const auto & p=m->poses[i].pose;if(i)references<<",";references<<"["<<p.position.x<<","<<p.position.y<<","<<tf2::getYaw(p.orientation)<<"]";}references<<"]}"<<std::endl;
 });
 auto correction_sub=node->create_subscription<std_msgs::msg::String>("/navigation/map_correction",10,[&](const std_msgs::msg::String::SharedPtr m){if(references)references<<"{\"topic\":\"/navigation/map_correction\",\"data\":"<<m->data<<"}"<<std::endl;});
 auto cm=std::make_shared<nav2_costmap_2d::Costmap2DROS>("audit_costmap");cm->configure();
 auto tf=std::make_shared<tf2_ros::Buffer>(node->get_clock());tf->setUsingDedicatedThread(true);
 auto ctl=std::make_shared<outdoor_navigation::ForwardSegmentController>();ctl->configure(node,"FollowPath",tf,cm);ctl->activate();
 nav2_controller::SimpleGoalChecker checker;checker.initialize(node,"goal_checker",cm);
 std::string file,previous;double t,x,y,yaw,vx,vy,wz,res,ox,oy,mx,my,mth;unsigned nx,ny,n;bool hasplan=false;
 geometry_msgs::msg::PoseStamped goal;
 std::cout<<std::setprecision(12);
 while(std::cin>>t>>x>>y>>yaw>>vx>>vy>>wz>>nx>>ny>>res>>ox>>oy>>file>>n>>mx>>my>>mth) {
  auto grid=cm->getCostmap();if(file!=previous) {grid->resizeMap(nx,ny,res,ox,oy);std::ifstream f(file,std::ios::binary);if(!f.read(reinterpret_cast<char *>(grid->getCharMap()),nx*ny))return 3;previous=file;}
  geometry_msgs::msg::PoseStamped body;body.header.frame_id="nav_odom";body.header.stamp=rclcpp::Time(int64_t((1000+t)*1e9));
  body.pose.position.x=x;body.pose.position.y=y;body.pose.orientation.z=sin(yaw/2);body.pose.orientation.w=cos(yaw/2);
  geometry_msgs::msg::TransformStamped tr;tr.header=body.header;tr.child_frame_id="nav_base";
  tr.transform.translation.x=x;tr.transform.translation.y=y;tr.transform.rotation=body.pose.orientation;tf->setTransform(tr,"test",false);
  geometry_msgs::msg::TransformStamped mt;mt.header=body.header;mt.child_frame_id="map";
  mt.transform.translation.x=mx;mt.transform.translation.y=my;mt.transform.rotation.z=sin(mth/2);mt.transform.rotation.w=cos(mth/2);tf->setTransform(mt,"test",false);
  nav_msgs::msg::Path path;path.header=body.header;path.header.frame_id="map";
  for(unsigned i=0;i<n;++i){geometry_msgs::msg::PoseStamped p;p.header=path.header;double h;std::cin>>p.pose.position.x>>p.pose.position.y>>h;p.pose.orientation.z=sin(h/2);p.pose.orientation.w=cos(h/2);path.poses.push_back(p);}
  if(n) {ctl->setPlan(path);hasplan=true;goal=path.poses.back();checker.reset();}
  if(!hasplan)return 4;
  geometry_msgs::msg::Twist twist;twist.linear.x=vx;twist.linear.y=vy;twist.angular.z=wz;
  try {
   auto g=goal;g.header.stamp=builtin_interfaces::msg::Time();g=tf->transform(g,"nav_odom",tf2::durationFromSec(.1));
   if(checker.isGoalReached(body.pose,g.pose,twist)) {std::cout<<"DONE "<<t<<std::endl;continue;}
   auto v=ctl->computeVelocityCommands(body,twist,&checker).twist;std::cout<<"OUTPUT "<<t<<" "<<v.linear.x<<" "<<v.linear.y<<" "<<v.angular.z<<std::endl;
  } catch(const std::exception &e){std::cout<<"ERROR "<<t<<" "<<e.what()<<std::endl;}
  rclcpp::spin_some(node->get_node_base_interface());
 }
 rclcpp::spin_some(node->get_node_base_interface());references.flush();
 ctl->deactivate();ctl->cleanup();cm->cleanup();
 }
 rclcpp::shutdown();
}
