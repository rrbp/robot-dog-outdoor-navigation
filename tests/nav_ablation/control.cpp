
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <xtensor/xrandom.hpp>
#include "nav2_mppi_controller/optimizer.hpp"
#include "nav2_controller/plugins/simple_goal_checker.hpp"

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  xt::random::seed(std::stoul(std::getenv("ABLATION_SEED") ? std::getenv("ABLATION_SEED") : "11"));
  {
    auto node=std::make_shared<rclcpp_lifecycle::LifecycleNode>("nov13_mppi");
    auto cm=std::make_shared<nav2_costmap_2d::Costmap2DROS>("audit_costmap");
    cm->configure();
    auto grid=cm->getCostmap();
    mppi::ParametersHandler params(node);
    mppi::Optimizer optimizer;
    optimizer.initialize(node,"FollowPath",cm,&params);
    auto checker=std::make_shared<nav2_controller::SimpleGoalChecker>();
    checker->initialize(node,"goal_checker",cm);
    std::string file, previous;
    double t,x,y,yaw,vx,vy,wz,res,ox,oy;
    unsigned nx,ny,n;
    geometry_msgs::msg::Pose goal;
    std::cout<<std::setprecision(12);
    while(std::cin >> t >> x >> y >> yaw >> vx >> vy >> wz >> nx >> ny >> res >> ox >> oy >> file >> n) {
      if(file!=previous) {
        grid->resizeMap(nx,ny,res,ox,oy);
        std::ifstream stream(file,std::ios::binary);
        if(!stream.read(reinterpret_cast<char *>(grid->getCharMap()),nx*ny)) return 3;
        previous=file;
      }
      geometry_msgs::msg::PoseStamped body;
      body.header.frame_id="odom";
      body.header.stamp=rclcpp::Time(int64_t((1000+t)*1e9));
      body.pose.position.x=x;body.pose.position.y=y;
      body.pose.orientation.z=sin(yaw/2);body.pose.orientation.w=cos(yaw/2);
      geometry_msgs::msg::Twist twist;
      twist.linear.x=vx;twist.linear.y=vy;twist.angular.z=wz;
      nav_msgs::msg::Path path;path.header=body.header;
      for(unsigned i=0;i<n;++i) {
        geometry_msgs::msg::PoseStamped p;p.header=body.header;
        double h;
        std::cin>>p.pose.position.x>>p.pose.position.y>>h;
        p.pose.orientation.z=sin(h/2);p.pose.orientation.w=cos(h/2);
        path.poses.push_back(p);
      }
      std::cin>>goal.position.x>>goal.position.y;
      goal.orientation.w=1;
      try {
        if (std::getenv("AUDIT_RESET_EACH")) optimizer.reset();
        auto v=optimizer.evalControl(body,twist,path,goal,checker.get()).twist;
        std::cout<<"OUTPUT "<<t<<" "<<v.linear.x<<" "<<v.linear.y<<" "<<v.angular.z<<std::endl;
      } catch(const std::exception &e) {
        std::cout<<"ERROR "<<t<<" "<<e.what()<<std::endl;
      }
    }
    cm->cleanup();
  }
  rclcpp::shutdown();
}
