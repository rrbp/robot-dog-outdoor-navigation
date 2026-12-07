#include <fstream>
#include <iostream>
#include <iomanip>
#include "nav2_smac_planner/smac_planner_lattice.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "tf2/utils.h"

int main(int argc,char **argv){
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp_lifecycle::LifecycleNode>("revision_planner");
  auto cm=std::make_shared<nav2_costmap_2d::Costmap2DROS>("audit_costmap");
  cm->configure();
  unsigned nx,ny;double res,ox,oy;std::string file;
  std::cin>>nx>>ny>>res>>ox>>oy>>file;
  auto grid=cm->getCostmap();grid->resizeMap(nx,ny,res,ox,oy);
  std::ifstream in(file,std::ios::binary);
  if(!in.read(reinterpret_cast<char*>(grid->getCharMap()),nx*ny))return 2;
  for(auto &layer:*cm->getLayeredCostmap()->getPlugins()){
    double minx=ox,miny=oy,maxx=ox+nx*res,maxy=oy+ny*res;
    layer->updateBounds(0,0,0,&minx,&miny,&maxx,&maxy);
    layer->updateCosts(*grid,0,0,nx,ny);
  }
  nav2_smac_planner::SmacPlannerLattice planner;
  planner.configure(node,"GridBased",cm->getTfBuffer(),cm);planner.activate();
  geometry_msgs::msg::PoseStamped start,goal;start.header.frame_id=goal.header.frame_id="map";
  double sy,gy;std::cin>>start.pose.position.x>>start.pose.position.y>>sy>>goal.pose.position.x>>goal.pose.position.y>>gy;
  start.pose.orientation.z=sin(sy/2);start.pose.orientation.w=cos(sy/2);
  goal.pose.orientation.z=sin(gy/2);goal.pose.orientation.w=cos(gy/2);
  try{
    auto path=planner.createPlan(start,goal,[]{return false;});
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D*> check(grid);
    unsigned collisions=0;
    std::cout<<std::setprecision(12);
    for(auto &p:path.poses){
      const double yaw=tf2::getYaw(p.pose.orientation);
      const auto cost=check.footprintCostAtPose(p.pose.position.x,p.pose.position.y,yaw,cm->getRobotFootprint());
      if(cost>=254)++collisions;
      std::cout<<"POSE "<<p.pose.position.x<<" "<<p.pose.position.y<<" "<<yaw<<" "<<cost<<"\n";
    }
    std::cout<<"RESULT "<<path.poses.size()<<" "<<collisions<<std::endl;
  }catch(const std::exception &e){std::cout<<"FAILED "<<e.what()<<std::endl;}
  planner.deactivate();planner.cleanup();cm->cleanup();rclcpp::shutdown();
}
