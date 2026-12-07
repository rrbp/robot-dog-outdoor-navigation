#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include "nav2_smac_planner/smac_planner_lattice.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "tf2/utils.h"

int main(int argc, char ** argv) {
  if (!std::getenv("ROS_DOMAIN_ID") || std::string(std::getenv("ROS_DOMAIN_ID")) != "196") return 91;
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("nav17_planner");
  auto cm = std::make_shared<nav2_costmap_2d::Costmap2DROS>("planner_audit_costmap");
  cm->configure();
  unsigned nx, ny; double res, ox, oy; std::string input, output;
  std::cin >> nx >> ny >> res >> ox >> oy >> input >> output;
  cm->getLayeredCostmap()->resizeMap(nx, ny, res, ox, oy, true);
  auto grid = cm->getCostmap();
  std::ifstream file(input, std::ios::binary);
  if (!file.read(reinterpret_cast<char *>(grid->getCharMap()), nx * ny)) return 2;
  for (auto & layer : *cm->getLayeredCostmap()->getPlugins()) {
    double minx = ox, miny = oy, maxx = ox + nx * res, maxy = oy + ny * res;
    layer->updateBounds(0, 0, 0, &minx, &miny, &maxx, &maxy);
    layer->updateCosts(*grid, 0, 0, nx, ny);
  }
  std::ofstream(output + ".costmap", std::ios::binary).write(reinterpret_cast<char *>(grid->getCharMap()), nx * ny);
  nav2_smac_planner::SmacPlannerLattice planner;
  planner.configure(node, "GridBased", cm->getTfBuffer(), cm);
  planner.activate();
  geometry_msgs::msg::PoseStamped start, goal;
  start.header.frame_id = goal.header.frame_id = "map";
  double sy, gy;
  std::cin >> start.pose.position.x >> start.pose.position.y >> sy >> goal.pose.position.x >> goal.pose.position.y >> gy;
  start.pose.orientation.z = std::sin(sy / 2); start.pose.orientation.w = std::cos(sy / 2);
  goal.pose.orientation.z = std::sin(gy / 2); goal.pose.orientation.w = std::cos(gy / 2);
  const auto begin = std::chrono::steady_clock::now();
  try {
    auto path = planner.createPlan(start, goal, [] {return false;});
    const double ms = std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> check(grid);
    std::ofstream poses(output + ".path"); poses << std::setprecision(14);
    unsigned collisions = 0;
    unsigned dense_collisions = 0, tangent_collisions = 0; double max_step = 0;
    geometry_msgs::msg::PoseStamped previous; bool have_previous = false;
    for (auto & p : path.poses) {
      double yaw = tf2::getYaw(p.pose.orientation);
      double cost = check.footprintCostAtPose(p.pose.position.x, p.pose.position.y, yaw, cm->getRobotFootprint());
      if (cost >= 254) ++collisions;
      poses << p.pose.position.x << " " << p.pose.position.y << " " << yaw << " " << cost << "\n";
      if (have_previous) {
        double dx=p.pose.position.x-previous.pose.position.x, dy=p.pose.position.y-previous.pose.position.y;
        double distance=std::hypot(dx,dy), ya=tf2::getYaw(previous.pose.orientation), da=std::remainder(yaw-ya,2*M_PI);
        max_step=std::max(max_step,distance);
        int n=std::max(1,static_cast<int>(std::ceil(std::max(distance/.025,std::abs(da)/.02))));
        for(int j=0;j<=n;++j) {
          double u=double(j)/n, x=previous.pose.position.x+u*dx, y=previous.pose.position.y+u*dy;
          if(check.footprintCostAtPose(x,y,ya+u*da,cm->getRobotFootprint())>=254) ++dense_collisions;
          if(distance>1e-6 && check.footprintCostAtPose(x,y,std::atan2(dy,dx),cm->getRobotFootprint())>=254) ++tangent_collisions;
        }
      }
      previous=p;have_previous=true;
    }
    std::cout << "CHECK " << dense_collisions << " " << tangent_collisions << " " << max_step << std::endl;
    std::cout << "RESULT " << path.poses.size() << " " << collisions << " " << ms << std::endl;
  } catch (const std::exception & e) {
    std::cout << "FAILED " << e.what() << std::endl;
  }
  planner.deactivate(); planner.cleanup(); cm->cleanup(); rclcpp::shutdown();
}
