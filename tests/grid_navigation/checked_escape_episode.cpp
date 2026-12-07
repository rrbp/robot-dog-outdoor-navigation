#include "obstacle_recovery.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include <atomic>
#include <iostream>
#include <thread>

using namespace std::chrono_literals;
int main(int argc,char**argv){
  if(!std::getenv("ROS_DOMAIN_ID") || std::string(std::getenv("ROS_DOMAIN_ID"))!="217")return 2;
  rclcpp::init(argc,argv);
  auto n=std::make_shared<rclcpp::Node>("escape_bt_test");
  auto data=std::make_shared<rclcpp::Node>("escape_bt_test_maps");
  auto tf=std::make_shared<tf2_ros::Buffer>(n->get_clock());
  geometry_msgs::msg::TransformStamped T;T.header.frame_id="map";T.child_frame_id="nav_base";T.transform.rotation.w=1.;
  tf->setTransform(T,"test",true);
  std::atomic<int> row=16;
  auto serve=[&](std::shared_ptr<nav2_msgs::srv::GetCostmap::Request>,std::shared_ptr<nav2_msgs::srv::GetCostmap::Response> res){
    auto &g=res->map;g.header.frame_id="map";g.header.stamp=data->now();
    auto &m=g.metadata;m.size_x=40;m.size_y=40;m.resolution=.05;m.origin.position.x=-1.;m.origin.position.y=-1.;m.origin.orientation.w=1.;
    g.data.resize(1600);g.data[row*40+20]=254;
  };
  auto local=data->create_service<nav2_msgs::srv::GetCostmap>("local_costmap/get_costmap",serve);
  auto global=data->create_service<nav2_msgs::srv::GetCostmap>("global_costmap/get_costmap",serve);
  auto map=data->create_publisher<nav_msgs::msg::OccupancyGrid>("/map",rclcpp::QoS(1).transient_local());
  auto foot=data->create_publisher<geometry_msgs::msg::PolygonStamped>("/local_costmap/published_footprint",1);
  rclcpp::executors::SingleThreadedExecutor ex;ex.add_node(data);
  auto thread=std::thread([&]{ex.spin();});
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<outdoor_navigation::ObstacleRecovery>("ObstacleRecovery");
  auto bb=BT::Blackboard::create();
  int plans=0,escapes=0;
  bool reject_escape=false;
  factory.registerSimpleAction("Occupied",[&](BT::TreeNode& t){
    ++plans;bb->set<uint16_t>("p",205);return BT::NodeStatus::FAILURE;
  });
  factory.registerSimpleAction("Escape",[&](BT::TreeNode&){++escapes;return reject_escape ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;});
  bb->set("node",n);bb->set("tf_buffer",tf);
  geometry_msgs::msg::PoseStamped goal;goal.header.frame_id="map";goal.pose.orientation.w=1.;goal.pose.position.x=10.;bb->set("goal",goal);
  auto tree=factory.createTreeFromText(R"(<root BTCPP_format="4"><BehaviorTree ID="test"><ObstacleRecovery goal="{goal}" path="{path}" committed_goal="{g}" planner_error="{p}" controller_error="{c}" smoother_error="{s}" force_replan="{f}"><Occupied/><Escape/></ObstacleRecovery></BehaviorTree></root>)",bb);
  std::this_thread::sleep_for(300ms);
  nav_msgs::msg::OccupancyGrid m;m.header.frame_id="map";m.info.resolution=.05;m.info.width=40;m.info.height=40;
  m.info.origin.position.x=-1.;m.info.origin.position.y=-1.;m.info.origin.orientation.w=1.;m.data.resize(1600);map->publish(m);
  geometry_msgs::msg::PolygonStamped f;f.header.frame_id="nav_base";
  for(auto p:std::vector<std::pair<double,double>>{{.25,.24},{.25,-.24},{-.4,-.24},{-.4,.24}}){
    geometry_msgs::msg::Point32 v;v.x=p.first;v.y=p.second;f.polygon.points.push_back(v);
  }
  foot->publish(f);std::this_thread::sleep_for(300ms);
  int rc=0;
  tree.tickOnce();tree.tickOnce();
  std::cout<<"initial no path START_OCCUPIED, attempts="<<escapes<<" plans="<<plans<<std::endl;
  if(escapes!=1||plans<2)rc=1;
  std::this_thread::sleep_for(3100ms);tree.tickOnce();if(escapes!=1)rc=1;
  std::cout<<"same physical location and unaltered obstacle, attempts="<<escapes<<std::endl;
  row=24;std::this_thread::sleep_for(3100ms);tree.tickOnce();if(escapes!=2)rc=1;
  std::cout<<"same physical location with old blocker cleared + new blocker, attempts="<<escapes<<std::endl;
  tree.haltTree();
  m.data[row*40+20]=100;map->publish(m);
  std::this_thread::sleep_for(300ms);reject_escape=true;
  auto result=tree.tickOnce();
  const auto saved_error=bb->get<uint16_t>("p");
  std::cout<<"saved-map start contact, failed sweep attempts="<<escapes<<" error="<<saved_error<<" status="<<result<<std::endl;
  if(escapes!=3 || result!=BT::NodeStatus::FAILURE || saved_error!=205)rc=1;
  tree.haltTree();ex.cancel();thread.join();rclcpp::shutdown();return rc;
}
