
#include <fstream>
#include <iostream>
#include <vector>
#include <algorithm>
#include <limits>
#include "nav2_costmap_2d/obstacle_layer.hpp"
#include "nav2_costmap_2d/inflation_layer.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
int main(int argc,char**argv) {
 if(argc!=17)return 2;
 const int nx=std::stoi(argv[1]),ny=std::stoi(argv[2]);
 double res=std::stod(argv[3]),ox=std::stod(argv[4]),oy=std::stod(argv[5]);
 double rx=std::stod(argv[6]),ry=std::stod(argv[7]),rz=std::stod(argv[8]),yaw=std::stod(argv[9]),minz=std::stod(argv[10]);
 rclcpp::init(0,nullptr);
 auto node=std::make_shared<nav2_util::LifecycleNode>("offline_obstacle_audit");
 node->declare_parameter("track_unknown_space",rclcpp::ParameterValue(true));
 node->declare_parameter("transform_tolerance",rclcpp::ParameterValue(.2));
 node->declare_parameter("obstacle.min_obstacle_height",rclcpp::ParameterValue(minz));
 node->declare_parameter("obstacle.max_obstacle_height",rclcpp::ParameterValue(10.));
 node->declare_parameter("inflation.inflation_radius",rclcpp::ParameterValue(.6));
 node->declare_parameter("inflation.cost_scaling_factor",rclcpp::ParameterValue(3.));
 nav2_costmap_2d::LayeredCostmap layers("map",false,true);
 layers.resizeMap(nx,ny,res,ox,oy);
 auto cb=node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
 tf2_ros::Buffer tf(node->get_clock());
 auto obs=std::make_shared<nav2_costmap_2d::ObstacleLayer>();
 auto inf=std::make_shared<nav2_costmap_2d::InflationLayer>();
 layers.addPlugin(obs);obs->initialize(&layers,"obstacle",&tf,node,cb);
 layers.addPlugin(inf);inf->initialize(&layers,"inflation",&tf,node,cb);
 std::vector<geometry_msgs::msg::Point> fp;
 for(auto pair:std::vector<std::pair<double,double>>{{.41,.27},{.41,-.27},{-.41,-.27},{-.41,.27}}){
  geometry_msgs::msg::Point q;q.x=pair.first;q.y=pair.second;fp.push_back(q);
 }
 layers.setFootprint(fp);
 auto master=layers.getCostmap();
 std::ifstream grid(argv[11],std::ios::binary);grid.read(reinterpret_cast<char*>(master->getCharMap()),nx*ny);
 if(!grid)return 3;
 std::ifstream cloudfile(argv[12]);std::vector<std::array<float,3>> pts;float x,y,z;
 while(cloudfile>>x>>y>>z)pts.push_back({x,y,z});
 sensor_msgs::msg::PointCloud2 cloud;cloud.header.frame_id="map";cloud.header.stamp=node->now();
 sensor_msgs::PointCloud2Modifier mod(cloud);mod.setPointCloud2FieldsByString(1,"xyz");mod.resize(pts.size());
 sensor_msgs::PointCloud2Iterator<float> ix(cloud,"x"),iy(cloud,"y"),iz(cloud,"z");
 for(auto p:pts){*ix=p[0];*iy=p[1];*iz=p[2];++ix;++iy;++iz;}
 geometry_msgs::msg::Point origin;origin.x=std::stod(argv[14]);origin.y=std::stod(argv[15]);origin.z=std::stod(argv[16]);
 nav2_costmap_2d::Observation ob(origin,cloud,6.,.4,8.,0.);
 obs->addStaticObservation(ob,true,false);
 double minx=1e9,miny=1e9,maxx=-1e9,maxy=-1e9;
 obs->updateBounds(rx,ry,yaw,&minx,&miny,&maxx,&maxy);
 size_t marks=0;for(int i=0;i<nx*ny;++i)if(obs->getCharMap()[i]==254)++marks;
 obs->updateCosts(*master,0,0,nx,ny);
 inf->updateBounds(rx,ry,yaw,&minx,&miny,&maxx,&maxy);
 inf->updateCosts(*master,0,0,nx,ny);
 std::ofstream out(argv[13],std::ios::binary);out.write(reinterpret_cast<char*>(master->getCharMap()),nx*ny);
 std::cout<<"AUDIT points="<<pts.size()<<" marked_cells="<<marks<<" minz="<<minz<<"\n";
 obs->deactivate();inf->deactivate();rclcpp::shutdown();
}
