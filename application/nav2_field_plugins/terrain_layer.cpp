#include <mutex>
#include <limits>
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace outdoor_navigation
{
// Latest persistent terrain snapshot, kept separate from raw lidar ray clearing.
class TerrainLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  void onInitialize() override
  {
    auto node=node_.lock();
    default_value_=nav2_costmap_2d::NO_INFORMATION;
    matchSize(); current_=true; enabled_=true;
    sub_=node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/navigation/planar_terrain",rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::SharedPtr m){std::lock_guard<std::mutex> l(mutex_);cloud_=m;});
  }
  void updateBounds(double rx,double ry,double, double *minx,double *miny,double *maxx,double *maxy) override
  {
    std::lock_guard<std::mutex> l(mutex_);
    // Keep the layer grid in the same rolling origin as its master even when
    // a cloud transform is temporarily unavailable. Retain known terrain cells
    // in world coordinates rather than copying old indices into a shifted grid.
    if(layered_costmap_->isRolling())updateOrigin(rx-getSizeInMetersX()/2,ry-getSizeInMetersY()/2);
    *minx=std::min(*minx,old_minx_);*miny=std::min(*miny,old_miny_);
    *maxx=std::max(*maxx,old_maxx_);*maxy=std::max(*maxy,old_maxy_);
    if(!cloud_)return;
    geometry_msgs::msg::TransformStamped t;
    try {
      t=tf_->lookupTransform(layered_costmap_->getGlobalFrameID(),cloud_->header.frame_id,
        rclcpp::Time(cloud_->header.stamp),rclcpp::Duration::from_seconds(.05));
    } catch(const tf2::TransformException &){return;}
    resetMaps();
    // Restore master cells formerly occupied by this layer when new observations
    // removed the step. Other layers repopulate their own costs in this region.
    *minx=std::min(*minx,old_minx_);*miny=std::min(*miny,old_miny_);
    *maxx=std::max(*maxx,old_maxx_);*maxy=std::max(*maxy,old_maxy_);
    old_minx_=old_miny_=std::numeric_limits<double>::max();
    old_maxx_=old_maxy_=-std::numeric_limits<double>::max();
    tf2::Transform transform;tf2::fromMsg(t.transform,transform);
    sensor_msgs::PointCloud2ConstIterator<float> x(*cloud_,"x"),y(*cloud_,"y"),z(*cloud_,"z");
    for(;x!=x.end();++x,++y,++z){
      const auto p=transform*tf2::Vector3(*x,*y,*z);
      unsigned mx,my;
      if(worldToMap(p.x(),p.y(),mx,my)){
        setCost(mx,my,nav2_costmap_2d::LETHAL_OBSTACLE);
        old_minx_=std::min(old_minx_,p.x()-resolution_);old_miny_=std::min(old_miny_,p.y()-resolution_);
        old_maxx_=std::max(old_maxx_,p.x()+resolution_);old_maxy_=std::max(old_maxy_,p.y()+resolution_);
      }
    }
    *minx=std::min(*minx,old_minx_);*miny=std::min(*miny,old_miny_);
    *maxx=std::max(*maxx,old_maxx_);*maxy=std::max(*maxy,old_maxy_);
  }
  void updateCosts(nav2_costmap_2d::Costmap2D &master,int x0,int y0,int x1,int y1) override
  {updateWithMax(master,x0,y0,x1,y1);}
  void reset() override {resetMaps();current_=true;}
  bool isClearable() override{return false;}
private:
  std::mutex mutex_;
  sensor_msgs::msg::PointCloud2::SharedPtr cloud_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  double old_minx_{1e30},old_miny_{1e30},old_maxx_{-1e30},old_maxy_{-1e30};
};
}
PLUGINLIB_EXPORT_CLASS(outdoor_navigation::TerrainLayer,nav2_costmap_2d::Layer)
