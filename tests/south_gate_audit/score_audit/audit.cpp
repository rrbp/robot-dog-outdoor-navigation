
#include <fstream>
#include <cstdlib>
#include <iomanip>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <xtensor/xmath.hpp>
#include <xtensor/xnoalias.hpp>
#include "nav2_mppi_controller/optimizer.hpp"
#include "nav2_mppi_controller/critic_manager.hpp"
namespace audit {
thread_local std::vector<std::pair<std::string,xt::xtensor<float,1>>> deltas;
thread_local unsigned cycle=0;
thread_local bool capture=false;
}
namespace mppi {
using xt::evaluation_strategy::immediate;
void CriticManager::evalTrajectoriesScores(CriticData & data) const {
 audit::capture = (++audit::cycle % 5 == 0);
 audit::deltas.clear();
 for (const auto & critic:critics_) {
  if(data.fail_flag) break;
  xt::xtensor<float,1> before;
  if(audit::capture) before=data.costs;
  critic->score(data);
  if(audit::capture) audit::deltas.push_back({critic->getName(),xt::eval(data.costs-before)});
 }
}
void Optimizer::updateControlSequence() {
 const bool is_holo=isHolonomic();auto &s=settings_;
 xt::xtensor<float,1> before=costs_;
 auto bounded_noises_vx=state_.cvx-control_sequence_.vx;
 auto bounded_noises_wz=state_.cwz-control_sequence_.wz;
 xt::noalias(costs_) += s.gamma/powf(s.sampling_std.vx,2)*xt::sum(xt::view(control_sequence_.vx,xt::newaxis(),xt::all())*bounded_noises_vx,1,immediate);
 xt::noalias(costs_) += s.gamma/powf(s.sampling_std.wz,2)*xt::sum(xt::view(control_sequence_.wz,xt::newaxis(),xt::all())*bounded_noises_wz,1,immediate);
 if(is_holo) {
  auto noise=state_.cvy-control_sequence_.vy;
  xt::noalias(costs_) += s.gamma/powf(s.sampling_std.vy,2)*xt::sum(xt::view(control_sequence_.vy,xt::newaxis(),xt::all())*noise,1,immediate);
 }
 auto set_sequence=[&](const xt::xtensor<float,1> &cost){
  auto norm=cost-xt::amin(cost,immediate);
  auto exp=xt::eval(xt::exp(-1/settings_.temperature*norm));
  auto soft=xt::eval(exp/xt::sum(exp,immediate));
  auto ext=xt::eval(xt::view(soft,xt::all(),xt::newaxis()));
  xt::noalias(control_sequence_.vx)=xt::sum(state_.cvx*ext,0,immediate);
  xt::noalias(control_sequence_.wz)=xt::sum(state_.cwz*ext,0,immediate);
  if(is_holo) xt::noalias(control_sequence_.vy)=xt::sum(state_.cvy*ext,0,immediate);
  applyControlSequenceConstraints();
 };
 set_sequence(costs_);
 const auto nominal=control_sequence_;
 const auto history=control_history_;
 if(audit::capture && std::getenv("MPPI_AUDIT_FILE")) {
  audit::deltas.push_back({"ControlRegularizer",xt::eval(costs_-before)});
  static std::ofstream file(std::getenv("MPPI_AUDIT_FILE"));
  file<<std::setprecision(17);
  auto &pose=state_.pose.pose;double yaw=tf2::getYaw(pose.orientation);
  file<<"{\"stamp\":"<<state_.pose.header.stamp.sec+state_.pose.header.stamp.nanosec*1e-9<<",\"cycle\":"<<audit::cycle<<",\"pose\":["<<pose.position.x<<","<<pose.position.y<<","<<yaw<<"],\"path\":[";
  for(size_t j=0;j<path_.x.size();++j){if(j)file<<",";file<<"["<<path_.x(j)<<","<<path_.y(j)<<"]";}
  file<<"],\"furthest\":"<<critics_data_.furthest_reached_path_point.value_or(0)<<",\"cases\":{";
  auto write_command=[&](){
   auto raw=getControlFromSequenceAsTwist(state_.pose.header.stamp).twist;
   file<<"\"raw_map\":["<<raw.linear.x*cos(yaw)-raw.linear.y*sin(yaw)<<","<<raw.linear.x*sin(yaw)+raw.linear.y*cos(yaw)<<"],";
   utils::savitskyGolayFilter(control_sequence_,control_history_,settings_);
   auto v=getControlFromSequenceAsTwist(state_.pose.header.stamp).twist;
   file<<"\"body\":["<<v.linear.x<<","<<v.linear.y<<","<<v.angular.z<<"],\"map\":["<<v.linear.x*cos(yaw)-v.linear.y*sin(yaw)<<","<<v.linear.x*sin(yaw)+v.linear.y*cos(yaw)<<"]";
   control_history_=history;
  };
  file<<"\"baseline\":{";write_command();file<<"}";
  for(auto &entry:audit::deltas) {
   xt::xtensor<float,1> alt=xt::eval(costs_-entry.second);
   set_sequence(alt);
   file<<",\"without_"<<entry.first<<"\":{";
   write_command();
   file<<",\"cost_min\":"<<xt::amin(entry.second)()<<",\"cost_max\":"<<xt::amax(entry.second)()<<",\"cost_mean\":"<<xt::mean(entry.second)()<<"}";
  }
  file<<"}}\n";file.flush();
 }
 control_sequence_=nominal;
 control_history_=history;
}
}
