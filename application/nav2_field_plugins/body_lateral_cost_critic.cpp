#include <algorithm>
#include <cmath>

#include "nav2_mppi_controller/critic_function.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace mppi::critics
{

// Penalizes body-frame lateral strafing velocity (state.vy) so MPPI strongly
// prefers turning (wz) + forward driving (vx) over sideways crabbing whenever
// free space permits, while keeping lateral escape available (cost << collision_cost)
// when tight obstacles make turning unsafe.
class BodyLateralCostCritic : public CriticFunction
{
public:
  void initialize() override
  {
    auto get = parameters_handler_->getParamGetter(name_);
    get(power_, "cost_power", 1);
    get(weight_, "cost_weight", 2.2f);
    get(vy_scale_, "vy_scale", 0.12f);
  }

  void score(CriticData & data) override
  {
    if (!enabled_ || weight_ <= 0.0f) {
      return;
    }
    if (data.motion_model && !data.motion_model->isHolonomic()) {
      return;
    }
    const auto & vy = data.state.vy;
    const size_t batch = vy.shape()[0];
    const size_t steps = vy.shape()[1];
    if (batch == 0 || steps == 0) {
      return;
    }
    const float inv_scale = 1.0f / (std::max(1e-3f, vy_scale_) * static_cast<float>(steps));
    for (size_t i = 0; i < batch; ++i) {
      float sum_abs = 0.0f;
      for (size_t j = 0; j < steps; ++j) {
        sum_abs += std::abs(vy(i, j));
      }
      const float norm = sum_abs * inv_scale;
      data.costs(i) += power_ > 1 ? std::pow(weight_ * norm, power_) : (weight_ * norm);
    }
  }

private:
  unsigned int power_{1};
  float weight_{2.2f};
  float vy_scale_{0.12f};
};

}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::BodyLateralCostCritic, mppi::critics::CriticFunction)
