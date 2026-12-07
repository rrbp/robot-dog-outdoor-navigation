#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "nav2_mppi_controller/critic_function.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace mppi::critics
{
// Penalize residual lateral velocity near the route as well as lateral position.
// Each rollout is assessed at its response-delay lookahead position, so braking
// begins before crossing the reference. No alteration of output velocity outside
// MPPI: collision and velocity constraints score the same candidate trajectories.
class LateralDampingCritic : public CriticFunction
{
public:
  void initialize() override
  {
    auto get = parameters_handler_->getParamGetter(name_);
    get(weight_, "cost_weight", 8.0f);
    get(delay_, "response_delay", 0.30f);
    get(lateral_vel_weight_, "lateral_vel_weight", 0.20f);
    get(step_, "trajectory_point_step", 4);
    segs_.reserve(64);
  }

  void score(CriticData & d) override
  {
    if (!enabled_ || d.path.x.size() < 2 || d.model_dt <= 1e-6f) {
      return;
    }
    const size_t rows = d.trajectories.x.shape()[0];
    const size_t cols = d.trajectories.x.shape()[1];
    if (rows == 0 || cols < 2) {
      return;
    }

    const size_t path_n = d.path.x.size();
    const size_t stride = std::max(size_t{1}, path_n / 48);
    segs_.clear();
    for (size_t begin = 0; begin + 1 < path_n; begin += stride) {
      const size_t k = std::min(begin + stride, path_n - 1);
      const float x0 = d.path.x(begin);
      const float y0 = d.path.y(begin);
      const float dx = d.path.x(k) - x0;
      const float dy = d.path.y(k) - y0;
      const float len2 = dx * dx + dy * dy;
      if (len2 < 1e-10f) {
        continue;
      }
      const float inv_len = 1.0f / std::sqrt(len2);
      segs_.push_back({x0, y0, dx, dy, 1.0f / len2, -dy * inv_len, dx * inv_len});
    }
    if (segs_.empty()) {
      return;
    }

    const size_t pt_step = static_cast<size_t>(std::max(1, step_));
    const float inv_dt = 1.0f / d.model_dt;
    const size_t n_segs = segs_.size();
    const Seg * seg_data = segs_.data();

    for (size_t i = 0; i < rows; ++i) {
      float sum = 0.0f;
      size_t samples = 0;
      for (size_t j = 1; j < cols; j += pt_step) {
        const float x = d.trajectories.x(i, j);
        const float y = d.trajectories.y(i, j);
        float best = std::numeric_limits<float>::max();
        float error = 0.0f;
        float nx = 0.0f;
        float ny = 0.0f;
        for (size_t s_idx = 0; s_idx < n_segs; ++s_idx) {
          const Seg & s = seg_data[s_idx];
          const float px = x - s.x0;
          const float py = y - s.y0;
          const float u = std::clamp((px * s.dx + py * s.dy) * s.inv_len2, 0.0f, 1.0f);
          const float ex = px - u * s.dx;
          const float ey = py - u * s.dy;
          const float dist = ex * ex + ey * ey;
          if (dist < best) {
            best = dist;
            nx = s.nx;
            ny = s.ny;
            error = ex * nx + ey * ny;
          }
        }
        const float vx = (x - d.trajectories.x(i, j - 1)) * inv_dt;
        const float vy = (y - d.trajectories.y(i, j - 1)) * inv_dt;
        const float lateral = vx * nx + vy * ny;
        const float predicted = error + delay_ * lateral;
        sum += predicted * predicted + lateral_vel_weight_ * lateral * lateral;
        ++samples;
      }
      if (samples > 0) {
        d.costs(i) += weight_ * (sum / static_cast<float>(samples));
      }
    }
  }

private:
  struct Seg
  {
    float x0, y0, dx, dy, inv_len2, nx, ny;
  };

  std::vector<Seg> segs_;
  float weight_{8.0f};
  float delay_{0.30f};
  float lateral_vel_weight_{0.20f};
  int step_{4};
};
}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::LateralDampingCritic, mppi::critics::CriticFunction)
