#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "nav2_mppi_controller/critics/constraint_critic.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace mppi::critics
{

class DynamicOmniConstraintCritic : public ConstraintCritic
{
public:
  void initialize() override
  {
    ConstraintCritic::initialize();
    const auto node = parent_.lock();
    const auto limits = std::make_shared<Limits>();
    const std::string prefix = parent_name_ + ".";
    limits->forward = node->get_parameter(prefix + "vx_max").as_double();
    limits->reverse = node->get_parameter(prefix + "vx_min").as_double();
    limits->lateral = node->get_parameter(prefix + "vy_max").as_double();
    limits_ = limits;

    // MPPI owns the callbacks for the controller limits. Follow committed
    // values without replacing its callbacks or calling ROS from score().
    callback_ = node->add_post_set_parameters_callback(
      [limits, prefix](const std::vector<rclcpp::Parameter> & parameters) {
        std::lock_guard<std::mutex> lock(limits->mutex);
        for (const auto & parameter : parameters) {
          const auto & name = parameter.get_name();
          if (name == prefix + "vx_max") {
            limits->forward = parameter.as_double();
          } else if (name == prefix + "vx_min") {
            limits->reverse = parameter.as_double();
          } else if (name == prefix + "vy_max") {
            limits->lateral = parameter.as_double();
          }
        }
      });
  }

  void score(CriticData & data) override
  {
    {
      std::lock_guard<std::mutex> lock(limits_->mutex);
      max_vel_ = std::hypot(limits_->forward, limits_->lateral);
      const float reverse_sign = limits_->reverse > 0.0f ? 1.0f : -1.0f;
      min_vel_ = reverse_sign * std::hypot(limits_->reverse, limits_->lateral);
    }
    ConstraintCritic::score(data);
  }

private:
  struct Limits
  {
    std::mutex mutex;
    float forward{};
    float reverse{};
    float lateral{};
  };

  std::shared_ptr<Limits> limits_;
  rclcpp_lifecycle::LifecycleNode::PostSetParametersCallbackHandle::SharedPtr callback_;
};

}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::DynamicOmniConstraintCritic, mppi::critics::CriticFunction)
