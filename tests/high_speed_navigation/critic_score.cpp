#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

#include "nav2_mppi_controller/critics/constraint_critic.hpp"
#include "pluginlib/class_loader.hpp"

using mppi::critics::CriticFunction;

void check(float actual, float expected)
{
  if (std::abs(actual - expected) > 1e-5f) {
    throw std::runtime_error(
            "Score mismatch: " + std::to_string(actual) + " vs " + std::to_string(expected));
  }
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("constraint_score_fixture");
    auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>("score_costmap");
    costmap->configure();
    mppi::ParametersHandler params(node);
    auto get = params.getParamGetter("FollowPath");
    float forward, reverse, lateral;
    get(forward, "vx_max", 1.0f);
    get(reverse, "vx_min", -0.1f);
    get(lateral, "vy_max", 0.5f);
    for (const auto * name : {"ConstraintCritic", "DynamicOmniConstraintCritic"}) {
      const auto prefix = std::string("FollowPath.") + name + ".";
      node->declare_parameter(prefix + "cost_power", 2);
      node->declare_parameter(prefix + "cost_weight", 3.0);
    }
    pluginlib::ClassLoader<CriticFunction> loader("nav2_mppi_controller", "mppi::critics::CriticFunction");
    auto stock = std::make_unique<mppi::critics::ConstraintCritic>();
    auto dynamic = loader.createSharedInstance("mppi::critics::DynamicOmniConstraintCritic");
    stock->on_configure(node, "FollowPath", "FollowPath.ConstraintCritic", costmap, &params);
    dynamic->on_configure(
      node, "FollowPath", "FollowPath.DynamicOmniConstraintCritic", costmap, &params);
    node->declare_parameter("constraint_score_fixture.verbose", false);
    params.start();

    mppi::models::State state;
    state.vx = {{1.25f, 1.25f}, {-0.2f, -0.2f}};
    state.vy = {{0.1f, 0.1f}, {0.6f, 0.6f}};
    mppi::models::Trajectories trajectories;
    mppi::models::Path path;
    geometry_msgs::msg::Pose goal;
    float dt = 0.05f;
    xt::xtensor<float, 1> costs{0.f, 0.f};
    mppi::CriticData data{state, trajectories, path, goal, costs, dt, false, nullptr,
      std::make_shared<mppi::OmniMotionModel>(), std::nullopt, std::nullopt};
    auto score = [&](CriticFunction & critic) {
        costs.fill(0.f);
        critic.score(data);
        return costs;
      };
    const auto expected = [](float x, float y, float bound_x, float bound_y) {
        const auto excess = std::max(0.f, std::hypot(x, y) - std::hypot(bound_x, bound_y));
        return std::pow(2.f * .05f * 3.f * excess, 2.f);
      };
    auto unchanged = score(*stock);
    auto initial = score(*dynamic);
    check(initial(0), unchanged(0));
    check(initial(1), unchanged(1));
    check(initial(0), expected(1.25f, .1f, 1.f, .5f));
    check(initial(1), expected(.2f, .6f, .1f, .5f));
    const auto set_forward = [&](double value) {
        if (!node->set_parameters_atomically({rclcpp::Parameter("FollowPath.vx_max", value)}).successful) {
          throw std::runtime_error("Forward parameter update failed");
        }
        check(forward, value);
      };
    set_forward(1.6);
    auto raised = score(*dynamic);
    check(raised(0), 0.f);
    check(raised(1), initial(1));
    check(score(*stock)(0), unchanged(0));
    set_forward(0.3);
    auto lowered = score(*dynamic);
    check(lowered(0), expected(1.25f, .1f, .3f, .5f));
    check(lowered(1), initial(1));

    dynamic.reset();
    set_forward(1.0);
    costmap->cleanup();
    std::cout << "Stock parity, committed raise/lower, reverse parity and callback cleanup passed\n";
  }
  rclcpp::shutdown();
}
