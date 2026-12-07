#include "LIVMapper.h"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.allow_undeclared_parameters(true);
  options.automatically_declare_parameters_from_overrides(true);

  rclcpp::Node::SharedPtr nh;
  LIVMapper mapper(nh, "laserMapping", options);
  mapper.initializeSubscribersAndPublishers();
  mapper.run(nh);
  rclcpp::shutdown();
  return mapper.hasFatalError() ? 2 : 0;
}
