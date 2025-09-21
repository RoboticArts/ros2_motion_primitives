#include "ros2_motion_primitives/motion_primitives.h"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto lc_node = std::make_shared<MotionPrimitives>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(lc_node->get_node_base_interface());
  executor.spin();

  rclcpp::shutdown();
  return 0;
}