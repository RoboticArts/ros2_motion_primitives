// Copyright (C) 2025, Robotic Arts
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.
//
// Author: Robert Vasquez Zavaleta

#include "motion_primitives/motion_primitives.h"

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