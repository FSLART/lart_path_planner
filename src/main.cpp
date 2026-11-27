#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "lart_path_planner/path_planner.hpp"

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<lart_path_planner::PathPlannerNode>());
    rclcpp::shutdown();
    return 0;
}