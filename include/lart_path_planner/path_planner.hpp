#pragma once

#include <set>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "nav_msgs/msg/path.hpp"
#include "std_msgs/msg/color_rgba.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "lart_msgs/msg/cone_array.hpp"
#include "lart_msgs/msg/path_array.hpp"

#include "lart_path_planner/geometry_utils.hpp"

namespace lart_path_planner {

enum ConeTypes : int {
    UNKNOWN = 0,
    RIGHT = 1,
    YELLOW = 1,
    LEFT = 2,
    BLUE = 2,
    ORANGE_SMALL = 3,
    ORANGE_BIG = 4
};

class PathPlannerNode : public rclcpp::Node {
public:
    PathPlannerNode();

private:
    static constexpr const char *CAR_FRAME = "car";
    const Vector2 CAR_POS{0.0, 0.0};
    const Vector2 CAR_DIR{1.0, 0.0};

    rclcpp::Subscription<lart_msgs::msg::ConeArray>::SharedPtr cone_sub_;
    rclcpp::Publisher<lart_msgs::msg::PathArray>::SharedPtr path_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_rviz_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_edges_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_gates_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_midpts_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_filtered_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_triangles_;

    void cone_callback(const lart_msgs::msg::ConeArray::SharedPtr msg);

    std::vector<Vector2> filter_by_distance(const std::vector<Vector2> &cones, double max_dist) const;
    std::vector<Vector2> delaunay_midpoints(
        const std::vector<Vector2> &left_cones,
        const std::vector<Vector2> &right_cones,
        const rclcpp::Time &stamp);
    std::vector<Vector2> single_side_centre_line(
        const std::vector<Vector2> &left_cones,
        const std::vector<Vector2> &right_cones) const;
    std::vector<Vector2> order_points(const std::vector<Vector2> &points) const;
    std::vector<PathSample> generate_spline_path(const std::vector<Vector2> &pts) const;
    bool verify_path(const std::vector<PathSample> &path) const;
    double calculate_target_velocity(double curvature) const;

    void publish_path(const std::vector<PathSample> &path_raw, const rclcpp::Time &stamp);

    visualization_msgs::msg::Marker make_marker(
        const rclcpp::Time &stamp, const std::string &ns, int id, int32_t type) const;
    visualization_msgs::msg::Marker clear_marker() const;
    static geometry_msgs::msg::Point to_point(const Vector2 &v);
    static std_msgs::msg::ColorRGBA to_color(float r, float g, float b, float a);

    void publish_all_edges(
        const std::set<Edge> &edges,
        const std::vector<Vector2> &cones,
        const rclcpp::Time &stamp);
    void publish_triangles(
        const std::vector<Triangle> &tris,
        const std::vector<Vector2> &cones,
        const rclcpp::Time &stamp);
    void publish_gates(
        const std::vector<Edge> &gates,
        const std::vector<Vector2> &cones,
        const rclcpp::Time &stamp);
    void publish_midpoints(const std::vector<Vector2> &midpoints, const rclcpp::Time &stamp);
    void publish_filtered_cones(
        const std::set<size_t> &valid_indices,
        const std::vector<int> &labels,
        const std::vector<Vector2> &cones,
        const rclcpp::Time &stamp);
};

}