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
#include "lart_msgs/msg/slam_stats.hpp"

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
    static constexpr const char *MAP_FRAME = "map";
    const Vector2 CAR_POS{0.0, 0.0};
    const Vector2 CAR_DIR{1.0, 0.0};

    //Local and global subscriptions
    rclcpp::Subscription<lart_msgs::msg::ConeArray>::SharedPtr cone_sub_;
    rclcpp::Subscription<lart_msgs::msg::ConeArray>::SharedPtr global_cone_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr slam_pose_sub_;
    rclcpp::Subscription<lart_msgs::msg::SlamStats>::SharedPtr slam_stats_sub_;

    //Local and global publishers
    rclcpp::Publisher<lart_msgs::msg::PathArray>::SharedPtr path_pub_;
    rclcpp::Publisher<lart_msgs::msg::PathArray>::SharedPtr final_path_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_rviz_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr global_path_rviz_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_edges_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_gates_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_midpts_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_filtered_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_triangles_;

    //Global map state cached after 1 lap
    lart_msgs::msg::ConeArray::SharedPtr latest_global_cones_;
    std::optional<geometry_msgs::msg::PoseStamped> latest_slam_pose_;
    std::optional<lart_msgs::msg::PathArray> cached_final_path_;
    std::optional<nav_msgs::msg::Path> cached_global_rviz_path_;
    bool global_path_ready_{false};

    /**
        @brief Callback function for handling cone messages.
        @param msg The incoming cone message.
     */
    void cone_callback(const lart_msgs::msg::ConeArray::SharedPtr msg);

    /**
        @brief Callback function for handling global cone messages.
        @param msg The incoming global cone message.
     */
    void global_cone_callback(const lart_msgs::msg::ConeArray::SharedPtr msg);

    /**
        @brief Callback function for handling SLAM pose messages.
        @param msg The incoming SLAM pose message.
     */
    void slam_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

    /**
        @brief Callback function for handling SLAM statistics messages.
        @param msg The incoming SLAM statistics message.
     */
    void slam_stats_callback(const lart_msgs::msg::SlamStats::SharedPtr msg);

    bool build_global_path();

    /**
        @brief Filters cones by distance.
        @param cones The list of cones.
        @param max_dist The maximum distance.
        @return The filtered list of cones.
     */
    std::vector<Vector2> filter_by_distance(const std::vector<Vector2> &cones, double max_dist) const;

    /**
        @brief Generates Delaunay midpoints.
        @param left_cones The list of left cones.
        @param right_cones The list of right cones.
        @param stamp The timestamp.
        @param publish_debug Whether to publish debug markers.
        @return The list of Delaunay midpoints.
     */
    std::vector<Vector2> delaunay_midpoints(
        const std::vector<Vector2> &left_cones,
        const std::vector<Vector2> &right_cones,
        const rclcpp::Time &stamp,
        bool publish_debug);

    /**
        @brief Generates a single side center line.
        @param left_cones The list of left cones.
        @param right_cones The list of right cones.
        @return The single side center line.
     */
    std::vector<Vector2> single_side_centre_line(
        const std::vector<Vector2> &left_cones,
        const std::vector<Vector2> &right_cones) const;

    /**
        @brief Orders points in a clockwise manner.
        @param points The list of points.
        @return The ordered list of points.
     */
    std::vector<Vector2> order_points(
        const std::vector<Vector2> &points,
        const Vector2 &start_pos,
        const Vector2 &start_dir,
        bool is_global_loop) const;

    /**
        @brief Generates an open spline path.
        @param pts The list of points.
        @return The generated open spline path.
     */
    std::vector<PathSample> generate_open_spline_path(const std::vector<Vector2> &pts) const;

    /**
        @brief Generates a closed spline path.
        @param pts The list of points.
        @return The generated closed spline path.
     */
    std::vector<PathSample> generate_closed_global_path(const std::vector<Vector2> &pts) const;

    /**
        @brief Verifies the generated path.
        @param path The list of path samples.
        @return True if the path is valid, false otherwise.
     */
    bool verify_path(const std::vector<PathSample> &path) const;

    /**
        @brief Calculates the target velocity based on curvature.
        @param curvature The curvature of the path.
        @return The calculated target velocity.
     */
    double calculate_local_velocity(double curvature) const;

    /**
        @brief Publishes the local path.
        @param path_raw The list of path samples.
        @param stamp The timestamp.
     */
    void publish_local_path(const std::vector<PathSample> &path_raw, const rclcpp::Time &stamp);

    /**
        @brief Creates a visualization marker.
        @param stamp The timestamp.
        @param ns The namespace.
        @param id The marker ID.
        @param type The marker type.
        @return The created marker.
     */
    visualization_msgs::msg::Marker make_marker(
        const rclcpp::Time &stamp, const std::string &ns, int id, int32_t type) const;
    
    /**
        @brief Creates a clear visualization marker.
        @return The created clear marker.
     */
    visualization_msgs::msg::Marker clear_marker() const;

    /**
        @brief Converts a 2D vector to a geometry point.
        @param v The 2D vector.
        @return The converted geometry point.
     */
    static geometry_msgs::msg::Point to_point(const Vector2 &v);

    /**
        @brief Converts RGBA values to a standard message color.
        @param r The red component.
        @param g The green component.
        @param b The blue component.
        @param a The alpha component.
        @return The converted color message.
     */
    static std_msgs::msg::ColorRGBA to_color(float r, float g, float b, float a);
    
    /**
        @brief Publishes all edges.
        @param edges The set of edges.
        @param cones The list of cone positions.
        @param stamp The timestamp.
     */
    void publish_all_edges(
        const std::set<Edge> &edges,
        const std::vector<Vector2> &cones,
        const rclcpp::Time &stamp);

    /**
        @brief Publishes triangles.
        @param tris The list of triangles.
        @param cones The list of cone positions.
        @param stamp The timestamp.
     */
    void publish_triangles(
        const std::vector<Triangle> &tris,
        const std::vector<Vector2> &cones,
        const rclcpp::Time &stamp);

    /**
        @brief Publishes gates.
        @param gates The list of gates.
        @param cones The list of cone positions.
        @param stamp The timestamp.
     */
    void publish_gates(
        const std::vector<Edge> &gates,
        const std::vector<Vector2> &cones,
        const rclcpp::Time &stamp);

    /**
        @brief Publishes midpoints.
        @param midpoints The list of midpoints.
        @param stamp The timestamp.
     */
    void publish_midpoints(const std::vector<Vector2> &midpoints, const rclcpp::Time &stamp);
    
    /**
        @brief Publishes filtered cones.
        @param valid_indices The set of valid indices.
        @param labels The list of labels.
        @param cones The list of cone positions.
        @param stamp The timestamp.
     */
    void publish_filtered_cones(
        const std::set<size_t> &valid_indices,
        const std::vector<int> &labels,
        const std::vector<Vector2> &cones,
        const rclcpp::Time &stamp);
};

}