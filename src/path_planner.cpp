#include "lart_path_planner/path_planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "lart_msgs/msg/path_point.hpp"

namespace lart_path_planner {

/** Constructor */
PathPlannerNode::PathPlannerNode() : Node("path_planner_node") {
    this->declare_parameter<double>("max_cone_distance", 20.0);
    this->declare_parameter<double>("max_midpoint_step", 6.0);
    this->declare_parameter<double>("max_first_step", 10.0);
    this->declare_parameter<double>("track_half_width", 1.5);
    this->declare_parameter<bool>("single_side_fallback", true);
    this->declare_parameter<double>("max_lat_accel", 3.0);
    this->declare_parameter<double>("max_velocity", 5.0);
    this->declare_parameter<double>("min_velocity", 1.0);

    cone_sub_ = this->create_subscription<lart_msgs::msg::ConeArray>(
        "/mapping/cones", 10, //simulation:/mapping/cones bags:/slam/map
        std::bind(&PathPlannerNode::cone_callback, this, std::placeholders::_1));

    path_pub_ = this->create_publisher<lart_msgs::msg::PathArray>("/path", 10);
    path_rviz_pub_ = this->create_publisher<nav_msgs::msg::Path>("/full_planner/path/markers", 10);

    pub_edges_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/debug/delaunay/all_edges", 10);
    pub_gates_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/debug/delaunay/gates", 10);
    pub_midpts_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/debug/delaunay/midpoints", 10);
    pub_filtered_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/debug/delaunay/filtered_cones", 10);
    pub_triangles_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/debug/delaunay/triangles", 10);
}

/** Callback for cone data */
void PathPlannerNode::cone_callback(const lart_msgs::msg::ConeArray::SharedPtr msg) {
    if (msg->cones.empty()) {
        RCLCPP_WARN(this->get_logger(), "No cones received, skipping path planning.");
        return;
    }

    const auto stamp = this->now();
    std::array<std::vector<Vector2>, 5> cones_by_type;
    for (const auto &cone : msg->cones) {
        const int type = static_cast<int>(cone.class_type.data);
        if (type >= 0 && type < 5) {
            cones_by_type[type].push_back({cone.position.x, cone.position.y});
        }
    }

    const double max_dist = this->get_parameter("max_cone_distance").as_double();
    const auto left = filter_by_distance(cones_by_type[ConeTypes::LEFT], max_dist);
    const auto right = filter_by_distance(cones_by_type[ConeTypes::RIGHT], max_dist);

    auto centre_points = delaunay_midpoints(left, right, stamp);

    const bool use_fallback = this->get_parameter("single_side_fallback").as_bool();
    if (centre_points.size() < 2 && use_fallback) {
        RCLCPP_WARN(this->get_logger(), "Not enough gates. Following one track boundary instead.");
        centre_points = single_side_centre_line(left, right);
    }

    if (centre_points.size() < 2) {
        RCLCPP_WARN(this->get_logger(), "No path could be computed, skipping publish.");
        return;
    }

    const auto path_raw = generate_spline_path(centre_points);
    if (path_raw.empty()) {
        return;
    }

    if (verify_path(path_raw)) {
        RCLCPP_WARN(this->get_logger(), "Path is self-intersecting, skipping publish.");
        return;
    }

    publish_path(path_raw, stamp);
}

/** Filter cones by distance from the car */
std::vector<Vector2> PathPlannerNode::filter_by_distance(
    const std::vector<Vector2> &cones, double max_dist) const {
    std::vector<Vector2> out;
    out.reserve(cones.size());
    for (const auto &c : cones) {
        const Vector2 v = c - CAR_POS;
        const double dist = v.norm();
        const double ahead = v.dot(CAR_DIR);
        if (dist <= max_dist && ahead > -1.5) {
            out.push_back(c);
        }
    }
    return out;
}

/** Triangulates all cones, filters cross-track edges free of nearby cones, and orders gate midpoints. */
std::vector<Vector2> PathPlannerNode::delaunay_midpoints(
    const std::vector<Vector2> &left_cones,
    const std::vector<Vector2> &right_cones,
    const rclcpp::Time &stamp) {
    if (left_cones.size() < 2 || right_cones.size() < 2) {
        RCLCPP_WARN(
            this->get_logger(),
            "Delaunay: not enough cones (left=%zu, right=%zu)",
            left_cones.size(), right_cones.size());
        return {};
    }

    std::vector<Vector2> all_cones;
    std::vector<int> labels;
    all_cones.reserve(left_cones.size() + right_cones.size());
    labels.reserve(left_cones.size() + right_cones.size());

    for (const auto &c : left_cones) {
        all_cones.push_back(c);
        labels.push_back(0);
    }
    for (const auto &c : right_cones) {
        all_cones.push_back(c);
        labels.push_back(1);
    }

    const auto simplices = triangulate(all_cones);
    if (simplices.empty()) {
        return {};
    }

    // Identify triangles that straddle the left/right boundary and collect all edges
    std::vector<Triangle> straddling_triangles;
    std::set<Edge> all_edge_pairs;

    for (const auto &s : simplices) {
        int n_left = (labels[s[0]] == 0) + (labels[s[1]] == 0) + (labels[s[2]] == 0);
        if (n_left > 0 && n_left < 3) {
            straddling_triangles.push_back(s);
        }
        for (int i = 0; i < 3; ++i) {
            for (int j = i + 1; j < 3; ++j) {
                all_edge_pairs.insert({std::min(s[i], s[j]), std::max(s[i], s[j])});
            }
        }
    }

    // Identify gate edges and their midpoints, filtering out those that are blocked by nearby cones
    std::vector<Edge> gate_pairs;
    std::vector<Vector2> raw_midpoints;
    std::set<Edge> seen_gates;
    std::set<size_t> valid_indices;

    for (const auto &s : straddling_triangles) {
        const Edge tri_edges[3] = {{s[0], s[1]}, {s[1], s[2]}, {s[0], s[2]}};
        for (const auto &e : tri_edges) {
            const size_t ea = e.first;
            const size_t eb = e.second;
            if (labels[ea] == labels[eb]) continue;

            const Edge gate{std::min(ea, eb), std::max(ea, eb)};
            if (!seen_gates.insert(gate).second) continue;

            const Vector2 mid = (all_cones[ea] + all_cones[eb]) * 0.5;
            const double half_length = 0.5 * (all_cones[ea] - all_cones[eb]).norm();

            bool blocked = false;
            for (size_t k = 0; k < all_cones.size(); ++k) {
                if (k == ea || k == eb) continue;
                if ((all_cones[k] - mid).norm() < 0.8 * half_length) {
                    blocked = true;
                    break;
                }
            }
            if (blocked) continue;

            gate_pairs.push_back(gate);
            raw_midpoints.push_back(mid);
            valid_indices.insert(ea);
            valid_indices.insert(eb);
        }
    }

    const auto ordered_midpoints = order_points(raw_midpoints);

    publish_all_edges(all_edge_pairs, all_cones, stamp);
    publish_triangles(straddling_triangles, all_cones, stamp);
    publish_gates(gate_pairs, all_cones, stamp);
    publish_midpoints(ordered_midpoints, stamp);
    publish_filtered_cones(valid_indices, labels, all_cones, stamp);

    RCLCPP_INFO(
        this->get_logger(),
        "Delaunay: %zu corridor triangles, %zu gates, %zu ordered midpoints",
        straddling_triangles.size(), gate_pairs.size(), ordered_midpoints.size());

    return ordered_midpoints;
}

/* Estimates a center line from the side with more visible cones by shifting inward along normals.*/
std::vector<Vector2> PathPlannerNode::single_side_centre_line(
    const std::vector<Vector2> &left_cones,
    const std::vector<Vector2> &right_cones) const {
    const double half_width = this->get_parameter("track_half_width").as_double();
    const bool use_left = left_cones.size() >= right_cones.size();
    const auto &boundary = use_left ? left_cones : right_cones;
    const double to_centre_sign = use_left ? -1.0 : 1.0;

    const auto pts = order_points(boundary);
    const size_t n = pts.size();
    if (n < 2) return {};

    std::vector<Vector2> centre;
    centre.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        Vector2 dir;
        if (i == 0) {
            dir = pts[1] - pts[0];
        } else if (i == n - 1) {
            dir = pts[n - 1] - pts[n - 2];
        } else {
            dir = (pts[i + 1] - pts[i - 1]) * 0.5;
        }
        const double len = dir.norm() + 1e-9;
        dir = dir * (1.0 / len);
        const Vector2 left_normal{-dir.y, dir.x};
        centre.push_back(pts[i] + left_normal * (to_centre_sign * half_width));
    }
    return centre;
}

/* Greedily orders points forward from the car while enforcing step limits and loop prevention.*/
std::vector<Vector2> PathPlannerNode::order_points(const std::vector<Vector2> &points) const {
    const double max_step = this->get_parameter("max_midpoint_step").as_double();
    const double max_first_step = this->get_parameter("max_first_step").as_double();

    std::vector<Vector2> remaining = points;
    std::vector<Vector2> ordered;
    Vector2 current = CAR_POS;
    Vector2 heading = CAR_DIR;

    while (!remaining.empty()) {
        const double step_limit = ordered.empty() ? max_first_step : max_step;

        std::vector<Vector2> visited = {CAR_POS};
        if (ordered.size() > 1) {
            visited.insert(visited.end(), ordered.begin(), ordered.end() - 1);
        }

        int best_i = -1;
        double best_d = 0.0;

        for (size_t i = 0; i < remaining.size(); ++i) {
            const Vector2 v = remaining[i] - current;
            const double d = v.norm();
            if (d < 0.5 || d > step_limit) continue;
            if ((v * (1.0 / d)).dot(heading) <= 0.0) continue;

            //  Prevent hairpin loops back onto already-traversed segments
            bool too_close_to_visited = false;
            for (const auto &q : visited) {
                if ((remaining[i] - q).norm() < 1.5) {
                    too_close_to_visited = true;
                    break;
                }
            }
            if (too_close_to_visited) continue;

            if (best_i < 0 || d < best_d) {
                best_i = static_cast<int>(i);
                best_d = d;
            }
        }

        if (best_i < 0) break;

        const Vector2 nxt = remaining[best_i];
        remaining.erase(remaining.begin() + best_i);
        heading = (nxt - current) * (1.0 / (nxt - current).norm());
        ordered.push_back(nxt);
        current = nxt;

        // Remove near-duplicate points within 0.5 m of the chosen waypoint
        remaining.erase(
            std::remove_if(remaining.begin(), remaining.end(),
                           [&nxt](const Vector2 &p) { return (p - nxt).norm() < 0.5; }),
            remaining.end());
    }

    return ordered;
}

/*  Parameterizes waypoints by chord length, fits X/Y cubic splines, and samples path geometry.*/
std::vector<PathSample> PathPlannerNode::generate_spline_path(
    const std::vector<Vector2> &pts) const {
    if (pts.size() < 2) return {};

    std::vector<double> knots(pts.size(), 0.0);
    std::vector<double> xs(pts.size()), ys(pts.size());
    xs[0] = pts[0].x;
    ys[0] = pts[0].y;
    for (size_t i = 1; i < pts.size(); ++i) {
        knots[i] = knots[i - 1] + std::max((pts[i] - pts[i - 1]).norm(), 1e-4);
        xs[i] = pts[i].x;
        ys[i] = pts[i].y;
    }

    CubicSpline spline_x, spline_y;
    spline_x.fit(knots, xs);
    spline_y.fit(knots, ys);

    const size_t num_samples = std::max<size_t>(pts.size() * 5, 20);
    const double total_t = knots.back();

    std::vector<PathSample> samples;
    samples.reserve(num_samples);
    double cum_dist = 0.0;

    for (size_t i = 0; i < num_samples; ++i) {
        const double t = total_t * static_cast<double>(i) / static_cast<double>(num_samples - 1);
        double x, dx, ddx, y, dy, ddy;
        spline_x.eval(t, x, dx, ddx);
        spline_y.eval(t, y, dy, ddy);

        if (i > 0) {
            cum_dist += std::hypot(x - samples.back().x, y - samples.back().y);
        }

        const double yaw = std::atan2(dy, dx);
        double denom = std::pow(dx * dx + dy * dy, 1.5);
        if (denom == 0.0) denom = 1e-6;
        const double curvature = (dx * ddy - dy * ddx) / denom;

        samples.push_back({cum_dist, x, y, curvature, yaw});
    }

    return samples;
}

/*  Performs an O(N^2) orientation test across all non-adjacent segment pairs to detect self-intersections.*/
bool PathPlannerNode::verify_path(const std::vector<PathSample> &path) const {
    if (path.size() < 4) return false;
    const size_t n = path.size();

    auto ccw = [](const PathSample &P, const PathSample &Q, const PathSample &R) {
        return (R.y - P.y) * (Q.x - P.x) > (Q.y - P.y) * (R.x - P.x);
    };

    for (size_t i = 0; i + 1 < n; ++i) {
        const auto &A = path[i];
        const auto &B = path[i + 1];
        for (size_t j = i + 2; j + 1 < n; ++j) {
            const auto &C = path[j];
            const auto &D = path[j + 1];
            if (ccw(A, C, D) != ccw(B, C, D) && ccw(A, B, C) != ccw(A, B, D)) {
                return true;
            }
        }
    }
    return false;
}

/*  Calculates the target speed using v = sqrt(a_lat_max / |curvature|), clamped to [min_velocity, max_velocity].*/
double PathPlannerNode::calculate_target_velocity(double curvature) const {
    const double a_max = this->get_parameter("max_lat_accel").as_double();
    const double v_max = this->get_parameter("max_velocity").as_double();
    const double v_min = this->get_parameter("min_velocity").as_double();
    const double kappa = std::abs(curvature);
    if (kappa < 1e-4) return v_max;
    return std::clamp(std::sqrt(a_max / kappa), v_min, v_max);
}

/*  Populates and publishes the control PathArray and RViz nav_msgs::msg::Path messages.*/
void PathPlannerNode::publish_path(
    const std::vector<PathSample> &path_raw, const rclcpp::Time &stamp) {
    lart_msgs::msg::PathArray path_msg;
    path_msg.header.stamp = stamp;
    path_msg.header.frame_id = CAR_FRAME;

    nav_msgs::msg::Path rviz_msg;
    rviz_msg.header = path_msg.header;

    for (const auto &s : path_raw) {
        lart_msgs::msg::PathPoint p;
        p.distance = static_cast<float>(s.distance);
        p.x = static_cast<float>(s.x);
        p.y = static_cast<float>(s.y);
        p.curvature = static_cast<float>(s.curvature);
        p.velocity = static_cast<float>(calculate_target_velocity(s.curvature));
        path_msg.points.push_back(p);

        geometry_msgs::msg::PoseStamped pose;
        pose.header = path_msg.header;
        pose.pose.position.x = s.x;
        pose.pose.position.y = s.y;
        pose.pose.orientation.z = std::sin(s.yaw * 0.5);
        pose.pose.orientation.w = std::cos(s.yaw * 0.5);
        rviz_msg.poses.push_back(pose);
    }

    path_pub_->publish(path_msg);
    path_rviz_pub_->publish(rviz_msg);
}

/** Creates a visualization marker with the specified properties. */
visualization_msgs::msg::Marker PathPlannerNode::make_marker(
    const rclcpp::Time &stamp, const std::string &ns, int id, int32_t type) const {
    visualization_msgs::msg::Marker m;
    m.header.stamp = stamp;
    m.header.frame_id = CAR_FRAME;
    m.ns = ns;
    m.id = id;
    m.frame_locked = true;
    m.type = type;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    return m;
}

/** Creates a visualization marker to clear all markers. */
visualization_msgs::msg::Marker PathPlannerNode::clear_marker() const {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = CAR_FRAME;
    m.action = visualization_msgs::msg::Marker::DELETEALL;
    return m;
}

/** Creates a ROS ColorRGBA message from float color components. */
geometry_msgs::msg::Point PathPlannerNode::to_point(const Vector2 &v) {
    geometry_msgs::msg::Point p;
    p.x = v.x;
    p.y = v.y;
    p.z = 0.0;
    return p;
}

/** Creates a ROS ColorRGBA message from float color components. */
std_msgs::msg::ColorRGBA PathPlannerNode::to_color(float r, float g, float b, float a) {
    std_msgs::msg::ColorRGBA c;
    c.r = r;
    c.g = g;
    c.b = b;
    c.a = a;
    return c;
}

/** Publishes all Delaunay edges as a visualization marker. */
void PathPlannerNode::publish_all_edges(
    const std::set<Edge> &edges,
    const std::vector<Vector2> &cones,
    const rclcpp::Time &stamp) {
    auto m = make_marker(stamp, "delaunay_all_edges", 0, visualization_msgs::msg::Marker::LINE_LIST);
    m.scale.x = 0.04;
    m.color = to_color(0.4f, 0.4f, 0.4f, 0.3f);
    for (const auto &e : edges) {
        m.points.push_back(to_point(cones[e.first]));
        m.points.push_back(to_point(cones[e.second]));
    }
    visualization_msgs::msg::MarkerArray arr;
    arr.markers.push_back(m);
    pub_edges_->publish(arr);
}

/** Publishes all Delaunay triangles as a visualization marker. */
void PathPlannerNode::publish_triangles(
    const std::vector<Triangle> &tris,
    const std::vector<Vector2> &cones,
    const rclcpp::Time &stamp) {
    visualization_msgs::msg::MarkerArray arr;
    arr.markers.push_back(clear_marker());
    for (size_t i = 0; i < tris.size(); ++i) {
        auto m = make_marker(
            stamp, "corridor_triangles", static_cast<int>(i), visualization_msgs::msg::Marker::LINE_STRIP);
        m.scale.x = 0.08;
        m.color = to_color(1.0f, 0.5f, 0.0f, 0.6f);
        for (size_t v : {tris[i][0], tris[i][1], tris[i][2], tris[i][0]}) {
            m.points.push_back(to_point(cones[v]));
        }
        arr.markers.push_back(m);
    }
    pub_triangles_->publish(arr);
}

/** Publishes all identified gates as a visualization marker. */
void PathPlannerNode::publish_gates(
    const std::vector<Edge> &gates,
    const std::vector<Vector2> &cones,
    const rclcpp::Time &stamp) {
    auto m = make_marker(stamp, "delaunay_gates", 0, visualization_msgs::msg::Marker::LINE_LIST);
    m.scale.x = 0.12;
    m.color = to_color(0.0f, 1.0f, 0.0f, 1.0f);
    for (const auto &g : gates) {
        m.points.push_back(to_point(cones[g.first]));
        m.points.push_back(to_point(cones[g.second]));
    }
    visualization_msgs::msg::MarkerArray arr;
    arr.markers.push_back(m);
    pub_gates_->publish(arr);
}

/** Publishes all midpoints as a visualization marker. */
void PathPlannerNode::publish_midpoints(
    const std::vector<Vector2> &midpoints, const rclcpp::Time &stamp) {
    visualization_msgs::msg::MarkerArray arr;
    arr.markers.push_back(clear_marker());
    for (size_t i = 0; i < midpoints.size(); ++i) {
        auto m = make_marker(
            stamp, "delaunay_midpoints", static_cast<int>(i), visualization_msgs::msg::Marker::SPHERE);
        m.pose.position = to_point(midpoints[i]);
        m.scale.x = m.scale.y = m.scale.z = 0.3;
        m.color = to_color(1.0f, 1.0f, 0.0f, 1.0f);
        arr.markers.push_back(m);
    }
    pub_midpts_->publish(arr);
}

/** Publishes all filtered cones as a visualization marker. */
void PathPlannerNode::publish_filtered_cones(
    const std::set<size_t> &valid_indices,
    const std::vector<int> &labels,
    const std::vector<Vector2> &cones,
    const rclcpp::Time &stamp) {
    visualization_msgs::msg::MarkerArray arr;
    arr.markers.push_back(clear_marker());
    int marker_id = 0;
    for (size_t idx : valid_indices) {
        auto m = make_marker(
            stamp, "filtered_cones", marker_id++, visualization_msgs::msg::Marker::CYLINDER);
        m.pose.position = to_point(cones[idx]);
        m.scale.x = 0.3;
        m.scale.y = 0.3;
        m.scale.z = 0.5;
        m.color = (labels[idx] == 0) ? to_color(0.0f, 0.0f, 1.0f, 1.0f)
                                     : to_color(1.0f, 1.0f, 0.0f, 1.0f);
        arr.markers.push_back(m);
    }
    pub_filtered_->publish(arr);
}

}