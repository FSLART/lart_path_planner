#include "lart_path_planner/geometry_utils.hpp"

#include <algorithm>
#include <iterator>

namespace lart_path_planner {

    namespace {

        inline double oriented2d(const Vector2& a, const Vector2& b, const Vector2& c) {
            return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        }

        inline bool is_point_in_triangle(const Vector2& p, const Vector2& a, const Vector2& b, const Vector2& c) {
            const double ax = a.x - p.x, ay = a.y - p.y;
            const double bx = b.x - p.x, by = b.y - p.y;
            const double cx = c.x - p.x, cy = c.y - p.y;

            const double det =
                (ax * ax + ay * ay) * (bx * cy - cx * by) -
                (bx * bx + by * by) * (ax * cy - cx * ay) +
                (cx * cx + cy * cy) * (ax * by - bx * ay);
            
            return oriented2d(a, b, c) > 0.0 ? (det > 1e-12) : (det < -1e-12);
        }
    }

    /**
     * @brief Triangulates a set of points using the Delaunay algorithm.
     * @param points The input points.
     * @return A vector of triangles representing the triangulation.
     */
    std::vector<Triangle> triangulate(const std::vector<Vector2>& points) {
        const size_t n = points.size();
        if (n < 3) return {};

        double min_x = points[0].x, max_x = points[0].x;
        double min_y = points[0].y, max_y = points[0].y;
        for (const auto &p : points) {
            min_x = std::min(min_x, p.x);
            max_x = std::max(max_x, p.x);
            min_y = std::min(min_y, p.y);
            max_y = std::max(max_y, p.y);
        }

        const double dx = max_x - min_x;
        const double dy = max_y - min_y;
        const double delta = std::max({dx, dy, 1.0}) * 100.0;
        const double mid_x = 0.5 * (min_x + max_x);
        const double mid_y = 0.5 * (min_y + max_y);

        std::vector<Vector2> all_pts = points;
        all_pts.push_back({mid_x - 2.0 * delta, mid_y - delta});
        all_pts.push_back({mid_x, mid_y + 2.0 * delta});
        all_pts.push_back({mid_x + 2.0 * delta, mid_y - delta});

        std::vector<Triangle> tris = {{n, n + 1, n + 2}};

        for (size_t i = 0; i < n; ++i) {
            std::vector<Triangle> bad_tris;
            std::vector<Triangle> good_tris;

            for (const auto &t : tris) {
                if (is_point_in_triangle(all_pts[i], all_pts[t[0]], all_pts[t[1]], all_pts[t[2]])) {
                    bad_tris.push_back(t);
                } else {
                    good_tris.push_back(t);
                }
            }
            
            std::vector<Edge> polygon;
            for (size_t bi = 0; bi < bad_tris.size(); ++bi) {
                const auto &t = bad_tris[bi];
                const Edge edges[3] = {{t[0], t[1]}, {t[1], t[2]}, {t[2], t[0]}};
                for (const auto &e : edges) {
                    bool shared = false;
                    for (size_t bj = 0; bj < bad_tris.size(); ++bj) {
                        if (bi == bj) continue;
                        const auto &ot = bad_tris[bj];
                        const Edge oedges[3] = {{ot[0], ot[1]}, {ot[1], ot[2]}, {ot[2], ot[0]}};
                        for (const auto &oe : oedges) {
                            if ((e.first == oe.first && e.second == oe.second) ||
                                (e.first == oe.second && e.second == oe.first)) {
                                shared = true;
                                break;
                            }
                        }
                        if (shared) break;
                    }
                    if (!shared) polygon.push_back(e);
                }
            }

            tris = std::move(good_tris);
            for (const auto &e : polygon) {
                tris.push_back({e.first, e.second, i});
            }
        }

        std::vector<Triangle> result;
        result.reserve(tris.size());
        for (const auto &t : tris) {
            if (t[0] < n && t[1] < n && t[2] < n) {
                result.push_back(t);
            }
        }
        return result;
    }

    /**
     * @brief Fits a cubic spline to the given knots and values.
     * @param knots The knot points.
     * @param y The corresponding values.
     */
    void CubicSpline::fit(const std::vector<double> &knots, const std::vector<double> &y) {
        t_ = knots;
        a_ = y;
        const size_t n = knots.size();
        b_.assign(n - 1, 0.0);
        c_.assign(n, 0.0);
        d_.assign(n - 1, 0.0);

        if (n < 3) {
            b_[0] = (a_[1] - a_[0]) / std::max(t_[1] - t_[0], 1e-6);
            return;
        }

        std::vector<double> h(n - 1);
        for (size_t i = 0; i < n - 1; ++i) {
            h[i] = std::max(t_[i + 1] - t_[i], 1e-6);
        }

        std::vector<double> alpha(n, 0.0);
        for (size_t i = 1; i < n - 1; ++i) {
            alpha[i] = (3.0 / h[i]) * (a_[i + 1] - a_[i]) - (3.0 / h[i - 1]) * (a_[i] - a_[i - 1]);
        }

        std::vector<double> l(n, 1.0), mu(n, 0.0), z(n, 0.0);
        for (size_t i = 1; i < n - 1; ++i) {
            l[i] = 2.0 * (t_[i + 1] - t_[i - 1]) - h[i - 1] * mu[i - 1];
            mu[i] = h[i] / l[i];
            z[i] = (alpha[i] - h[i - 1] * z[i - 1]) / l[i];
        }

        for (size_t j = n - 1; j-- > 0;) {
            c_[j] = z[j] - mu[j] * c_[j + 1];
            b_[j] = (a_[j + 1] - a_[j]) / h[j] - h[j] * (c_[j + 1] + 2.0 * c_[j]) / 3.0;
            d_[j] = (c_[j + 1] - c_[j]) / (3.0 * h[j]);
        }
    }

    /**
     * @brief Evaluates the cubic spline at a given query point.
     * @param query_t The query point (parameter value).
     * @param val The output value of the spline at query_t.
     * @param d1 The first derivative of the spline at query_t.
     * @param d2 The second derivative of the spline at query_t.
     */
    void CubicSpline::eval(double query_t, double &val, double &d1, double &d2) const {
        size_t idx = 0;
        if (query_t >= t_.back()) {
            idx = t_.size() - 2;
        } else {
            auto it = std::upper_bound(t_.begin(), t_.end(), query_t);
            idx = (it == t_.begin()) ? 0 : static_cast<size_t>(std::distance(t_.begin(), it) - 1);
            idx = std::min(idx, t_.size() - 2);
        }
        const double dt = query_t - t_[idx];
        val = a_[idx] + b_[idx] * dt + c_[idx] * dt * dt + d_[idx] * dt * dt * dt;
        d1  = b_[idx] + 2.0 * c_[idx] * dt + 3.0 * d_[idx] * dt * dt;
        d2  = 2.0 * c_[idx] + 6.0 * d_[idx] * dt;
    }

    /**
     * @brief Fits a periodic cubic spline to the given knots and values.
     * @param knots The knot points.
     * @param y The corresponding values.
     */
    void PeriodicCubicSpline::fit(const std::vector<double> &knots, const std::vector<double> &y) {
        const size_t n = knots.size();
        t_ = knots;
        a_ = y;
        b_.assign(n, 0.0);
        c_.assign(n, 0.0);
        d_.assign(n, 0.0);

        if (n < 3) {
            return;
        }
        
        std::vector<double> h(n);
        for (size_t i = 0; i < n - 1; ++i) {
            h[i] = std::max(t_[i + 1] - t_[i], 1e-6);
        }

        std::vector<double> lower(n,0.0), diag(n,0.0), upper(n,0.0), rhs(n,0.0);
        for (size_t i = 0; i < n - 1; ++i) {
            const size_t prev = (i + n - 1) % n;
            const size_t next = (i + 1) % n;
            lower[i] = h[i];
            diag[i] = 2.0 * (h[prev] + h[i]);
            upper[i] = h[i];
            rhs[i] = 6.0 * ((a_[next] - a_[i]) / h[i] - (a_[i] - a_[prev]) / h[prev]);
        }

        const double gamma = -diag[0];
        diag[0] -= gamma;
        diag[n - 1] -= (h[n - 1] * h[n - 1]) / gamma;

        std::vector<double> M(n);
        for (size_t i = 0; i < n; ++i) {
            const size_t next = (i + 1) % n;
            c_[i] = 0.5 * M[i];
            d_[i] = (M[next] - M[i]) / (6.0 * h[i]);
            b_[i] = (a_[next] - a_[i]) / h[i] - (h[i] * (2.0 * M[i] + M[next])) / 6.0;
        }
    }

    /**
     * @brief Evaluates the periodic cubic spline at a given query point.
     * @param query_t The query point (parameter value).
     * @param val The output value of the spline at query_t.
     * @param d1 The first derivative of the spline at query_t.
     * @param d2 The second derivative of the spline at query_t.
     */
    void PeriodicCubicSpline::eval(double query_t, double &val, double &d1, double &d2) const {
        const double total_t = t_.back();
        double wrapped_t = std::fmod(query_t, total_t);
        if (wrapped_t < 0.0) wrapped_t += total_t;

        auto it = std::upper_bound(t_.begin(), t_.end(), wrapped_t);
        size_t idx = (it == t_.begin()) ? 0 : static_cast<size_t>(std::distance(t_.begin(), it) - 1);
        idx = std::min(idx, a_.size() - 1);

        const double dt = query_t - t_[idx];
        val = a_[idx] + b_[idx] * dt + c_[idx] * dt * dt + d_[idx] * dt * dt * dt;
        d1  = b_[idx] + 2.0 * c_[idx] * dt + 3.0 * d_[idx] * dt * dt;
        d2  = 2.0 * c_[idx] + 6.0 * d_[idx] * dt;
    }

    /**
     * @brief Smooths a closed path using a simple averaging method.
     * @param pts The input points of the closed path.
     * @param passes The number of smoothing passes to apply.
     * @param weight The weight for averaging (0.0 to 1.0).
     * @return A new vector of smoothed points.
     */
    std::vector<Vector2> smooth_closed_waypoints(const std::vector<Vector2>& pts, int passes, double weight) {
        const size_t n = pts.size();
        if (n < 4 || passes <= 0) return pts;

        std::vector<Vector2> curr = pts;
        std::vector<Vector2> next(n);
        for (int p = 0; p < passes; ++p) {
            for (size_t i = 0; i < n; ++i) {
                const size_t prev = (i + n - 1) % n;
                const size_t nxt  = (i + 1) % n;
                const Vector2 avg    = (curr[prev] + curr[nxt]) * 0.5;
                next[i]           = curr[i] * (1.0 - weight) + avg * weight;
            }
            curr = next;
        }
        return curr;
    }

    /**
     * @brief Resamples a closed path based on arc length.
     * @param dense_loop The input dense path samples.
     * @param step The desired step size for resampling.
     * @return A new vector of resampled path samples.
     */
    std::vector<PathSample> resample_closed_arc_length(
        const std::vector<PathSample> &dense_loop, double step) {
        if (dense_loop.size() < 3 || step <= 1e-4) return dense_loop;

        const double total_length = dense_loop.back().distance;
        const size_t num_pts = std::max<size_t>(static_cast<size_t>(std::floor(total_length / step)), 4);
        const double exact_step = total_length / static_cast<double>(num_pts);

        std::vector<PathSample> uniform;
        uniform.reserve(num_pts);

        size_t seg = 0;
        for (size_t i = 0; i < num_pts; ++i) {
            const double target_s = static_cast<double>(i) * exact_step;
            while (seg + 2 < dense_loop.size() && dense_loop[seg + 1].distance < target_s) {
                ++seg;
            }

            const double s0 = dense_loop[seg].distance;
            const double s1 = dense_loop[seg + 1].distance;
            const double alpha = (s1 > s0 + 1e-9) ? ((target_s - s0) / (s1 - s0)) : 0.0;

            const auto &p0 = dense_loop[seg];
            const auto &p1 = dense_loop[seg + 1];

            // Shortest angular interpolation for yaw
            double dyaw = p1.yaw - p0.yaw;
            while (dyaw > M_PI) dyaw -= 2.0 * M_PI;
            while (dyaw < -M_PI) dyaw += 2.0 * M_PI;

            PathSample sample;
            sample.distance  = target_s;
            sample.x         = p0.x + alpha * (p1.x - p0.x);
            sample.y         = p0.y + alpha * (p1.y - p0.y);
            sample.curvature = p0.curvature + alpha * (p1.curvature - p0.curvature);
            sample.yaw       = p0.yaw + alpha * dyaw;
            uniform.push_back(sample);
        }

        return uniform;
    }

    /**
     * @brief Computes a closed-loop velocity profile for a path, given constraints on maximum velocity, lateral acceleration, and longitudinal acceleration/deceleration.
     * @param loop The input path samples.
     * @param v_min The minimum allowable velocity.
     * @param v_max The maximum allowable velocity.
     * @param a_lat_max The maximum lateral acceleration.
     * @param a_long_accel The maximum longitudinal acceleration.
     * @param a_long_decel The maximum longitudinal deceleration.
     */
    void compute_closed_velocity_profile(
        std::vector<PathSample> &loop,
        double v_min,
        double v_max,
        double a_lat_max,
        double a_long_accel,
        double a_long_decel) {
        const size_t n = loop.size();
        if (n < 2) return;

        // 1. Lateral grip limit at each point: v = sqrt(a_lat_max / |curvature|)
        for (size_t i = 0; i < n; ++i) {
            const double kappa = std::abs(loop[i].curvature);
            const double v_lat = (kappa < 1e-4) ? v_max : std::sqrt(a_lat_max / kappa);
            loop[i].velocity = std::clamp(v_lat, v_min, v_max);
        }

        // 2. Forward pass (acceleration limit with friction circle), run twice to propagate across start/finish
        for (int pass = 0; pass < 2; ++pass) {
            for (size_t i = 0; i < n; ++i) {
                const size_t next = (i + 1) % n;
                const double ds = std::hypot(loop[next].x - loop[i].x, loop[next].y - loop[i].y);
                const double a_lat_used = loop[i].velocity * loop[i].velocity * std::abs(loop[i].curvature);
                const double lat_ratio = std::min(1.0, a_lat_used / std::max(a_lat_max, 1e-3));
                const double a_avail = a_long_accel * std::sqrt(std::max(0.0, 1.0 - lat_ratio * lat_ratio));

                const double v_reachable = std::sqrt(loop[i].velocity * loop[i].velocity + 2.0 * a_avail * ds);
                loop[next].velocity = std::min(loop[next].velocity, v_reachable);
            }
        }

        // 3. Backward pass (braking limit with friction circle), run twice to propagate braking zones across wrap-around
        for (int pass = 0; pass < 2; ++pass) {
            for (size_t step = 0; step < n; ++step) {
                const size_t i = (n - 1 - step);
                const size_t next = (i + 1) % n;
                const double ds = std::hypot(loop[next].x - loop[i].x, loop[next].y - loop[i].y);
                const double a_lat_used = loop[next].velocity * loop[next].velocity * std::abs(loop[next].curvature);
                const double lat_ratio = std::min(1.0, a_lat_used / std::max(a_lat_max, 1e-3));
                const double a_avail = a_long_decel * std::sqrt(std::max(0.0, 1.0 - lat_ratio * lat_ratio));

                const double v_brake = std::sqrt(loop[next].velocity * loop[next].velocity + 2.0 * a_avail * ds);
                loop[i].velocity = std::min(loop[i].velocity, v_brake);
            }
        }
    }
}