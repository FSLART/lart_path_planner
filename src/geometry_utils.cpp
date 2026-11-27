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
}