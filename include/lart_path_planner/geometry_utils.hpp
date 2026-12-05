#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace lart_path_planner {
    
    struct Vector2{
        double x{0.0};
        double y{0.0};

        Vector2 operator+(const Vector2& other) const {
            return {x + other.x, y + other.y};
        }
        Vector2 operator-(const Vector2& other) const {
            return {x - other.x, y - other.y};
        }
        Vector2 operator*(double scalar) const {
            return {x * scalar, y * scalar};
        }
        double dot(const Vector2& other) const {
            return x * other.x + y * other.y;
        }
        double norm() const {
            return std::sqrt(x * x + y * y);
        }
    };

    struct PathSample {
        double distance;
        double x;
        double y;
        double curvature;
        double yaw;
        double velocity;
    };

    using Triangle = std::array<size_t, 3>;
    using Edge = std::pair<size_t, size_t>;

    std::vector<Triangle> triangulate(const std::vector<Vector2>& points);

    /*
     * @brief A class for representing a cubic spline.
     */
    class CubicSpline {
    public:
        void fit(const std::vector<double>& knots, const std::vector<double>& y);
        void eval(double query_t, double &val, double &d1, double &d2) const;
    
    private:
        std::vector<double> t_;
        std::vector<double> a_;
        std::vector<double> b_;
        std::vector<double> c_;
        std::vector<double> d_;
    };

    /*
     * @brief A class for representing a periodic cubic spline.
     */
    class PeriodicCubicSpline {
    public: 
        void fit(const std::vector<double>& knots, const std::vector<double>& y);
        void eval(double query_t, double &val, double &d1, double &d2) const;
    private:
        std::vector<double> t_;
        std::vector<double> a_;
        std::vector<double> b_;
        std::vector<double> c_;
        std::vector<double> d_;
    };

    std::vector<Vector2> smooth_closed_waypoints(const std::vector<Vector2>& points, int passes, double weight = 0.25);

    std::vector<PathSample> resample_closed_arc_length(const std::vector<PathSample>& dense_samples, double step);

    /*  Computes a closed-loop velocity profile for a path, given constraints on maximum velocity, lateral acceleration, and longitudinal acceleration/deceleration. */
    void compute_closed_velocity_profile(
        std::vector<PathSample>& samples,
        double max_velocity,
        double min_velocity,
        double max_lat_accel,
        double max_long_accel,
        double max_long_decel
    );
}