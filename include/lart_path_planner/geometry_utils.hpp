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
    };

    using Triangle = std::array<size_t, 3>;
    using Edge = std::pair<size_t, size_t>;

    std::vector<Triangle> triangulate(const std::vector<Vector2>& points);

    class CubicSpline {
    public:
        void fit(const std::vector<double>& x, const std::vector<double>& y);
        void eval(double query_t, double &val, double &d1, double &d2) const;
    
    private:
        std::vector<double> t_;
        std::vector<double> a_;
        std::vector<double> b_;
        std::vector<double> c_;
        std::vector<double> d_;
    };
}