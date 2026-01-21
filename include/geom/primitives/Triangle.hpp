#ifndef GEOM_PRIMITIVES_TRIANGLE_HPP
#define GEOM_PRIMITIVES_TRIANGLE_HPP

#include "geom/core/Point.hpp"
#include "geom/primitives/Segment.hpp"
#include <cmath>
#include <algorithm>
#include <array>

namespace geom {

template <typename T, std::size_t N = 2>
struct Triangle {
    static_assert(N == 2, "Triangle only supports 2D");

    using point_t = Point<T, N>;
    static constexpr double TOLERANCE = 1e-9;

    point_t vertices[3];

    Triangle() = default;

    Triangle(const point_t& a, const point_t& b, const point_t& c) {
        vertices[0] = a;
        vertices[1] = b;
        vertices[2] = c;
    }

    T area() const {
        double ax = static_cast<double>(vertices[0][0]);
        double ay = static_cast<double>(vertices[0][1]);
        double bx = static_cast<double>(vertices[1][0]);
        double by = static_cast<double>(vertices[1][1]);
        double cx = static_cast<double>(vertices[2][0]);
        double cy = static_cast<double>(vertices[2][1]);
        double a2 = 0.5 * ((bx - ax) * (cy - ay) - (cx - ax) * (by - ay));
        return static_cast<T>(a2);
    }

    T area_abs() const {
        T a = area();
        return a < T(0) ? T(0) - a : a;
    }

    bool is_ccw() const {
        return area() > T(0);
    }

    bool is_degenerate() const {
        return std::fabs(static_cast<double>(area())) <= TOLERANCE;
    }

    point_t centroid() const {
        T cx = (static_cast<T>(vertices[0][0]) + static_cast<T>(vertices[1][0]) + static_cast<T>(vertices[2][0])) / T(3);
        T cy = (static_cast<T>(vertices[0][1]) + static_cast<T>(vertices[1][1]) + static_cast<T>(vertices[2][1])) / T(3);
        return point_t{cx, cy};
    }

    T perimeter() const {
        auto dist = [](const point_t& a, const point_t& b) -> double {
            double dx = static_cast<double>(b[0]) - static_cast<double>(a[0]);
            double dy = static_cast<double>(b[1]) - static_cast<double>(a[1]);
            return std::sqrt(dx * dx + dy * dy);
        };

        double p = dist(vertices[0], vertices[1]) + dist(vertices[1], vertices[2]) + dist(vertices[2], vertices[0]);
        return static_cast<T>(p);
    }

    point_t circumcenter() const {
        const point_t& A = vertices[0];
        const point_t& B = vertices[1];
        const point_t& C = vertices[2];

        double ax = static_cast<double>(A[0]);
        double ay = static_cast<double>(A[1]);
        double bx = static_cast<double>(B[0]);
        double by = static_cast<double>(B[1]);
        double cx = static_cast<double>(C[0]);
        double cy = static_cast<double>(C[1]);

        double D = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
        if (std::fabs(D) < TOLERANCE) {
            return centroid();
        }

        double ax2_ay2 = ax * ax + ay * ay;
        double bx2_by2 = bx * bx + by * by;
        double cx2_cy2 = cx * cx + cy * cy;

        double ux = (ax2_ay2 * (by - cy) + bx2_by2 * (cy - ay) + cx2_cy2 * (ay - by)) / D;
        double uy = (ax2_ay2 * (cx - bx) + bx2_by2 * (ax - cx) + cx2_cy2 * (bx - ax)) / D;

        return point_t{static_cast<T>(ux), static_cast<T>(uy)};
    }

    T circumradius_squared() const {
        auto c = circumcenter();
        double dx = static_cast<double>(vertices[0][0]) - static_cast<double>(c[0]);
        double dy = static_cast<double>(vertices[0][1]) - static_cast<double>(c[1]);
        return static_cast<T>(dx * dx + dy * dy);
    }

    bool circumcircle_contains(const point_t& p) const {
        auto c = circumcenter();
        double dx = static_cast<double>(p[0]) - static_cast<double>(c[0]);
        double dy = static_cast<double>(p[1]) - static_cast<double>(c[1]);
        double d2 = dx * dx + dy * dy;
        double r2 = static_cast<double>(circumradius_squared());
        return d2 <= r2 + TOLERANCE;
    }

    bool contains(const point_t& p) const {
        auto sgn_local = [](double x) -> int {
            if (std::fabs(x) <= TOLERANCE) return 0;
            return x > 0.0 ? 1 : -1;
        };

        auto orient_local = [](const point_t& a, const point_t& b, const point_t& c) -> double {
            double ax = static_cast<double>(a[0]);
            double ay = static_cast<double>(a[1]);
            double bx = static_cast<double>(b[0]);
            double by = static_cast<double>(b[1]);
            double cx = static_cast<double>(c[0]);
            double cy = static_cast<double>(c[1]);
            return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
        };

        int s1 = sgn_local(orient_local(vertices[0], vertices[1], p));
        int s2 = sgn_local(orient_local(vertices[1], vertices[2], p));
        int s3 = sgn_local(orient_local(vertices[2], vertices[0], p));

        bool has_pos = (s1 > 0) || (s2 > 0) || (s3 > 0);
        bool has_neg = (s1 < 0) || (s2 < 0) || (s3 < 0);

        return !(has_pos && has_neg);
    }

    Segment<T, N> edge(std::size_t i) const {
        std::size_t a = i % 3;
        std::size_t b = (i + 1) % 3;
        return Segment<T, N>(vertices[a], vertices[b]);
    }

    point_t opposite_vertex(std::size_t edge_idx) const {
        return vertices[(edge_idx + 2) % 3];
    }

    bool operator==(const Triangle& other) const {
        auto key = [](const point_t& p) {
            return std::pair<double, double>(static_cast<double>(p[0]), static_cast<double>(p[1]));
        };
        auto lessp = [&](const point_t& a, const point_t& b) {
            auto ka = key(a);
            auto kb = key(b);
            if (ka.first != kb.first) return ka.first < kb.first;
            return ka.second < kb.second;
        };

        std::array<point_t, 3> a{vertices[0], vertices[1], vertices[2]};
        std::array<point_t, 3> b{other.vertices[0], other.vertices[1], other.vertices[2]};
        std::sort(a.begin(), a.end(), lessp);
        std::sort(b.begin(), b.end(), lessp);

        return a[0] == b[0] && a[1] == b[1] && a[2] == b[2];
    }

    bool shares_edge(const Triangle& other) const {
        int shared = 0;
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                if (vertices[i] == other.vertices[j]) {
                    ++shared;
                    break;
                }
            }
        }
        return shared >= 2;
    }

    bool shared_edge(const Triangle& other, Segment<T, N>& out) const {
        std::array<point_t, 2> shared{};
        int cnt = 0;

        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                if (vertices[i] == other.vertices[j]) {
                    if (cnt < 2) {
                        shared[cnt] = vertices[i];
                    }
                    ++cnt;
                    break;
                }
            }
        }

        if (cnt >= 2) {
            out = Segment<T, N>(shared[0], shared[1]);
            return true;
        }

        return false;
    }
};

template <typename T>
using Triangle2D = Triangle<T, 2>;

} 

#endif
