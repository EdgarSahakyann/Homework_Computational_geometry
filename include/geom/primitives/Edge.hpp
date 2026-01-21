#ifndef GEOM_PRIMITIVES_EDGE_HPP
#define GEOM_PRIMITIVES_EDGE_HPP

#include "geom/core/Point.hpp"
#include "geom/core/Vector.hpp"
#include "geom/primitives/Line.hpp"
#include <cmath>
#include <functional>
#include <limits>

namespace geom {

template <typename T, std::size_t N = 2>
struct Edge {
    static_assert(N == 2, "Edge only supports 2D");

    using point_t = Point<T, N>;
    using vector_t = Vector<T, N>;
    static constexpr double TOLERANCE = 1e-9;

    point_t p1_{};
    point_t p2_{};
    bool is_infinite = false;
    point_t direction_{};

    Edge() = default;

    Edge(const point_t& a, const point_t& b) : p1_(a), p2_(b), is_infinite(false), direction_{} {}

    static Edge infinite(const point_t& origin, const point_t& direction) {
        Edge e;
        e.p1_ = origin;
        e.p2_ = origin;
        e.is_infinite = true;
        e.direction_ = direction;
        return e;
    }

    T length_squared() const {
        if (is_infinite) {
            return std::numeric_limits<T>::max();
        }

        T dx = static_cast<T>(p2_[0]) - static_cast<T>(p1_[0]);
        T dy = static_cast<T>(p2_[1]) - static_cast<T>(p1_[1]);
        return dx * dx + dy * dy;
    }

    double length() const {
        if (is_infinite) {
            return std::numeric_limits<double>::infinity();
        }

        return std::sqrt(static_cast<double>(length_squared()));
    }

    point_t midpoint() const {
        T mx = (static_cast<T>(p1_[0]) + static_cast<T>(p2_[0])) / 2;
        T my = (static_cast<T>(p1_[1]) + static_cast<T>(p2_[1])) / 2;
        return point_t{mx, my};
    }

    vector_t direction_vector() const {
        if (is_infinite) {
            double dx = static_cast<double>(direction_[0]);
            double dy = static_cast<double>(direction_[1]);
            double len = std::sqrt(dx * dx + dy * dy);
            if (len < TOLERANCE) {
                return vector_t{T(1), T(0)};
            }
            return vector_t{static_cast<T>(dx / len), static_cast<T>(dy / len)};
        }

        double dx = static_cast<double>(p2_[0]) - static_cast<double>(p1_[0]);
        double dy = static_cast<double>(p2_[1]) - static_cast<double>(p1_[1]);
        double len = std::sqrt(dx * dx + dy * dy);
        if (len < TOLERANCE) {
            return vector_t{T(0), T(0)};
        }
        return vector_t{static_cast<T>(dx / len), static_cast<T>(dy / len)};
    }

    Line<T, N> perpendicular_bisector() const {
        point_t m = midpoint();
        T dx = static_cast<T>(p2_[0]) - static_cast<T>(p1_[0]);
        T dy = static_cast<T>(p2_[1]) - static_cast<T>(p1_[1]);
        point_t q{static_cast<T>(m[0]) - dy, static_cast<T>(m[1]) + dx};
        return Line<T, N>(m, q);
    }

    bool contains(const point_t& p) const {
        if (is_infinite) {
            T dx = static_cast<T>(p[0]) - static_cast<T>(p1_[0]);
            T dy = static_cast<T>(p[1]) - static_cast<T>(p1_[1]);
            T cross = dx * static_cast<T>(direction_[1]) - dy * static_cast<T>(direction_[0]);
            if (std::fabs(static_cast<double>(cross)) > TOLERANCE) {
                return false;
            }
            T dot = dx * static_cast<T>(direction_[0]) + dy * static_cast<T>(direction_[1]);
            return dot >= 0;
        }

        T dx = static_cast<T>(p2_[0]) - static_cast<T>(p1_[0]);
        T dy = static_cast<T>(p2_[1]) - static_cast<T>(p1_[1]);
        T px = static_cast<T>(p[0]) - static_cast<T>(p1_[0]);
        T py = static_cast<T>(p[1]) - static_cast<T>(p1_[1]);

        T cross = dx * py - dy * px;
        if (std::fabs(static_cast<double>(cross)) > TOLERANCE) {
            return false;
        }

        T dot = dx * px + dy * py;
        T len2 = dx * dx + dy * dy;
        return dot >= 0 && dot <= len2;
    }

    bool operator==(const Edge& other) const {
        if (is_infinite != other.is_infinite) {
            return false;
        }

        if (is_infinite) {
            return p1_ == other.p1_ && direction_ == other.direction_;
        }

        return (p1_ == other.p1_ && p2_ == other.p2_) || (p1_ == other.p2_ && p2_ == other.p1_);
    }

    bool operator!=(const Edge& other) const {
        return !(*this == other);
    }

    std::size_t hash() const {
        auto point_hash = [](const point_t& p) {
            std::size_t h1 = std::hash<double>{}(static_cast<double>(p[0]));
            std::size_t h2 = std::hash<double>{}(static_cast<double>(p[1]));
            return h1 ^ (h2 << 1);
        };

        std::size_t h1 = point_hash(p1_);
        std::size_t h2 = point_hash(p2_);
        return h1 ^ h2;
    }
};

template <typename T>
using Edge2D = Edge<T, 2>;

template <typename T, std::size_t N>
struct EdgeHash {
    std::size_t operator()(const Edge<T, N>& e) const {
        return e.hash();
    }
};

} 

#endif
