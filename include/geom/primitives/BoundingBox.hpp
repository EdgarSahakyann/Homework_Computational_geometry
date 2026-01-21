#ifndef GEOM_PRIMITIVES_BOUNDINGBOX_HPP
#define GEOM_PRIMITIVES_BOUNDINGBOX_HPP

#include "geom/core/Point.hpp"
#include <type_traits>
#include <algorithm>
#include <limits>

namespace geom {

template <typename T, std::size_t N>
class BoundingBox {
    static_assert(std::is_arithmetic<T>::value, "T must be an arithmetic type");
    static_assert(N > 0, "N must be greater than 0");

public:
    using point_t = Point<T, N>;
    using coord_type = coord_t<T>;

    BoundingBox() {
        reset();
    }

    void reset() {
        T hi = std::numeric_limits<T>::has_infinity ? std::numeric_limits<T>::infinity() : std::numeric_limits<T>::max();
        T lo = std::numeric_limits<T>::has_infinity ? -std::numeric_limits<T>::infinity() : std::numeric_limits<T>::lowest();
        for (std::size_t i = 0; i < N; ++i) {
            min_[i] = coord_type(hi);
            max_[i] = coord_type(lo);
        }
    }

    void expand(const point_t& p) {
        for (std::size_t i = 0; i < N; ++i) {
            min_[i] = std::min(min_[i], p[i]);
            max_[i] = std::max(max_[i], p[i]);
        }
    }

    void expand(const BoundingBox& other) {
        for (std::size_t i = 0; i < N; ++i) {
            min_[i] = std::min(min_[i], other.min_[i]);
            max_[i] = std::max(max_[i], other.max_[i]);
        }
    }

    const point_t& min() const { return min_; }
    const point_t& max() const { return max_; }

    bool empty() const {
        for (std::size_t i = 0; i < N; ++i) {
            if (min_[i] > max_[i]) {
                return true;
            }
        }

        return false;
    }

    bool contains(const point_t& p) const {
        for (std::size_t i = 0; i < N; ++i) {
            if (p[i] < min_[i] || p[i] > max_[i]) {
                return false;
            }
        }

        return true;
    }

    bool intersects(const BoundingBox& other) const {
        for (std::size_t i = 0; i < N; ++i) {
            if (max_[i] < other.min_[i] || min_[i] > other.max_[i]) {
                return false;
            }
        }

        return true;
    }

    point_t center() const {
        point_t c;
        for (std::size_t i = 0; i < N; ++i) {
            c[i] = (min_[i] + max_[i]) * T(0.5);
        }

        return c;
    }

    point_t size() const {
        point_t s;
        for (std::size_t i = 0; i < N; ++i) {
            s[i] = max_[i] - min_[i];
        }

        return s;
    }

private:
    point_t min_{};
    point_t max_{};
};

template <typename T>
using BoundingBox2D = BoundingBox<T, 2>;

} 

#endif
