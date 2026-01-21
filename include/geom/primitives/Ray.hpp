#ifndef GEOM_PRIMITIVES_RAY_HPP
#define GEOM_PRIMITIVES_RAY_HPP

#include "geom/core/Point.hpp"

namespace geom {

template <typename T, std::size_t N>
struct Ray {
    using point_t = Point<T, N>;

    point_t p1_;
    point_t p2_;

    Ray() = default;
    Ray(const point_t& a, const point_t& b) : p1_(a), p2_(b) {}
};

} 

#endif
