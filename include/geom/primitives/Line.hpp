#ifndef GEOM_PRIMITIVES_LINE_HPP
#define GEOM_PRIMITIVES_LINE_HPP

#include "geom/core/Point.hpp"

namespace geom {

template <typename T, std::size_t N>
struct Line {
    using point_t = Point<T, N>;

    point_t p1_;
    point_t p2_;

    Line() = default;
    Line(const point_t& a, const point_t& b) : p1_(a), p2_(b) {}
};

} 

#endif
