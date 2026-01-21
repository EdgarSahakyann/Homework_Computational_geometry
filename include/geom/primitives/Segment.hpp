#ifndef GEOM_PRIMITIVES_SEGMENT_HPP
#define GEOM_PRIMITIVES_SEGMENT_HPP

#include "geom/core/Point.hpp"

namespace geom {

template <typename T, std::size_t N>
struct Segment {
    using point_t = Point<T, N>;

    point_t p1_;
    point_t p2_;

    Segment() = default;
    Segment(const point_t& a, const point_t& b) : p1_(a), p2_(b) {}
};

} 

#endif
