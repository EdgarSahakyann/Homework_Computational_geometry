#ifndef GEOM_ALGORITHMS_INTERSECTIONS_HPP
#define GEOM_ALGORITHMS_INTERSECTIONS_HPP

#include "geom/core/Point.hpp"
#include "geom/primitives/Segment.hpp"
#include "geom/primitives/Line.hpp"
#include "geom/primitives/Ray.hpp"
#include "geom/primitives/BoundingBox.hpp"
#include <cmath>
#include <algorithm>

namespace geom {
namespace algo {

template <typename T>
int sgn(double x) {
    if (std::fabs(x) <= coord_t<T>::TOLERANCE) {
        return 0;
    }
    return x > 0.0 ? 1 : -1;
}

template <typename T>
double orient(const Point<T, 2>& a, const Point<T, 2>& b, const Point<T, 2>& c) {
    double ax = static_cast<double>(a[0]);
    double ay = static_cast<double>(a[1]);
    double bx = static_cast<double>(b[0]);
    double by = static_cast<double>(b[1]);
    double cx = static_cast<double>(c[0]);
    double cy = static_cast<double>(c[1]);
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
}

template <typename T>
bool on_segment(const Point<T, 2>& a, const Point<T, 2>& b, const Point<T, 2>& p) {
    double px = static_cast<double>(p[0]);
    double py = static_cast<double>(p[1]);
    double ax = static_cast<double>(a[0]);
    double ay = static_cast<double>(a[1]);
    double bx = static_cast<double>(b[0]);
    double by = static_cast<double>(b[1]);

    return px >= std::min(ax, bx) - coord_t<T>::TOLERANCE &&
           px <= std::max(ax, bx) + coord_t<T>::TOLERANCE &&
           py >= std::min(ay, by) - coord_t<T>::TOLERANCE &&
           py <= std::max(ay, by) + coord_t<T>::TOLERANCE;
}

template <typename T>
bool intersects(const Segment<T, 2>& s1, const Segment<T, 2>& s2) {
    const auto& a = s1.p1_;
    const auto& b = s1.p2_;
    const auto& c = s2.p1_;
    const auto& d = s2.p2_;

    double o1 = orient<T>(a, b, c);
    double o2 = orient<T>(a, b, d);
    double o3 = orient<T>(c, d, a);
    double o4 = orient<T>(c, d, b);

    int s1o = sgn<T>(o1);
    int s2o = sgn<T>(o2);
    int s3o = sgn<T>(o3);
    int s4o = sgn<T>(o4);

    if (s1o != s2o && s3o != s4o) {
        return true;
    }

    if (s1o == 0 && on_segment<T>(a, b, c)) return true;
    if (s2o == 0 && on_segment<T>(a, b, d)) return true;
    if (s3o == 0 && on_segment<T>(c, d, a)) return true;
    if (s4o == 0 && on_segment<T>(c, d, b)) return true;

    return false;
}

template <typename T>
bool intersection_point(const Line<T, 2>& l1, const Line<T, 2>& l2, Point<T, 2>& out) {
    double x1 = static_cast<double>(l1.p1_[0]);
    double y1 = static_cast<double>(l1.p1_[1]);
    double x2 = static_cast<double>(l1.p2_[0]);
    double y2 = static_cast<double>(l1.p2_[1]);

    double x3 = static_cast<double>(l2.p1_[0]);
    double y3 = static_cast<double>(l2.p1_[1]);
    double x4 = static_cast<double>(l2.p2_[0]);
    double y4 = static_cast<double>(l2.p2_[1]);

    double den = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);
    if (std::fabs(den) <= coord_t<T>::TOLERANCE) {
        return false;
    }

    double px = ((x1*y2 - y1*x2) * (x3 - x4) - (x1 - x2) * (x3*y4 - y3*x4)) / den;
    double py = ((x1*y2 - y1*x2) * (y3 - y4) - (y1 - y2) * (x3*y4 - y3*x4)) / den;

    out = Point<T, 2>{static_cast<T>(px), static_cast<T>(py)};
    return true;
}

template <typename T>
bool intersects(const BoundingBox<T, 2>& a, const BoundingBox<T, 2>& b) {
    return a.intersects(b);
}

template <typename T>
double distance2(const Point<T, 2>& a, const Point<T, 2>& b) {
    double dx = static_cast<double>(a[0]) - static_cast<double>(b[0]);
    double dy = static_cast<double>(a[1]) - static_cast<double>(b[1]);
    return dx * dx + dy * dy;
}

} 
} 

#endif
