#ifndef GEOM_ALGORITHMS_DELAUNAY_HPP
#define GEOM_ALGORITHMS_DELAUNAY_HPP

#include "geom/core/Point.hpp"
#include "geom/primitives/Triangle.hpp"
#include "geom/algorithms/Intersections.hpp"
#include <vector>
#include <algorithm>
#include <cmath>

namespace geom {

template <typename T>
class Delaunay {
public:
    using point_t = Point<T, 2>;
    using triangle_t = Triangle<T, 2>;

    Delaunay() = default;

    explicit Delaunay(const std::vector<point_t>& pts) {
        triangulate(pts);
    }

    void clear() {
        points_.clear();
        triangles_.clear();
    }

    void triangulate(const std::vector<point_t>& pts) {
        clear();
        points_ = pts;
        normalize_points_();
        build_naive_();
    }

    const std::vector<point_t>& points() const { return points_; }
    const std::vector<triangle_t>& triangles() const { return triangles_; }

    std::vector<point_t> convex_hull() const {
        std::vector<point_t> p = points_;
        if (p.size() <= 1) {
            return p;
        }

        auto lessp = [](const point_t& a, const point_t& b) {
            double ax = static_cast<double>(a[0]);
            double ay = static_cast<double>(a[1]);
            double bx = static_cast<double>(b[0]);
            double by = static_cast<double>(b[1]);
            if (ax != bx) return ax < bx;
            return ay < by;
        };

        std::sort(p.begin(), p.end(), lessp);

        auto samep = [](const point_t& a, const point_t& b) {
            return algo::distance2<T>(a, b) <= coord_t<T>::TOLERANCE * coord_t<T>::TOLERANCE;
        };
        p.erase(std::unique(p.begin(), p.end(), samep), p.end());

        std::vector<point_t> h;
        h.reserve(p.size() * 2);

        for (const auto& pt : p) {
            while (h.size() >= 2) {
                std::size_t n = h.size();
                if (algo::orient<T>(h[n - 2], h[n - 1], pt) <= coord_t<T>::TOLERANCE) {
                    h.pop_back();
                }
                else {
                    break;
                }
            }
            h.push_back(pt);
        }

        std::size_t lower_size = h.size();
        for (std::size_t i = p.size(); i-- > 0;) {
            const auto& pt = p[i];
            while (h.size() > lower_size) {
                std::size_t n = h.size();
                if (algo::orient<T>(h[n - 2], h[n - 1], pt) <= coord_t<T>::TOLERANCE) {
                    h.pop_back();
                }
                else {
                    break;
                }
            }
            h.push_back(pt);
        }

        if (!h.empty()) {
            h.pop_back();
        }

        return h;
    }

private:
    void normalize_points_() {
        auto lessp = [](const point_t& a, const point_t& b) {
            double ax = static_cast<double>(a[0]);
            double ay = static_cast<double>(a[1]);
            double bx = static_cast<double>(b[0]);
            double by = static_cast<double>(b[1]);
            if (ax != bx) return ax < bx;
            return ay < by;
        };

        std::sort(points_.begin(), points_.end(), lessp);

        auto samep = [](const point_t& a, const point_t& b) {
            return algo::distance2<T>(a, b) <= coord_t<T>::TOLERANCE * coord_t<T>::TOLERANCE;
        };

        points_.erase(std::unique(points_.begin(), points_.end(), samep), points_.end());
    }

    void build_naive_() {
        if (points_.size() < 3) {
            return;
        }

        triangles_.clear();

        for (std::size_t i = 0; i < points_.size(); ++i) {
            for (std::size_t j = i + 1; j < points_.size(); ++j) {
                for (std::size_t k = j + 1; k < points_.size(); ++k) {
                    triangle_t t(points_[i], points_[j], points_[k]);
                    if (t.is_degenerate()) {
                        continue;
                    }

                    if (!t.is_ccw()) {
                        t = triangle_t(points_[i], points_[k], points_[j]);
                    }

                    auto c = t.circumcenter();
                    double r2 = static_cast<double>(t.circumradius_squared());
                    bool ok = true;

                    for (std::size_t m = 0; m < points_.size(); ++m) {
                        if (m == i || m == j || m == k) {
                            continue;
                        }

                        double d2 = algo::distance2<T>(points_[m], c);
                        if (d2 < r2 - coord_t<T>::TOLERANCE) {
                            ok = false;
                            break;
                        }
                    }

                    if (ok) {
                        triangles_.push_back(t);
                    }
                }
            }
        }
    }

private:
    std::vector<point_t> points_;
    std::vector<triangle_t> triangles_;
};

} 

#endif
