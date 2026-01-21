#ifndef GEOM_PRIMITIVES_POLYGON_HPP
#define GEOM_PRIMITIVES_POLYGON_HPP

#include "geom/core/Point.hpp"
#include "geom/primitives/Segment.hpp"
#include "geom/primitives/BoundingBox.hpp"
#include <vector>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <type_traits>

namespace geom {

template <typename T, std::size_t N>
class Polygon {
    static_assert(N == 2, "Polygon only supports 2D");
    static_assert(std::is_arithmetic<T>::value, "T must be an arithmetic type");

public:
    using point_t = Point<T, N>;
    using segment_t = Segment<T, N>;
    using bbox_t = BoundingBox<T, N>;
    using coord_type = coord_t<T>;

    Polygon() = default;

    explicit Polygon(const std::vector<point_t>& pts) : data_(pts) {
        box_dirty_ = true;
    }

    bbox_t boundingBox() const {
        if (box_dirty_) {
            box_.reset();
            for (const auto& p : data_) {
                box_.expand(p);
            }
            box_dirty_ = false;
        }

        return box_;
    }

    point_t& operator[](std::size_t i) { return data_[i]; }
    const point_t& operator[](std::size_t i) const { return data_[i]; }

    point_t& at(std::size_t i) {
        box_dirty_ = true;
        return data_.at(i);
    }

    const point_t& at(std::size_t i) const {
        return data_.at(i);
    }

    bool empty() const { return data_.empty(); }
    std::size_t size() const { return data_.size(); }

    void clear() {
        data_.clear();
        box_dirty_ = true;
    }

    const std::vector<point_t>& vertices() const { return data_; }

    std::vector<segment_t> edges() const {
        std::vector<segment_t> e;
        if (data_.size() < 2) {
            return e;
        }

        e.reserve(data_.size());
        for (std::size_t i = 0; i < data_.size(); ++i) {
            e.emplace_back(data_[i], data_[(i + 1) % data_.size()]);
        }

        return e;
    }

    void push_back(const point_t& p) {
        data_.push_back(p);
        box_dirty_ = true;
    }

    void insert(std::size_t index, const point_t& p) {
        assert(index <= data_.size());
        data_.insert(data_.begin() + index, p);
        box_dirty_ = true;
    }

    coord_type signed_area2() const {
        coord_type s = coord_type(0);
        if (data_.size() < 3) {
            return s;
        }

        for (std::size_t i = 0; i < data_.size(); ++i) {
            const auto& a = data_[i];
            const auto& b = data_[(i + 1) % data_.size()];
            s += a[0] * b[1] - b[0] * a[1];
        }

        return s;
    }

    coord_type area() const {
        coord_type s = signed_area2();
        if (s < coord_type(0)) {
            s = coord_type(0) - s;
        }

        return s * T(0.5);
    }

    double perimeter() const {
        if (data_.size() < 2) {
            return 0.0;
        }

        double len = 0.0;
        for (std::size_t i = 0; i < data_.size(); ++i) {
            len += (data_[(i + 1) % data_.size()] - data_[i]).length();
        }

        return len;
    }

    bool isClockwise() const {
        return signed_area2() < coord_type(0);
    }

    void makeCounterClockwise() {
        if (isClockwise()) {
            std::reverse(data_.begin(), data_.end());
            box_dirty_ = true;
        }
    }

    bool contains(const point_t& p) const {
        if (data_.size() < 3) {
            return false;
        }

        bool inside = false;
        double px = static_cast<double>(p[0]);
        double py = static_cast<double>(p[1]);

        for (std::size_t i = 0, j = data_.size() - 1; i < data_.size(); j = i++) {
            double ax = static_cast<double>(data_[i][0]);
            double ay = static_cast<double>(data_[i][1]);
            double bx = static_cast<double>(data_[j][0]);
            double by = static_cast<double>(data_[j][1]);

            bool cond = ((ay > py) != (by > py));
            if (cond) {
                double t = (py - ay) / (by - ay);
                double x = ax + t * (bx - ax);
                if (px < x) {
                    inside = !inside;
                }
            }
        }

        return inside;
    }

    bool isConvex() const {
        if (data_.size() < 4) {
            return true;
        }

        int sign = 0;
        for (std::size_t i = 0; i < data_.size(); ++i) {
            const auto& a = data_[i];
            const auto& b = data_[(i + 1) % data_.size()];
            const auto& c = data_[(i + 2) % data_.size()];

            double abx = static_cast<double>(b[0]) - static_cast<double>(a[0]);
            double aby = static_cast<double>(b[1]) - static_cast<double>(a[1]);
            double bcx = static_cast<double>(c[0]) - static_cast<double>(b[0]);
            double bcy = static_cast<double>(c[1]) - static_cast<double>(b[1]);

            double cr = abx * bcy - aby * bcx;
            if (std::fabs(cr) <= coord_type::TOLERANCE) {
                continue;
            }

            int s = (cr > 0.0) ? 1 : -1;
            if (sign == 0) {
                sign = s;
            }
            else if (sign != s) {
                return false;
            }
        }

        return true;
    }

    bool isSimple() const {
        if (data_.size() < 4) {
            return true;
        }

        for (std::size_t i = 0; i < data_.size(); ++i) {
            segment_t s1(data_[i], data_[(i + 1) % data_.size()]);
            for (std::size_t j = i + 1; j < data_.size(); ++j) {
                std::size_t i2 = (i + 1) % data_.size();
                std::size_t j2 = (j + 1) % data_.size();

                if (i == j || i == j2 || i2 == j || i2 == j2) {
                    continue;
                }

                segment_t s2(data_[j], data_[j2]);
                if (segments_intersect(s1, s2)) {
                    return false;
                }
            }
        }

        return true;
    }

private:
    static double orient(const point_t& a, const point_t& b, const point_t& c) {
        double ax = static_cast<double>(a[0]);
        double ay = static_cast<double>(a[1]);
        double bx = static_cast<double>(b[0]);
        double by = static_cast<double>(b[1]);
        double cx = static_cast<double>(c[0]);
        double cy = static_cast<double>(c[1]);
        return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    }

    static bool on_segment(const point_t& a, const point_t& b, const point_t& p) {
        double px = static_cast<double>(p[0]);
        double py = static_cast<double>(p[1]);
        double ax = static_cast<double>(a[0]);
        double ay = static_cast<double>(a[1]);
        double bx = static_cast<double>(b[0]);
        double by = static_cast<double>(b[1]);

        return px >= std::min(ax, bx) - coord_type::TOLERANCE &&
               px <= std::max(ax, bx) + coord_type::TOLERANCE &&
               py >= std::min(ay, by) - coord_type::TOLERANCE &&
               py <= std::max(ay, by) + coord_type::TOLERANCE;
    }

    static bool segments_intersect(const segment_t& s1, const segment_t& s2) {
        const auto& a = s1.p1_;
        const auto& b = s1.p2_;
        const auto& c = s2.p1_;
        const auto& d = s2.p2_;

        double o1 = orient(a, b, c);
        double o2 = orient(a, b, d);
        double o3 = orient(c, d, a);
        double o4 = orient(c, d, b);

        auto sgn = [](double x) -> int {
            if (std::fabs(x) <= coord_type::TOLERANCE) return 0;
            return x > 0.0 ? 1 : -1;
        };

        int s1o = sgn(o1);
        int s2o = sgn(o2);
        int s3o = sgn(o3);
        int s4o = sgn(o4);

        if (s1o != s2o && s3o != s4o) {
            return true;
        }

        if (s1o == 0 && on_segment(a, b, c)) return true;
        if (s2o == 0 && on_segment(a, b, d)) return true;
        if (s3o == 0 && on_segment(c, d, a)) return true;
        if (s4o == 0 && on_segment(c, d, b)) return true;

        return false;
    }

private:
    std::vector<point_t> data_;
    mutable bbox_t box_{};
    mutable bool box_dirty_ = true;
};

} 

#endif
