#ifndef GEOM_CORE_COORDINATE_HPP
#define GEOM_CORE_COORDINATE_HPP

#include <type_traits>
#include <ostream>
#include <cmath>

namespace geom {

template <typename T>
struct coord_t {
    static_assert(std::is_arithmetic<T>::value, "T must be an arithmetic type");

    T value{};
    static constexpr double TOLERANCE = 1e-9;

    coord_t() = default;
    coord_t(T v) : value(v) {}

    operator T() const { return value; }

    coord_t& operator+=(coord_t other) {
        value += other.value;
        return *this;
    }

    coord_t& operator-=(coord_t other) {
        value -= other.value;
        return *this;
    }

    coord_t& operator*=(coord_t other) {
        value *= other.value;
        return *this;
    }

    coord_t& operator/=(coord_t other) {
        value /= other.value;
        return *this;
    }

    coord_t& operator+=(T s) {
        value += s;
        return *this;
    }

    coord_t& operator-=(T s) {
        value -= s;
        return *this;
    }

    coord_t& operator*=(T s) {
        value *= s;
        return *this;
    }

    coord_t& operator/=(T s) {
        value /= s;
        return *this;
    }

    friend coord_t operator+(coord_t a, coord_t b) { return a += b; }
    friend coord_t operator-(coord_t a, coord_t b) { return a -= b; }
    friend coord_t operator*(coord_t a, coord_t b) { return a *= b; }
    friend coord_t operator/(coord_t a, coord_t b) { return a /= b; }

    friend coord_t operator+(coord_t a, T s) { return a += s; }
    friend coord_t operator-(coord_t a, T s) { return a -= s; }
    friend coord_t operator*(coord_t a, T s) { return a *= s; }
    friend coord_t operator/(coord_t a, T s) { return a /= s; }

    friend coord_t operator+(T s, coord_t a) { return coord_t(s) + a; }
    friend coord_t operator-(T s, coord_t a) { return coord_t(s) - a; }
    friend coord_t operator*(T s, coord_t a) { return coord_t(s) * a; }
    friend coord_t operator/(T s, coord_t a) { return coord_t(s) / a; }

    friend bool operator==(coord_t a, coord_t b) {
        if (std::is_floating_point<T>::value) {
            return std::fabs(static_cast<double>(a.value) - static_cast<double>(b.value)) < TOLERANCE;
        }
        else {
            return a.value == b.value;
        }
    }

    friend bool operator!=(coord_t a, coord_t b) { return !(a == b); }

    friend bool operator<(coord_t a, coord_t b) {
        if (std::is_floating_point<T>::value) {
            return static_cast<double>(a.value) < static_cast<double>(b.value) - TOLERANCE;
        }
        else {
            return a.value < b.value;
        }
    }

    friend bool operator<=(coord_t a, coord_t b) { return (a < b) || (a == b); }
    friend bool operator>(coord_t a, coord_t b) { return b < a; }
    friend bool operator>=(coord_t a, coord_t b) { return (a > b) || (a == b); }
};

template <typename T>
std::ostream& operator<<(std::ostream& os, const coord_t<T>& c) {
    return os << c.value;
}

template <typename T>
double absd(const coord_t<T>& c) {
    return std::fabs(static_cast<double>(c.value));
}

} 

#endif
