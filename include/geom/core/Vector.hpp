#ifndef GEOM_CORE_VECTOR_HPP
#define GEOM_CORE_VECTOR_HPP

#include <array>
#include <initializer_list>
#include <type_traits>
#include <cassert>
#include <cmath>
#include <algorithm>
#include "geom/core/Coordinate.hpp"

namespace geom {

template <typename T, std::size_t N>
class Vector {
    static_assert(std::is_arithmetic<T>::value, "T must be an arithmetic type");
    static_assert(N > 0, "N must be greater than 0");

public:
    using value_type = coord_t<T>;
    using storage_type = std::array<value_type, N>;
    using iterator = typename storage_type::iterator;
    using const_iterator = typename storage_type::const_iterator;

    Vector() {
        for (auto& e : data_) {
            e = value_type{};
        }
    }

    explicit Vector(const std::array<T, N>& arr) {
        for (std::size_t i = 0; i < N; ++i) {
            data_[i] = value_type(arr[i]);
        }
    }

    Vector(std::initializer_list<T> il) {
        assert(il.size() == N);
        auto it = il.begin();
        for (std::size_t i = 0; i < N; ++i) {
            data_[i] = value_type(*it++);
        }
    }

    Vector(const Vector& p2, const Vector& p1) {
        for (std::size_t i = 0; i < N; ++i) {
            data_[i] = value_type(static_cast<T>(p2.data_[i].value - p1.data_[i].value));
        }
    }

    iterator begin() { return data_.begin(); }
    iterator end() { return data_.end(); }
    const_iterator begin() const { return data_.begin(); }
    const_iterator end() const { return data_.end(); }
    const_iterator cbegin() const { return data_.cbegin(); }
    const_iterator cend() const { return data_.cend(); }

    value_type& operator[](std::size_t idx) {
        assert(idx < N);
        return data_[idx];
    }

    const value_type& operator[](std::size_t idx) const {
        assert(idx < N);
        return data_[idx];
    }

    Vector& operator+=(const Vector& other) {
        for (std::size_t i = 0; i < N; ++i) {
            data_[i] += other.data_[i];
        }

        return *this;
    }

    Vector& operator-=(const Vector& other) {
        for (std::size_t i = 0; i < N; ++i) {
            data_[i] -= other.data_[i];
        }

        return *this;
    }

    Vector operator+(const Vector& other) const {
        Vector r = *this;
        r += other;
        return r;
    }

    Vector operator-(const Vector& other) const {
        Vector r = *this;
        r -= other;
        return r;
    }

    Vector operator-() const {
        Vector r;
        for (std::size_t i = 0; i < N; ++i) {
            r.data_[i] = value_type(-data_[i].value);
        }

        return r;
    }

    Vector& operator*=(T s) {
        for (auto& e : data_) {
            e *= s;
        }

        return *this;
    }

    Vector& operator/=(T s) {
        assert(s != 0);
        for (auto& e : data_) {
            e /= s;
        }

        return *this;
    }

    Vector operator*(T s) const {
        Vector r = *this;
        r *= s;
        return r;
    }

    Vector operator/(T s) const {
        Vector r = *this;
        r /= s;
        return r;
    }

    bool operator==(const Vector& other) const {
        for (std::size_t i = 0; i < N; ++i) {
            if (data_[i] != other.data_[i]) {
                return false;
            }
        }

        return true;
    }

    bool operator!=(const Vector& other) const { 
        return !(*this == other); 
    }

    T dot(const Vector& other) const {
        T r = T{};
        for (std::size_t i = 0; i < N; ++i) {
            r += static_cast<T>(data_[i].value * other.data_[i].value);
        }

        return r;
    }

    template <std::size_t M = N>
    typename std::enable_if<M == 2, T>::type cross(const Vector& other) const {
        return static_cast<T>(data_[0].value * other.data_[1].value - data_[1].value * other.data_[0].value);
    }

    template <std::size_t M = N>
    typename std::enable_if<M == 3, T>::type cross(const Vector& other) const {
        T i = static_cast<T>(data_[1].value * other.data_[2].value - data_[2].value * other.data_[1].value);
        T j = static_cast<T>(data_[2].value * other.data_[0].value - data_[0].value * other.data_[2].value);
        T k = static_cast<T>(data_[0].value * other.data_[1].value - data_[1].value * other.data_[0].value);
        return static_cast<T>(std::sqrt(static_cast<double>(i*i + j*j + k*k)));
    }

    double length() const {
        return std::sqrt(static_cast<double>(dot(*this)));
    }

    double angle_between(const Vector& other) const {
        double len1 = length();
        double len2 = other.length();
        if (len1 == 0.0 || len2 == 0.0) {
            return 0.0;
        }

        double c = static_cast<double>(dot(other)) / (len1 * len2);
        c = std::max(-1.0, std::min(1.0, c));

        return std::acos(c);
    }

    Vector project_onto(const Vector& other) const {
        T d = dot(other);
        T o2 = other.dot(other);
        if (o2 == 0) {
            return Vector{};
        }

        return other * (d / o2);
    }

    bool parallel(const Vector& other) const {
        bool this_zero = true;
        bool other_zero = true;

        for (std::size_t i = 0; i < N; ++i) {
            if (std::fabs(static_cast<double>(data_[i].value)) > value_type::TOLERANCE) {
                this_zero = false;
            }
            if (std::fabs(static_cast<double>(other.data_[i].value)) > value_type::TOLERANCE) {
                other_zero = false;
            }
        }

        if (this_zero || other_zero) {
            return true;
        }

        if (N == 1) {
            return data_[0] == other.data_[0];
        }

        double ratio = 0.0;
        bool ratio_set = false;
        for (std::size_t i = 0; i < N; ++i) {
            if (std::fabs(static_cast<double>(other.data_[i].value)) > value_type::TOLERANCE) {
                ratio = static_cast<double>(data_[i].value) / static_cast<double>(other.data_[i].value);
                ratio_set = true;
                break;
            }
        }

        if (!ratio_set) {
            return false;
        }

        for (std::size_t i = 0; i < N; ++i) {
            double a = static_cast<double>(data_[i].value);
            double b = static_cast<double>(other.data_[i].value);

            if (std::fabs(b) > value_type::TOLERANCE) {
                double r = a / b;
                if (std::fabs(r - ratio) > value_type::TOLERANCE) {
                    return false;
                }
            }
            else if (std::fabs(a) > value_type::TOLERANCE) {
                return false;
            }
        }

        return true;
    }

private:
    storage_type data_{};
};

template <typename T, std::size_t N>
Vector<T, N> operator*(T s, const Vector<T, N>& v) {
    return v * s;
}

} 

#endif
