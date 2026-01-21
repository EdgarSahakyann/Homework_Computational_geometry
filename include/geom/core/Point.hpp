#ifndef GEOM_CORE_POINT_HPP
#define GEOM_CORE_POINT_HPP

#include "geom/core/Vector.hpp"

namespace geom {

template <typename T, std::size_t N>
using Point = Vector<T, N>;

} 

#endif
