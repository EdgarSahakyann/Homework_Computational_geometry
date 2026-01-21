#include <iostream>
#include <vector>
#include "geom/Geom.hpp"

int main() {
    using T = double;
    using P = geom::Point<T, 2>;

    std::vector<P> pts = {
        {0.0, 0.0},
        {1.0, 0.0},
        {0.0, 1.0},
        {1.0, 1.0},
        {0.4, 0.6}
    };

    geom::Delaunay<T> d(pts);
    std::cout << "points: " << d.points().size() << "\n";
    std::cout << "triangles: " << d.triangles().size() << "\n";
    std::cout << "hull: " << d.convex_hull().size() << "\n";

    geom::Voronoi<T> v(d);
    std::cout << "cells: " << v.cell_count() << "\n";
    std::cout << "edges: " << v.edges().size() << "\n";
    std::cout << "vertices: " << v.vertices().size() << "\n";

    geom::Polygon<T, 2> poly({{0.0,0.0},{2.0,0.0},{2.0,2.0},{0.0,2.0}});
    std::cout << "poly area: " << static_cast<double>(poly.area()) << "\n";
    std::cout << "contains(1,1): " << poly.contains(P{1.0, 1.0}) << "\n";
    std::cout << "convex: " << poly.isConvex() << "\n";

    geom::Segment<T, 2> s1(P{0.0,0.0}, P{2.0,2.0});
    geom::Segment<T, 2> s2(P{0.0,2.0}, P{2.0,0.0});
    std::cout << "segments intersect: " << geom::algo::intersects<T>(s1, s2) << "\n";

    return 0;
}