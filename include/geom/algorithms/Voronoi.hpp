#ifndef GEOM_ALGORITHMS_VORONOI_HPP
#define GEOM_ALGORITHMS_VORONOI_HPP

#include "geom/core/Point.hpp"
#include "geom/primitives/Edge.hpp"
#include "geom/primitives/Polygon.hpp"
#include "geom/primitives/BoundingBox.hpp"
#include "geom/algorithms/Delaunay.hpp"
#include "geom/algorithms/Intersections.hpp"
#include <vector>
#include <unordered_map>
#include <algorithm>
#include <cmath>

namespace geom {

template <typename T>
class Voronoi {
public:
    using point_t = Point<T, 2>;
    using edge_t = Edge<T, 2>;
    using polygon_t = Polygon<T, 2>;
    using delaunay_t = Delaunay<T>;
    static constexpr double TOLERANCE = 1e-9;

    struct Cell {
        point_t site;
        std::vector<point_t> vertices;
        std::vector<std::size_t> neighbor_cells;
        bool is_bounded = true;
    };

    Voronoi() = default;

    explicit Voronoi(const std::vector<point_t>& sites) {
        compute(sites);
    }

    explicit Voronoi(const delaunay_t& delaunay) {
        compute(delaunay);
    }

    void compute(const std::vector<point_t>& sites) {
        clear();
        delaunay_.triangulate(sites);
        build_from_delaunay_();
    }

    void compute(const delaunay_t& delaunay) {
        clear();
        delaunay_ = delaunay;
        build_from_delaunay_();
    }

    const std::vector<Cell>& cells() const { return cells_; }
    const std::vector<edge_t>& edges() const { return edges_; }
    const std::vector<point_t>& vertices() const { return vertices_; }
    std::size_t cell_count() const { return cells_.size(); }

    std::size_t locate(const point_t& p) const {
        if (cells_.empty()) {
            return std::size_t(-1);
        }

        std::size_t best = 0;
        double best_d2 = algo::distance2<T>(cells_[0].site, p);

        for (std::size_t i = 1; i < cells_.size(); ++i) {
            double d2 = algo::distance2<T>(cells_[i].site, p);
            if (d2 < best_d2) {
                best_d2 = d2;
                best = i;
            }
        }

        return best;
    }

    const Cell* cell_for_site(const point_t& site) const {
        for (const auto& c : cells_) {
            if (c.site == site) {
                return &c;
            }
        }

        return nullptr;
    }

    std::vector<point_t> nearest_neighbors(const point_t& p, std::size_t k) const {
        std::vector<std::pair<double, point_t>> tmp;
        tmp.reserve(cells_.size());

        for (const auto& c : cells_) {
            tmp.emplace_back(algo::distance2<T>(c.site, p), c.site);
        }

        std::sort(tmp.begin(), tmp.end(), [](const auto& a, const auto& b) {
            return a.first < b.first;
        });

        std::vector<point_t> out;
        for (std::size_t i = 0; i < tmp.size() && i < k; ++i) {
            out.push_back(tmp[i].second);
        }

        return out;
    }

    std::vector<polygon_t> cell_polygons() const {
        std::vector<polygon_t> polys;
        polys.reserve(cells_.size());

        for (const auto& c : cells_) {
            if (!c.is_bounded || c.vertices.size() < 3) {
                polys.emplace_back();
            }
            else {
                polygon_t p(c.vertices);
                polys.push_back(p);
            }
        }

        return polys;
    }

    const delaunay_t& delaunay() const { return delaunay_; }

    void clear() {
        delaunay_.clear();
        cells_.clear();
        edges_.clear();
        vertices_.clear();
    }

private:
    struct EdgeKey {
        std::size_t a = 0;
        std::size_t b = 0;

        bool operator==(const EdgeKey& other) const {
            return a == other.a && b == other.b;
        }
    };

    struct EdgeKeyHash {
        std::size_t operator()(const EdgeKey& k) const {
            return std::hash<std::size_t>{}(k.a) ^ (std::hash<std::size_t>{}(k.b) << 1);
        }
    };

    static EdgeKey key_(std::size_t i, std::size_t j) {
        if (i < j) return {i, j};
        return {j, i};
    }

    void build_from_delaunay_() {
        const auto& pts = delaunay_.points();
        const auto& tris = delaunay_.triangles();

        if (pts.empty()) {
            return;
        }

        cells_.clear();
        cells_.resize(pts.size());
        for (std::size_t i = 0; i < pts.size(); ++i) {
            cells_[i].site = pts[i];
        }

        vertices_.clear();
        vertices_.reserve(tris.size());
        for (const auto& t : tris) {
            vertices_.push_back(t.circumcenter());
        }

        std::vector<std::vector<std::size_t>> tri_adj(pts.size());
        for (std::size_t ti = 0; ti < tris.size(); ++ti) {
            for (int vi = 0; vi < 3; ++vi) {
                std::size_t idx = find_point_index_(pts, tris[ti].vertices[vi]);
                if (idx != std::size_t(-1)) {
                    tri_adj[idx].push_back(ti);
                }
            }
        }

        auto hull = delaunay_.convex_hull();
        std::vector<bool> on_hull(pts.size(), false);
        for (const auto& hp : hull) {
            std::size_t idx = find_point_index_(pts, hp);
            if (idx != std::size_t(-1)) {
                on_hull[idx] = true;
            }
        }

        for (std::size_t i = 0; i < cells_.size(); ++i) {
            auto& cell = cells_[i];
            cell.is_bounded = !on_hull[i];

            std::vector<point_t> cell_vertices;
            cell_vertices.reserve(tri_adj[i].size());
            for (auto tidx : tri_adj[i]) {
                cell_vertices.push_back(vertices_[tidx]);
            }

            if (cell_vertices.size() >= 3) {
                order_ccw_(cell.site, cell_vertices);
            }
            cell.vertices = cell_vertices;
        }

        build_neighbors_();
        build_edges_();
    }

    static std::size_t find_point_index_(const std::vector<point_t>& pts, const point_t& p) {
        for (std::size_t i = 0; i < pts.size(); ++i) {
            if (pts[i] == p) {
                return i;
            }
        }
        return std::size_t(-1);
    }

    static void order_ccw_(const point_t& center, std::vector<point_t>& verts) {
        std::sort(verts.begin(), verts.end(), [&](const point_t& a, const point_t& b) {
            double ax = static_cast<double>(a[0]) - static_cast<double>(center[0]);
            double ay = static_cast<double>(a[1]) - static_cast<double>(center[1]);
            double bx = static_cast<double>(b[0]) - static_cast<double>(center[0]);
            double by = static_cast<double>(b[1]) - static_cast<double>(center[1]);
            return std::atan2(ay, ax) < std::atan2(by, bx);
        });
    }

    void build_neighbors_() {
        const auto& pts = delaunay_.points();
        const auto& tris = delaunay_.triangles();

        std::unordered_map<EdgeKey, std::vector<std::size_t>, EdgeKeyHash> edge_to_sites;

        for (const auto& t : tris) {
            std::array<std::size_t, 3> idx{};
            for (int i = 0; i < 3; ++i) {
                idx[i] = find_point_index_(pts, t.vertices[i]);
            }

            for (int e = 0; e < 3; ++e) {
                std::size_t a = idx[e];
                std::size_t b = idx[(e + 1) % 3];
                if (a == std::size_t(-1) || b == std::size_t(-1)) {
                    continue;
                }
                edge_to_sites[key_(a, b)].push_back(idx[(e + 2) % 3]);
            }
        }

        for (auto& c : cells_) {
            c.neighbor_cells.clear();
        }

        std::unordered_map<EdgeKey, std::pair<std::size_t, std::size_t>, EdgeKeyHash> edge_sites;
        for (const auto& t : tris) {
            std::array<std::size_t, 3> idx{};
            for (int i = 0; i < 3; ++i) {
                idx[i] = find_point_index_(pts, t.vertices[i]);
            }
            for (int e = 0; e < 3; ++e) {
                std::size_t a = idx[e];
                std::size_t b = idx[(e + 1) % 3];
                if (a == std::size_t(-1) || b == std::size_t(-1)) {
                    continue;
                }
                EdgeKey k = key_(a, b);
                edge_sites[k] = {k.a, k.b};
            }
        }

        for (const auto& kv : edge_sites) {
            std::size_t a = kv.second.first;
            std::size_t b = kv.second.second;
            if (a < cells_.size() && b < cells_.size()) {
                cells_[a].neighbor_cells.push_back(b);
                cells_[b].neighbor_cells.push_back(a);
            }
        }

        for (auto& c : cells_) {
            std::sort(c.neighbor_cells.begin(), c.neighbor_cells.end());
            c.neighbor_cells.erase(std::unique(c.neighbor_cells.begin(), c.neighbor_cells.end()), c.neighbor_cells.end());
        }
    }

    void build_edges_() {
        const auto& pts = delaunay_.points();
        const auto& tris = delaunay_.triangles();

        edges_.clear();
        if (tris.empty()) {
            return;
        }

        struct TriEdgeRef {
            std::size_t tri = 0;
            int e = 0;
        };

        std::unordered_map<EdgeKey, std::vector<TriEdgeRef>, EdgeKeyHash> edge_to_tris;

        for (std::size_t ti = 0; ti < tris.size(); ++ti) {
            const auto& t = tris[ti];
            std::array<std::size_t, 3> idx{};
            for (int i = 0; i < 3; ++i) {
                idx[i] = find_point_index_(pts, t.vertices[i]);
            }

            for (int e = 0; e < 3; ++e) {
                std::size_t a = idx[e];
                std::size_t b = idx[(e + 1) % 3];
                if (a == std::size_t(-1) || b == std::size_t(-1)) {
                    continue;
                }
                edge_to_tris[key_(a, b)].push_back({ti, e});
            }
        }

        for (const auto& kv : edge_to_tris) {
            const auto& refs = kv.second;
            if (refs.size() == 2) {
                point_t v1 = vertices_[refs[0].tri];
                point_t v2 = vertices_[refs[1].tri];
                edges_.emplace_back(v1, v2);
            }
            else if (refs.size() == 1) {
                const auto& ref = refs[0];
                const auto& t = tris[ref.tri];

                std::size_t a_idx = kv.first.a;
                std::size_t b_idx = kv.first.b;
                point_t a = pts[a_idx];
                point_t b = pts[b_idx];
                point_t c = t.opposite_vertex(ref.e);

                point_t mid{(static_cast<T>(a[0]) + static_cast<T>(b[0])) / 2, (static_cast<T>(a[1]) + static_cast<T>(b[1])) / 2};
                double dx = static_cast<double>(b[0]) - static_cast<double>(a[0]);
                double dy = static_cast<double>(b[1]) - static_cast<double>(a[1]);

                double px = -dy;
                double py = dx;

                double to_cx = static_cast<double>(c[0]) - static_cast<double>(mid[0]);
                double to_cy = static_cast<double>(c[1]) - static_cast<double>(mid[1]);

                if (px * to_cx + py * to_cy > 0.0) {
                    px = -px;
                    py = -py;
                }

                point_t origin = vertices_[ref.tri];
                point_t dir{static_cast<T>(px), static_cast<T>(py)};
                edges_.push_back(edge_t::infinite(origin, dir));
            }
        }
    }

private:
    delaunay_t delaunay_;
    std::vector<Cell> cells_;
    std::vector<edge_t> edges_;
    std::vector<point_t> vertices_;
};

template <typename T>
using Voronoi2D = Voronoi<T>;

} 

#endif
