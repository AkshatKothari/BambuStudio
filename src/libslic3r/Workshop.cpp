#include "Workshop.hpp"

#include "ClipperUtils.hpp"
#include "Exception.hpp"
#include "Log.hpp"
#include "MeshBoolean.hpp"
#include "OpenVDBUtils.hpp"
#include "PaintReproject.hpp"
#include "QuadricEdgeCollapse.hpp"
#include "Tesselate.hpp"
#include "Triangulation.hpp"

#include <openvdb/tools/Composite.h>

#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <queue>
#include <set>
#include <unordered_map>

namespace Slic3r {
namespace Workshop {

namespace {

// How far solids stick out of the surface they are cut from, so that no two faces are "almost" coplanar.
constexpr double OVERSHOOT = 0.02;

struct VertexHash
{
    size_t operator()(const Vec3f &v) const
    {
        size_t h = 0;
        for (int i = 0; i < 3; ++i) {
            const float c = v[i] == 0.f ? 0.f : v[i]; // -0 == 0
            h ^= std::hash<float>()(c) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
        }
        return h;
    }
};
using VertexIndex = std::unordered_map<Vec3f, int, VertexHash>;

uint64_t edge_key(int a, int b) { return (uint64_t(uint32_t(a)) << 32) | uint32_t(b); }

Vec3d facet_normal(const indexed_triangle_set &its, const stl_triangle_vertex_indices &f)
{
    const Vec3d a = its.vertices[f[0]].cast<double>();
    const Vec3d n = (its.vertices[f[1]].cast<double>() - a).cross(its.vertices[f[2]].cast<double>() - a);
    const double l = n.norm();
    return l > 1e-14 ? Vec3d(n / l) : Vec3d(Vec3d::Zero());
}

void add_direction(std::vector<Vec3d> &dirs, const Vec3d &n)
{
    if (n.squaredNorm() < 0.5)
        return;
    for (const Vec3d &d : dirs)
        if (d.dot(n) > 0.99995)
            return;
    dirs.push_back(n);
}

// Minimum norm least squares solution of rows * x = rhs, ignoring badly determined directions.
Vec3d solve_offset(const std::vector<Vec3d> &rows, const std::vector<double> &rhs)
{
    Eigen::MatrixXd A(rows.size(), 3);
    Eigen::VectorXd b(rhs.size());
    for (size_t i = 0; i < rows.size(); ++i) {
        A.row(i) = rows[i].transpose();
        b(i)     = rhs[i];
    }
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeThinU | Eigen::ComputeThinV);
    svd.setThreshold(0.12);
    return svd.solve(b);
}

TriangleMesh to_mesh(const indexed_triangle_set &its) { return TriangleMesh(its); }

// Returns an empty mesh if the result is empty, throws if the operation failed.
indexed_triangle_set boolean(const indexed_triangle_set &a, const indexed_triangle_set &b, const char *op)
{
    bool                      failed = false;
    std::vector<TriangleMesh> result;
    MeshBoolean::make_boolean(to_mesh(a), to_mesh(b), result, op, nullptr, nullptr, [&failed]() { failed = true; });
    if (failed)
        throw Slic3r::RuntimeError("The model could not be cut. It may have holes or overlapping faces; repair it and try again.");
    indexed_triangle_set out;
    for (const TriangleMesh &m : result)
        its_merge(out, m.its);
    // Drop numerical dust: closed crumbs far too small to print.
    std::vector<indexed_triangle_set> split = its_split(out);
    if (split.size() > 1) {
        out.clear();
        for (const indexed_triangle_set &part : split)
            if (std::abs(its_volume(part)) > 1e-3f)
                its_merge(out, part);
    } else if (std::abs(its_volume(out)) <= 1e-3f)
        out.clear();
    return out;
}

} // namespace

// ---------------------------------------------------------------- line cut

std::vector<indexed_triangle_set> make_stroke_cutters(const std::vector<Stroke> &strokes, const BoundingBoxf &view_in,
                                                      const UnprojectFn &unproject, double gap)
{
    // Clipper works on integers.
    constexpr double SCALE = 1. / SCALING_FACTOR;
    const Vec2d  origin = view_in.center();
    auto to_int = [&origin](const Vec2d &p) { return Point(coord_t(std::round((p.x() - origin.x()) * SCALE)), coord_t(std::round((p.y() - origin.y()) * SCALE))); };
    auto to_mm  = [&origin](const Vec2d &p) { return Vec2d(p.x() / SCALE + origin.x(), p.y() / SCALE + origin.y()); };

    BoundingBoxf view = view_in;
    view.offset(1.);
    const double reach = 2. * (view.size().norm() + 10.);

    Polylines lines;
    for (const Stroke &stroke : strokes) {
        std::vector<Vec2d> pts;
        for (const Vec2d &p : stroke.points)
            if (pts.empty() || (p - pts.back()).norm() > 0.01)
                pts.push_back(p);
        if (pts.size() < 2)
            continue;
        const bool closed = stroke.closed && pts.size() >= 3;
        if (closed) {
            // Overlap the ends by half a segment: a seam right on a corner leaves a tiny notch there.
            const Vec2d seam = 0.5 * (pts[0] + pts[1]);
            pts.push_back(pts.front());
            pts.push_back(seam);
        } else {
            // Direction at an end is taken over a short stretch, so that a shaky last pixel does not matter.
            auto run_on = [reach](const std::vector<Vec2d> &v, bool front) {
                const Vec2d end = front ? v.front() : v.back();
                Vec2d       ref = front ? v.back() : v.front();
                for (size_t i = 1; i < v.size(); ++i) {
                    const Vec2d &q = front ? v[i] : v[v.size() - 1 - i];
                    if ((q - end).norm() >= 1.5) {
                        ref = q;
                        break;
                    }
                }
                Vec2d dir = end - ref;
                if (dir.norm() < 1e-6)
                    dir = front ? Vec2d(v[0] - v[1]) : Vec2d(v.back() - v[v.size() - 2]);
                return Vec2d(end + dir.normalized() * reach);
            };
            const Vec2d first = run_on(pts, true), last = run_on(pts, false);
            pts.insert(pts.begin(), first);
            pts.push_back(last);
        }
        Polyline pl;
        for (const Vec2d &p : pts)
            pl.points.push_back(to_int(p));
        if (!closed)
            pl.simplify(0.005 * SCALE);
        lines.push_back(std::move(pl));
    }
    if (lines.empty())
        return {};

    Polygon rect;
    rect.points = { to_int(view.min), to_int(Vec2d(view.max.x(), view.min.y())), to_int(view.max), to_int(Vec2d(view.min.x(), view.max.y())) };
    const double half_width = std::max(0.5 * gap, 0.0005) * SCALE;
    ExPolygons   regions    = diff_ex(Polygons{ rect }, offset(lines, float(half_width), ClipperLib::jtMiter, 3.));
    // Crumbs from strokes crossing themselves, too small to print.
    regions.erase(std::remove_if(regions.begin(), regions.end(), [](const ExPolygon &e) { return e.area() < 0.01 * SCALE * SCALE; }), regions.end());
    if (regions.size() < 2)
        return {};
    for (ExPolygon &region : regions) { // offsetting leaves micron sized steps
        region.contour.douglas_peucker(0.002 * SCALE);
        for (Polygon &hole : region.holes)
            hole.douglas_peucker(0.002 * SCALE);
    }
    // Biggest region last: cut_with_cutters() hands the last region whatever the others leave.
    std::sort(regions.begin(), regions.end(), [](const ExPolygon &a, const ExPolygon &b) { return a.area() < b.area(); });

    std::vector<indexed_triangle_set> cutters;
    for (const ExPolygon &region : regions) {
        indexed_triangle_set its;
        std::map<std::pair<coord_t, coord_t>, int> index;
        auto vertex = [&](const Point &p) {
            auto [it, inserted] = index.emplace(std::make_pair(p.x(), p.y()), int(its.vertices.size()));
            if (inserted) {
                const auto [n, f] = unproject(to_mm(Vec2d(double(p.x()), double(p.y()))));
                its.vertices.push_back(n.cast<float>());
                its.vertices.push_back(f.cast<float>());
            }
            return it->second;
        };
        const std::vector<Vec2d> cap = triangulate_expolygon_2d(region);
        for (size_t i = 0; i + 2 < cap.size(); i += 3) {
            int v[3];
            for (int k = 0; k < 3; ++k) // the triangulation comes back unscaled
                v[k] = vertex(Point(coord_t(std::round(cap[i + k].x() / SCALING_FACTOR)), coord_t(std::round(cap[i + k].y() / SCALING_FACTOR))));
            if (v[0] == v[1] || v[1] == v[2] || v[2] == v[0])
                continue;
            its.indices.emplace_back(v[0], v[1], v[2]);
            its.indices.emplace_back(v[0] + 1, v[2] + 1, v[1] + 1);
        }
        auto walls = [&](const Points &pts) {
            for (size_t i = 0; i < pts.size(); ++i) {
                const int a = vertex(pts[i]), b = vertex(pts[(i + 1) % pts.size()]);
                if (a == b)
                    continue;
                its.indices.emplace_back(a + 1, b + 1, b);
                its.indices.emplace_back(a + 1, b, a);
            }
        };
        walls(region.contour.points);
        for (const Polygon &hole : region.holes)
            walls(hole.points);
        if (its_volume(its) < 0.f)
            its_flip_triangles(its);
        cutters.push_back(std::move(its));
    }
    return cutters;
}

void smooth_stroke(Stroke &stroke, double spacing)
{
    if (stroke.points.size() < 3 || spacing <= 0.)
        return;
    // Resample evenly, then average neighbours a few times.
    std::vector<Vec2d> src = stroke.points, pts;
    if (stroke.closed)
        src.push_back(src.front());
    double carry = 0.;
    pts.push_back(src.front());
    for (size_t i = 1; i < src.size(); ++i) {
        const Vec2d  d = src[i] - src[i - 1];
        const double l = d.norm();
        for (double t = spacing - carry; t <= l; t += spacing)
            pts.push_back(src[i - 1] + d * (t / l));
        carry = std::fmod(carry + l, spacing);
    }
    if (!stroke.closed)
        pts.push_back(src.back());
    if (pts.size() < 5)
        return;
    const int n = int(pts.size());
    for (int pass = 0; pass < 6; ++pass) {
        std::vector<Vec2d> next = pts;
        for (int i = stroke.closed ? 0 : 1; i < (stroke.closed ? n : n - 1); ++i)
            next[i] = 0.25 * pts[(i + n - 1) % n] + 0.5 * pts[i] + 0.25 * pts[(i + 1) % n];
        pts = std::move(next);
    }
    stroke.points = std::move(pts);
}

std::vector<indexed_triangle_set> cut_with_cutters(const indexed_triangle_set &mesh, const std::vector<indexed_triangle_set> &cutters, bool keep_gap)
{
    std::vector<indexed_triangle_set> out;
    indexed_triangle_set              rest = mesh;
    for (size_t i = 0; i < cutters.size() && !rest.indices.empty(); ++i) {
        if (!keep_gap && i + 1 == cutters.size()) {
            out.push_back(std::move(rest));
            break;
        }
        indexed_triangle_set piece = boolean(rest, cutters[i], "INTERSECTION");
        if (piece.indices.empty())
            continue;
        if (!keep_gap)
            rest = boolean(rest, cutters[i], "A_NOT_B");
        out.push_back(std::move(piece));
    }
    return out;
}

// ---------------------------------------------------------------- surface patches

indexed_triangle_set make_patch_solid(const indexed_triangle_set &patch_in, const indexed_triangle_set &others,
                                      double inward, double outward, bool *reduced)
{
    // Weld by position and drop degenerate facets.
    indexed_triangle_set patch;
    {
        VertexIndex index;
        for (const auto &f : patch_in.indices) {
            stl_triangle_vertex_indices g;
            for (int k = 0; k < 3; ++k) {
                const Vec3f &v       = patch_in.vertices[f[k]];
                auto [it, inserted]  = index.emplace(v, int(patch.vertices.size()));
                if (inserted)
                    patch.vertices.push_back(v);
                g[k] = it->second;
            }
            if (g[0] != g[1] && g[1] != g[2] && g[2] != g[0])
                patch.indices.push_back(g);
        }
    }
    if (patch.indices.empty())
        return {};

    const size_t nf = patch.indices.size();
    std::vector<Vec3d> normals(nf);
    for (size_t i = 0; i < nf; ++i)
        normals[i] = facet_normal(patch, patch.indices[i]);

    // Directed edges. An edge without its opposite is on the border of the patch.
    std::unordered_map<uint64_t, std::vector<std::pair<int, int>>> edges; // -> facet, corner
    edges.reserve(nf * 3);
    for (size_t i = 0; i < nf; ++i)
        for (int k = 0; k < 3; ++k)
            edges[edge_key(patch.indices[i][k], patch.indices[i][(k + 1) % 3])].emplace_back(int(i), k);

    // Where the patch touches itself in a single point, every fan of facets gets a vertex of its own.
    std::vector<int> fan(nf * 3);
    std::iota(fan.begin(), fan.end(), 0);
    std::function<int(int)> find = [&fan](int i) { while (fan[i] != i) i = fan[i] = fan[fan[i]]; return i; };
    struct Border { int facet, corner; };
    std::vector<Border> borders;
    for (const auto &[key, list] : edges) {
        const int  a = int(key >> 32), b = int(key & 0xffffffff);
        const auto it = edges.find(edge_key(b, a));
        for (size_t n = 0; n < list.size(); ++n) {
            if (it != edges.end() && n < it->second.size()) {
                const auto [f1, c1] = list[n];
                const auto [f2, c2] = it->second[n]; // f2 has b at c2 and a at c2 + 1
                fan[find(f1 * 3 + c1)]           = find(f2 * 3 + (c2 + 1) % 3);
                fan[find(f1 * 3 + (c1 + 1) % 3)] = find(f2 * 3 + c2);
            } else
                borders.push_back({ list[n].first, list[n].second });
        }
    }
    std::vector<int>    corner_vertex(nf * 3);
    std::vector<Vec3d>  pos;
    {
        std::unordered_map<int, int> root_to_vertex;
        for (size_t c = 0; c < nf * 3; ++c) {
            auto [it, inserted] = root_to_vertex.emplace(find(int(c)), int(pos.size()));
            if (inserted)
                pos.push_back(patch.vertices[patch.indices[c / 3][c % 3]].cast<double>());
            corner_vertex[c] = it->second;
        }
    }
    const size_t nv = pos.size();

    std::vector<std::vector<Vec3d>> own(nv);
    for (size_t c = 0; c < nf * 3; ++c)
        add_direction(own[corner_vertex[c]], normals[c / 3]);

    // Faces next to the patch. The sides of the solid slide along them, and stick out a little at
    // convex edges, where the outside of the edge is air.
    std::vector<std::vector<Vec3d>> slide(nv), push(nv);
    if (!borders.empty() && !others.indices.empty()) {
        std::unordered_map<Vec3f, std::vector<std::pair<Vec3f, int>>, VertexHash> other_edges;
        for (size_t i = 0; i < others.indices.size(); ++i)
            for (int k = 0; k < 3; ++k)
                other_edges[others.vertices[others.indices[i][k]]].emplace_back(others.vertices[others.indices[i][(k + 1) % 3]], int(i) * 3 + k);
        for (const Border &b : borders) {
            const int    ca = b.facet * 3 + b.corner, cb = b.facet * 3 + (b.corner + 1) % 3;
            const Vec3f  pa = pos[corner_vertex[ca]].cast<float>(), pb = pos[corner_vertex[cb]].cast<float>();
            auto it = other_edges.find(pb);
            if (it == other_edges.end())
                continue;
            for (const auto &[to, corner] : it->second) {
                if (to != pa)
                    continue;
                const auto  &f  = others.indices[corner / 3];
                const Vec3d  n  = facet_normal(others, f);
                const double c  = n.dot(normals[b.facet]);
                if (n.squaredNorm() < 0.5 || std::abs(c) > 0.9) // smooth continuation, or folded back
                    continue;
                const Vec3d opposite = others.vertices[f[(corner % 3 + 2) % 3]].cast<double>();
                const bool  convex   = (opposite - pb.cast<double>()).dot(normals[b.facet]) < 0.;
                for (int v : { corner_vertex[ca], corner_vertex[cb] }) {
                    add_direction(slide[v], n);
                    if (convex)
                        add_direction(push[v], n);
                }
            }
        }
    }

    std::vector<Vec3d> dir(nv), side(nv, Vec3d::Zero());
    for (size_t v = 0; v < nv; ++v) {
        std::vector<Vec3d>  rows = own[v];
        std::vector<double> rhs(rows.size(), 1.);
        rows.insert(rows.end(), slide[v].begin(), slide[v].end());
        rhs.resize(rows.size(), 0.);
        dir[v] = rows.empty() ? Vec3d(Vec3d::Zero()) : solve_offset(rows, rhs);
        if (const double l = dir[v].norm(); l > 6.)
            dir[v] *= 6. / l;
        if (!push[v].empty()) {
            rows = own[v];
            rhs.assign(rows.size(), 0.);
            rows.insert(rows.end(), push[v].begin(), push[v].end());
            rhs.resize(rows.size(), OVERSHOOT);
            side[v] = solve_offset(rows, rhs);
            if (const double l = side[v].norm(); l > 6. * OVERSHOOT)
                side[v] *= 6. * OVERSHOOT / l;
        }
    }

    // Pull the offset back where facets would turn inside out.
    std::vector<double> down(nv, inward), up(nv, outward);
    bool any_reduced = false;
    for (int pass = 0; pass < 2; ++pass) {
        std::vector<double> &amount = pass == 0 ? down : up;
        const double         sign   = pass == 0 ? -1. : 1.;
        for (int iter = 0; iter < 40; ++iter) {
            std::vector<char> shrink(nv, 0);
            bool any = false;
            for (size_t i = 0; i < nf; ++i) {
                if (normals[i].squaredNorm() < 0.5)
                    continue;
                const int   *v = &corner_vertex[i * 3];
                const Vec3d  a = pos[v[0]] + sign * amount[v[0]] * dir[v[0]];
                const Vec3d  b = pos[v[1]] + sign * amount[v[1]] * dir[v[1]];
                const Vec3d  c = pos[v[2]] + sign * amount[v[2]] * dir[v[2]];
                const double before = (pos[v[1]] - pos[v[0]]).cross(pos[v[2]] - pos[v[0]]).norm();
                if ((b - a).cross(c - a).dot(normals[i]) < 1e-4 * before) {
                    any = true;
                    shrink[v[0]] = shrink[v[1]] = shrink[v[2]] = 1;
                }
            }
            if (!any)
                break;
            if (pass == 0)
                any_reduced = true;
            for (size_t v = 0; v < nv; ++v)
                if (shrink[v])
                    amount[v] *= 0.8;
        }
    }
    if (reduced)
        *reduced = any_reduced;

    indexed_triangle_set out;
    out.vertices.reserve(nv * 2);
    for (size_t v = 0; v < nv; ++v) {
        out.vertices.push_back((pos[v] + up[v] * dir[v] + side[v]).cast<float>());
        out.vertices.push_back((pos[v] - down[v] * dir[v] + side[v]).cast<float>());
    }
    out.indices.reserve(nf * 2 + borders.size() * 2);
    for (size_t i = 0; i < nf; ++i) {
        const int *v = &corner_vertex[i * 3];
        out.indices.emplace_back(v[0] * 2, v[1] * 2, v[2] * 2);
        out.indices.emplace_back(v[0] * 2 + 1, v[2] * 2 + 1, v[1] * 2 + 1);
    }
    for (const Border &b : borders) {
        const int a = corner_vertex[b.facet * 3 + b.corner] * 2, c = corner_vertex[b.facet * 3 + (b.corner + 1) % 3] * 2;
        out.indices.emplace_back(a + 1, c + 1, c);
        out.indices.emplace_back(a + 1, c, a);
    }
    return out;
}

std::vector<int> grow_facet_selection(const indexed_triangle_set &mesh, const std::vector<Vec3i> &neighbors, int facet, double max_angle_deg)
{
    std::vector<int> out;
    if (facet < 0 || facet >= int(mesh.indices.size()))
        return out;
    const double      min_cos = std::cos(max_angle_deg * M_PI / 180.);
    std::vector<char> seen(mesh.indices.size(), 0);
    std::queue<int>   queue;
    queue.push(facet);
    seen[facet] = 1;
    while (!queue.empty()) {
        const int f = queue.front();
        queue.pop();
        out.push_back(f);
        const Vec3d n = facet_normal(mesh, mesh.indices[f]);
        for (int k = 0; k < 3; ++k) {
            const int g = neighbors[f][k];
            if (g < 0 || seen[g])
                continue;
            const Vec3d m = facet_normal(mesh, mesh.indices[g]);
            if (n.squaredNorm() < 0.5 || m.squaredNorm() < 0.5 || n.dot(m) >= min_cos) {
                seen[g] = 1;
                queue.push(g);
            }
        }
    }
    return out;
}

// ---------------------------------------------------------------- color cut

ColorCut cut_colors(const indexed_triangle_set &mesh, const std::vector<ColorPatch> &patches, const indexed_triangle_set &unpainted, double depth)
{
    ColorCut out;
    out.body = mesh;
    for (size_t i = 0; i < patches.size() && !out.body.indices.empty(); ++i) {
        indexed_triangle_set others = unpainted;
        for (size_t j = 0; j < patches.size(); ++j)
            if (j != i)
                its_merge(others, patches[j].facets);
        bool reduced = false;
        const indexed_triangle_set solid = make_patch_solid(patches[i].facets, others, depth, OVERSHOOT, &reduced);
        if (solid.indices.empty())
            continue;
        out.reduced |= reduced;
        indexed_triangle_set piece = boolean(out.body, solid, "INTERSECTION");
        if (piece.indices.empty())
            continue;
        out.body = boolean(out.body, solid, "A_NOT_B");
        out.pieces.emplace_back(patches[i].extruder, std::move(piece));
    }
    return out;
}

// ---------------------------------------------------------------- acid

// Collapses edges shorter than `limit`. Works on the connectivity, so a closed mesh stays closed.
static void weld_short_edges(indexed_triangle_set &its, float limit)
{
    std::vector<int> root(its.vertices.size());
    std::iota(root.begin(), root.end(), 0);
    auto find = [&root](int i) { while (root[i] != i) i = root[i] = root[root[i]]; return i; };
    for (const auto &f : its.indices)
        for (int k = 0; k < 3; ++k) {
            const int a = find(f[k]), b = find(f[(k + 1) % 3]);
            if (a != b && (its.vertices[a] - its.vertices[b]).norm() < limit)
                root[std::max(a, b)] = std::min(a, b);
        }
    std::vector<stl_triangle_vertex_indices> kept;
    for (const auto &f : its.indices) {
        const stl_triangle_vertex_indices g(find(f[0]), find(f[1]), find(f[2]));
        if (g[0] != g[1] && g[1] != g[2] && g[2] != g[0])
            kept.push_back(g);
    }
    its.indices = std::move(kept);
    its_compactify_vertices(its);
}

// When the outline of a flat face moves, long thin facets inside it can turn over although the face itself is
// still fine. Such faces get new facets between the same outline vertices. Returns false if a
// facet that is not part of a flat face turned over, or an outline runs into itself.
static bool retriangulate_flipped(indexed_triangle_set &mesh, const std::vector<Vec3d> &normals, const std::vector<Vec3d> &moved)
{
    const size_t nf      = mesh.indices.size();
    auto         flipped = [&](size_t i, const Vec3d &n) {
        const auto &f = mesh.indices[i];
        return (moved[f[1]] - moved[f[0]]).cross(moved[f[2]] - moved[f[0]]).dot(n) <= 0.;
    };
    std::vector<int> seeds;
    for (size_t i = 0; i < nf; ++i)
        if (normals[i].squaredNorm() < 0.5 || flipped(i, normals[i]))
            seeds.push_back(int(i));
    if (seeds.empty())
        return true;

    const std::vector<Vec3i> neighbors = its_face_neighbors(mesh);
    std::vector<int>         region(nf, -1);
    std::vector<char>        drop(nf, 0);
    std::vector<stl_triangle_vertex_indices> added;
    int regions = 0;
    // Facets with a usable normal first: hair thin ones then join the flat face next to them.
    std::stable_partition(seeds.begin(), seeds.end(), [&](int i) { return normals[i].squaredNorm() > 0.5; });
    for (int seed : seeds) {
        if (region[seed] >= 0)
            continue;
        int start = seed;
        if (normals[seed].squaredNorm() < 0.5) { // start from the neighbour across the longest edge
            float longest = -1.f;
            for (int k = 0; k < 3; ++k) {
                const int g = neighbors[seed][k];
                const float l = (mesh.vertices[mesh.indices[seed][k]] - mesh.vertices[mesh.indices[seed][(k + 1) % 3]]).norm();
                if (g >= 0 && region[g] < 0 && normals[g].squaredNorm() > 0.5 && l > longest) {
                    longest = l;
                    start   = g;
                }
            }
            if (start == seed)
                return false;
        }
        const Vec3d n = normals[start], o = mesh.vertices[mesh.indices[start][0]].cast<double>();
        auto in_plane = [&](int g) {
            if (normals[g].squaredNorm() > 0.5 && normals[g].dot(n) < 0.99999)
                return false;
            for (int k = 0; k < 3; ++k)
                if (std::abs((mesh.vertices[mesh.indices[g][k]].cast<double>() - o).dot(n)) > 0.002)
                    return false;
            return true;
        };
        const int        id = regions++;
        std::vector<int> faces { start };
        region[start] = id;
        for (size_t q = 0; q < faces.size(); ++q)
            for (int k = 0; k < 3; ++k) {
                const int g = neighbors[faces[q]][k];
                if (g >= 0 && region[g] < 0 && in_plane(g)) {
                    region[g] = id;
                    faces.push_back(g);
                }
            }
        if (region[seed] != id)
            return false;
        bool any = false;
        for (int f : faces)
            any |= flipped(size_t(f), n);
        if (!any)
            continue;

        // Outline of the face, in its own plane.
        std::set<std::pair<int, int>> outline;
        for (int f : faces)
            for (int k = 0; k < 3; ++k) {
                const int a = mesh.indices[f][k], b = mesh.indices[f][(k + 1) % 3];
                if (!outline.erase({ b, a }))
                    outline.insert({ a, b });
            }
        const Vec3d u = n.unitOrthogonal(), v = n.cross(u);
        std::map<int, uint32_t> index;
        std::vector<int>        vertex;
        Points                  points;
        std::set<Point>         unique;
        Triangulation::HalfEdges edges;
        for (const auto &[a, b] : outline) {
            for (int w : { a, b })
                if (index.emplace(w, uint32_t(points.size())).second) {
                    const Vec3d d = moved[w] - o;
                    points.emplace_back(coord_t(std::round(d.dot(u) / SCALING_FACTOR)), coord_t(std::round(d.dot(v) / SCALING_FACTOR)));
                    vertex.push_back(w);
                    if (!unique.insert(points.back()).second)
                        return false;
                }
            edges.emplace_back(index[a], index[b]);
        }
        std::sort(edges.begin(), edges.end());
        Triangulation::Indices triangles;
        try {
            triangles = Triangulation::triangulate(points, edges);
        } catch (const std::exception &) {
            return false;
        }
        if (triangles.empty())
            return false;
        for (int f : faces)
            drop[f] = 1;
        for (const auto &t : triangles)
            added.emplace_back(vertex[t[0]], vertex[t[1]], vertex[t[2]]);
    }
    std::vector<stl_triangle_vertex_indices> kept;
    for (size_t i = 0; i < nf; ++i)
        if (!drop[i])
            kept.push_back(mesh.indices[i]);
    append(kept, added);
    mesh.indices = std::move(kept);
    return its_num_open_edges(mesh) == 0;
}

static bool erode_all_exact(const indexed_triangle_set &mesh_in, double amount, indexed_triangle_set &out)
{
    indexed_triangle_set mesh = mesh_in;
    its_merge_vertices(mesh);
    weld_short_edges(mesh, 0.003f);
    if (its_num_open_edges(mesh) != 0)
        return false;

    const size_t nv = mesh.vertices.size();
    std::vector<std::vector<Vec3d>> own(nv);
    std::vector<Vec3d>              normals;
    for (const auto &f : mesh.indices) {
        // Hair thin facets left by a cut have no usable normal of their own; their neighbours decide.
        const Vec3d  p0 = mesh.vertices[f[0]].cast<double>(), p1 = mesh.vertices[f[1]].cast<double>(), p2 = mesh.vertices[f[2]].cast<double>();
        const double longest = std::max({ (p1 - p0).norm(), (p2 - p1).norm(), (p0 - p2).norm() });
        const bool   sliver  = (p1 - p0).cross(p2 - p0).norm() < 0.002 * longest;
        normals.push_back(sliver ? Vec3d(Vec3d::Zero()) : facet_normal(mesh, f));
        for (int k = 0; k < 3; ++k)
            add_direction(own[f[k]], normals.back());
    }
    std::vector<Vec3d> moved(nv);
    const double max_error = std::max(0.005, 0.05 * amount);
    for (size_t v = 0; v < nv; ++v) {
        moved[v] = mesh.vertices[v].cast<double>();
        if (own[v].empty())
            continue;
        const Vec3d d = solve_offset(own[v], std::vector<double>(own[v].size(), 1.));
        for (const Vec3d &n : own[v])
            if (std::abs(n.dot(d) - 1.) * amount > max_error)
                return false;
        moved[v] -= amount * d;
    }
    if (!retriangulate_flipped(mesh, normals, moved))
        return false;
    for (size_t v = 0; v < nv; ++v)
        mesh.vertices[v] = moved[v].cast<float>();
    try {
        if (MeshBoolean::cgal::does_self_intersect(TriangleMesh(mesh)))
            return false;
    } catch (const std::exception &) {
        return false;
    }
    out = std::move(mesh);
    return true;
}

static indexed_triangle_set erode_all_voxels(const indexed_triangle_set &mesh, double amount)
{
    BoundingBoxf3 bb;
    for (const Vec3f &v : mesh.vertices)
        bb.merge(v.cast<double>());
    const double longest = bb.size().maxCoeff();
    const double voxel   = std::clamp(0.5 * amount, std::max(0.04, longest / 500.), std::max(0.05, longest / 80.));
    const float  scale   = float(1. / voxel);
    const float  band    = float(amount / voxel) + 3.f;

    // Shells turned inside out are cavities; mesh_to_grid() would drop them.
    indexed_triangle_set solid, cavity;
    for (indexed_triangle_set &part : its_split(mesh)) {
        if (its_volume(part) >= 0.f)
            its_merge(solid, part);
        else {
            its_flip_triangles(part);
            its_merge(cavity, part);
        }
    }
    if (solid.indices.empty())
        return {};
    openvdb::FloatGrid::Ptr grid = mesh_to_grid(solid, {}, scale, band, band);
    if (!grid)
        return {};
    if (!cavity.indices.empty())
        if (openvdb::FloatGrid::Ptr hole = mesh_to_grid(cavity, {}, scale, band, band)) {
            openvdb::tools::csgDifference(*grid, *hole);
            grid = redistance_grid(*grid, 0., band, band);
        }
    indexed_triangle_set out = grid_to_mesh(*grid, -amount * scale, 0., false);
    if (out.indices.empty())
        return {};
    if (its_volume(out) < 0.f)
        its_flip_triangles(out);
    its_merge_vertices(out);
    its_remove_degenerate_faces(out);
    float max_error = float(0.02 * voxel * voxel);
    its_quadric_edge_collapse(out, 0, &max_error);
    return out;
}

AcidResult erode_all(const indexed_triangle_set &mesh, double amount)
{
    AcidResult out;
    if (amount <= 0.) {
        out.mesh = mesh;
        return out;
    }
    if (!erode_all_exact(mesh, amount, out.mesh)) {
        out.mesh         = erode_all_voxels(mesh, amount);
        out.approximated = true;
    }
    return out;
}

AcidResult erode_facets(const indexed_triangle_set &mesh, const std::vector<int> &facets, double amount)
{
    AcidResult out;
    out.mesh = mesh;
    if (facets.empty() || amount <= 0.)
        return out;
    std::vector<char> picked(mesh.indices.size(), 0);
    for (int f : facets)
        if (f >= 0 && f < int(picked.size()))
            picked[f] = 1;
    indexed_triangle_set patch, others;
    patch.vertices = others.vertices = mesh.vertices;
    for (size_t i = 0; i < mesh.indices.size(); ++i)
        (picked[i] ? patch : others).indices.push_back(mesh.indices[i]);
    if (others.indices.empty())
        return erode_all(mesh, amount);
    const indexed_triangle_set solid = make_patch_solid(patch, others, amount, OVERSHOOT, &out.reduced);
    if (!solid.indices.empty())
        out.mesh = boolean(mesh, solid, "A_NOT_B");
    return out;
}

// ---------------------------------------------------------------- model level

Transform3d volume_to_world(const ModelObject &object, int instance, const ModelVolume &volume)
{
    return object.instances[instance]->get_transformation().get_matrix() * volume.get_matrix();
}

static void transform_its(indexed_triangle_set &its, const Transform3d &trafo)
{
    for (Vec3f &v : its.vertices)
        v = (trafo * v.cast<double>()).cast<float>();
    if (trafo.matrix().block<3, 3>(0, 0).determinant() < 0.)
        its_flip_triangles(its);
}

indexed_triangle_set world_mesh(const ModelObject &object, int instance, const ModelVolume &volume)
{
    indexed_triangle_set its = volume.mesh().its;
    transform_its(its, volume_to_world(object, instance, volume));
    return its;
}

std::vector<ColorPatch> painted_patches(const ModelObject &object, int instance, const ModelVolume &volume, indexed_triangle_set &unpainted)
{
    std::vector<ColorPatch> out;
    unpainted.clear();
    if (volume.mmu_segmentation_facets.empty())
        return out;
    const Transform3d trafo = volume_to_world(object, instance, volume);
    const int         base  = volume.extruder_id();
    for (int state = int(EnforcerBlockerType::NONE); state <= int(EnforcerBlockerType::ExtruderMax); ++state) {
        indexed_triangle_set facets = volume.mmu_segmentation_facets.get_facets_strict(volume, EnforcerBlockerType(state));
        if (facets.indices.empty())
            continue;
        transform_its(facets, trafo);
        if (state == int(EnforcerBlockerType::NONE) || state == base)
            its_merge(unpainted, facets);
        else
            out.push_back({ state, std::move(facets) });
    }
    return out;
}

void assemble_result(Model &out, const ModelObject &object, int instance, const std::vector<NewPart> &parts,
                     bool separate_objects, bool keep_paint)
{
    auto add_part = [&](ModelObject *target, const NewPart &part) {
        indexed_triangle_set its = part.mesh;
        transform_its(its, volume_to_world(object, instance, *part.source).inverse());
        ModelVolume *volume = target->add_volume(*part.source, TriangleMesh(std::move(its)));
        volume->name = part.name.empty() ? part.source->name : part.name;
        if (part.extruder > 0)
            volume->config.set("extruder", part.extruder);
        else if (!volume->config.has("extruder"))
            volume->config.set("extruder", part.source->extruder_id());
        // The geometry no longer matches the file it was loaded from.
        volume->source = ModelVolume::Source();
        if (keep_paint && (part.source->is_mm_painted() || part.source->is_fdm_support_painted() || part.source->is_seam_painted() ||
                           part.source->is_fuzzy_skin_facets_painted())) {
            PaintSourceVolume src;
            src.mesh                  = &part.source->mesh();
            src.supported             = &part.source->supported_facets;
            src.seam                  = &part.source->seam_facets;
            src.mmu                   = &part.source->mmu_segmentation_facets;
            src.fuzzy                 = &part.source->fuzzy_skin_facets;
            src.source_to_destination = volume->get_matrix().inverse() * part.source->get_matrix();
            const Transform3d world   = volume_to_world(object, instance, *part.source) * src.source_to_destination.inverse();
            if (!reproject_paint_from_volumes(volume->mesh(), { src }, volume->supported_facets, volume->seam_facets, volume->mmu_segmentation_facets,
                                              volume->fuzzy_skin_facets, nullptr, nullptr, &world))
                BOOST_LOG_TRIVIAL(warning) << "Workshop: painting could not be carried over to " << volume->name;
        }
        return volume;
    };
    auto replaced = [&parts](const ModelVolume *v) {
        return std::any_of(parts.begin(), parts.end(), [v](const NewPart &p) { return p.source == v; });
    };

    if (!separate_objects) {
        // Add before deleting: delete_volume() folds the transformation of a single remaining volume
        // into the instances, after which the new parts would land in the wrong place.
        ModelObject *result = out.add_object(object);
        for (const NewPart &part : parts)
            add_part(result, part);
        for (size_t i = object.volumes.size(); i-- > 0;)
            if (replaced(object.volumes[i]))
                result->delete_volume(i);
        result->sort_volumes(true);
        result->invalidate_bounding_box();
        return;
    }

    auto new_object = [&](const std::string &name) {
        ModelObject *result = out.add_object();
        result->name        = name;
        result->config.assign_config(object.config);
        for (const ModelInstance *inst : object.instances)
            result->add_instance(*inst);
        return result;
    };
    // Each object pivots around its own part, which must not move it.
    auto recenter = [](ModelObject *result) {
        const Vec3d center = result->volumes.front()->get_offset();
        for (ModelInstance *inst : result->instances)
            inst->set_offset(inst->get_offset() + inst->get_transformation().get_matrix(true) * center);
        for (ModelVolume *v : result->volumes)
            v->set_offset(v->get_offset() - center);
        result->invalidate_bounding_box();
    };
    size_t untouched = 0;
    for (const ModelVolume *v : object.volumes)
        untouched += !replaced(v);
    if (untouched > 0 && std::any_of(object.volumes.begin(), object.volumes.end(), [&](const ModelVolume *v) { return !replaced(v) && v->is_model_part(); })) {
        ModelObject *result = out.add_object(object);
        for (size_t i = object.volumes.size(); i-- > 0;)
            if (replaced(object.volumes[i]))
                result->delete_volume(i);
        result->invalidate_bounding_box();
    }
    for (const NewPart &part : parts) {
        ModelObject *result = new_object(part.name.empty() ? object.name : part.name);
        add_part(result, part);
        recenter(result);
    }
}

} // namespace Workshop
} // namespace Slic3r
