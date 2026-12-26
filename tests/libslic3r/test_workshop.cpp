#define CATCH_CONFIG_MAIN
#include <catch2/catch.hpp>

#include <libslic3r/Model.hpp>
#include <libslic3r/TriangleMesh.hpp>
#include <libslic3r/TriangleSelector.hpp>
#include <libslic3r/Workshop.hpp>

using namespace Slic3r;

static indexed_triangle_set box(double x, double y, double z)
{
    indexed_triangle_set its = its_make_cube(x, y, z);
    for (Vec3f &v : its.vertices)
        v -= Vec3f(float(x / 2), float(y / 2), 0.f);
    return its;
}

static void rotate(indexed_triangle_set &its, const Vec3d &axis, double angle)
{
    const Transform3d t(Eigen::AngleAxisd(angle, axis.normalized()));
    for (Vec3f &v : its.vertices)
        v = (t * v.cast<double>()).cast<float>();
}

static double total(const std::vector<indexed_triangle_set> &pieces)
{
    double v = 0.;
    for (const auto &p : pieces) {
        CHECK(its_num_open_edges(p) == 0);
        CHECK(its_volume(p) > 0.f);
        v += its_volume(p);
    }
    return v;
}

// Plate with a round through hole, made without booleans.
static indexed_triangle_set plate_with_hole(double half, double r, double h, int n)
{
    indexed_triangle_set its;
    for (int i = 0; i < n; ++i) {
        const double a = 2. * M_PI * i / n, c = std::cos(a), s = std::sin(a);
        const double k = half / std::max(std::abs(c), std::abs(s));
        for (double z : { 0., h }) {
            its.vertices.emplace_back(float(r * c), float(r * s), float(z));
            its.vertices.emplace_back(float(k * c), float(k * s), float(z));
        }
    }
    auto quad = [&its](int a, int b, int c, int d) { its.indices.emplace_back(a, b, c); its.indices.emplace_back(a, c, d); };
    for (int i = 0; i < n; ++i) {
        const int a = 4 * i, b = 4 * ((i + 1) % n); // +0 inner low, +1 outer low, +2 inner high, +3 outer high
        quad(a + 2, a + 3, b + 3, b + 2);
        quad(a, b, b + 1, a + 1);
        quad(a + 1, b + 1, b + 3, a + 3);
        quad(a, a + 2, b + 2, b);
    }
    return its;
}

static Workshop::UnprojectFn from_above()
{
    return [](const Vec2d &p) { return std::make_pair(Vec3d(p.x(), p.y(), 200.), Vec3d(p.x(), p.y(), -200.)); };
}
static BoundingBoxf view(double half) { return BoundingBoxf(Vec2d(-half, -half), Vec2d(half, half)); }

TEST_CASE("Draw cut", "[Workshop]")
{
    const indexed_triangle_set cube = box(20, 20, 10);

    SECTION("a short line is extended across the model") {
        Workshop::Stroke s;
        s.points     = { { 2., -3. }, { 2., 3. } };
        auto cutters = Workshop::make_stroke_cutters({ s }, view(10.), from_above());
        REQUIRE(cutters.size() == 2);
        auto pieces = Workshop::cut_with_cutters(cube, cutters, false);
        REQUIRE(pieces.size() == 2);
        CHECK(total(pieces) == Approx(4000.).epsilon(1e-4));
        CHECK(its_volume(pieces[0]) == Approx(8. * 20. * 10.).epsilon(1e-3));
    }
    SECTION("two crossing lines give four pieces") {
        Workshop::Stroke a, b;
        a.points     = { { -3., 0. }, { 3., 0.1 } };
        b.points     = { { 0., -3. }, { 0.1, 3. } };
        auto cutters = Workshop::make_stroke_cutters({ a, b }, view(10.), from_above());
        auto pieces  = Workshop::cut_with_cutters(cube, cutters, false);
        REQUIRE(pieces.size() == 4);
        CHECK(total(pieces) == Approx(4000.).epsilon(1e-4));
    }
    SECTION("a circle cuts a plug out, with and without a gap") {
        Workshop::Stroke c;
        c.closed = true;
        for (int i = 0; i < 128; ++i)
            c.points.emplace_back(5. * std::cos(2. * M_PI * i / 128.), 5. * std::sin(2. * M_PI * i / 128.));
        const double plug = 0.5 * 128 * 25. * std::sin(2. * M_PI / 128.) * 10.;
        auto pieces = Workshop::cut_with_cutters(cube, Workshop::make_stroke_cutters({ c }, view(10.), from_above()), false);
        REQUIRE(pieces.size() == 2);
        CHECK(its_volume(pieces[0]) == Approx(plug).epsilon(1e-3));
        CHECK(total(pieces) == Approx(4000.).epsilon(1e-4));

        pieces = Workshop::cut_with_cutters(cube, Workshop::make_stroke_cutters({ c }, view(10.), from_above(), 0.4), true);
        REQUIRE(pieces.size() == 2);
        CHECK(4000. - total(pieces) == Approx(2. * M_PI * 5. * 0.4 * 10.).epsilon(0.01));
    }
    SECTION("a wobbly hand drawn line") {
        Workshop::Stroke s;
        for (int i = 0; i <= 80; ++i)
            s.points.emplace_back(-9. + i * 0.225, std::round(3. * std::sin(i * 0.12) * 5.) / 5.);
        Workshop::smooth_stroke(s, 0.3);
        auto pieces = Workshop::cut_with_cutters(cube, Workshop::make_stroke_cutters({ s }, view(10.), from_above()), false);
        REQUIRE(pieces.size() == 2);
        CHECK(total(pieces) == Approx(4000.).epsilon(1e-4));
    }
    SECTION("a line next to the model cuts nothing off") {
        Workshop::Stroke s;
        s.points    = { { 10.5, -3. }, { 10.5, 3. } };
        auto pieces = Workshop::cut_with_cutters(cube, Workshop::make_stroke_cutters({ s }, view(10.), from_above()), false);
        CHECK(pieces.size() <= 1);
    }
    SECTION("rotated model with a hole") {
        indexed_triangle_set plate = plate_with_hole(15., 5., 6., 48);
        rotate(plate, Vec3d(0.3, 1., 0.2), 0.4);
        const double before = its_volume(plate);
        Workshop::Stroke s;
        s.points    = { { -1., -5. }, { 1.5, 4. } };
        auto pieces = Workshop::cut_with_cutters(plate, Workshop::make_stroke_cutters({ s }, view(30.), from_above()), false);
        REQUIRE(pieces.size() == 2);
        CHECK(total(pieces) == Approx(before).epsilon(1e-4));
    }
}

TEST_CASE("Acid on every surface", "[Workshop]")
{
    SECTION("box") {
        auto r = Workshop::erode_all(box(20, 20, 10), 0.2);
        CHECK_FALSE(r.approximated);
        CHECK(its_volume(r.mesh) == Approx(19.6 * 19.6 * 9.6).epsilon(1e-4));
    }
    SECTION("hole gets wider, plate gets smaller") {
        const int  n = 64;
        auto r = Workshop::erode_all(plate_with_hole(15., 5., 6., n), 0.15);
        REQUIRE(its_num_open_edges(r.mesh) == 0);
        const double flat = std::cos(M_PI / n); // distance to the flats of the polygon
        const double hole = n * std::pow(5. * flat + 0.15, 2) * std::tan(M_PI / n);
        CHECK(its_volume(r.mesh) == Approx((29.7 * 29.7 - hole) * 5.7).epsilon(2e-3));
    }
    SECTION("sphere") {
        auto r = Workshop::erode_all(its_make_sphere(10., 2. * M_PI / 90.), 0.5);
        CHECK(its_volume(r.mesh) == Approx(4. / 3. * M_PI * std::pow(9.5, 3)).epsilon(0.01));
    }
    SECTION("thin fin dissolves through the voxel path") {
        // 10 mm cube with a 0.3 mm fin on top, as two overlapping shells welded into one mesh by a boolean-free L profile.
        std::vector<Vec2d> profile = { { 0, 0 }, { 10, 0 }, { 10, 10 }, { 5.3, 10 }, { 5.3, 15 }, { 5, 15 }, { 5, 10 }, { 0, 10 } };
        indexed_triangle_set its;
        const int n = int(profile.size());
        for (const Vec2d &p : profile) {
            its.vertices.emplace_back(float(p.x()), 0.f, float(p.y()));
            its.vertices.emplace_back(float(p.x()), 10.f, float(p.y()));
        }
        for (int i = 0; i < n; ++i) {
            const int a = 2 * i, b = 2 * ((i + 1) % n);
            its.indices.emplace_back(a, b, b + 1);
            its.indices.emplace_back(a, b + 1, a + 1);
        }
        for (auto t : std::vector<Vec3i>{ { 0, 1, 2 }, { 0, 2, 3 }, { 0, 3, 6 }, { 0, 6, 7 }, { 3, 4, 5 }, { 3, 5, 6 } }) {
            its.indices.emplace_back(2 * t[0], 2 * t[2], 2 * t[1]);
            its.indices.emplace_back(2 * t[0] + 1, 2 * t[1] + 1, 2 * t[2] + 1);
        }
        if (its_volume(its) < 0.f)
            its_flip_triangles(its);
        REQUIRE(its_num_open_edges(its) == 0);
        auto r = Workshop::erode_all(its, 0.3);
        CHECK(r.approximated);
        CHECK(its_num_open_edges(r.mesh) == 0);
        CHECK(its_volume(r.mesh) == Approx(std::pow(9.4, 3)).epsilon(0.02));
        float top = 0.f;
        for (const Vec3f &v : r.mesh.vertices)
            top = std::max(top, v.z());
        CHECK(top < 9.9f);
    }
    SECTION("closed cavity grows") {
        indexed_triangle_set its = box(20, 20, 20), hole = box(6, 6, 6);
        for (Vec3f &v : hole.vertices)
            v.z() += 7.f;
        its_flip_triangles(hole);
        its_merge(its, hole);
        auto r = Workshop::erode_all(its, 0.25);
        CHECK(its_volume(r.mesh) == Approx(std::pow(19.5, 3) - std::pow(6.5, 3)).epsilon(0.02));
    }
}

TEST_CASE("Acid after a cut stays exact", "[Workshop]")
{
    Workshop::Stroke c, l;
    c.closed = true;
    for (int i = 0; i < 128; ++i)
        c.points.emplace_back(1. + 5. * std::cos(2. * M_PI * i / 128.), 5. * std::sin(2. * M_PI * i / 128.));
    l.points          = { { -9., -3. }, { -7., 3. } };
    const auto pieces = Workshop::cut_with_cutters(box(40, 40, 20), Workshop::make_stroke_cutters({ c, l }, view(20.), from_above()), false);
    REQUIRE(pieces.size() == 3);
    for (const auto &piece : pieces) {
        const auto r = Workshop::erode_all(piece, 0.15);
        INFO("facets " << piece.indices.size());
        CHECK_FALSE(r.approximated);
        CHECK(its_num_open_edges(r.mesh) == 0);
    }
    CHECK(its_volume(Workshop::erode_all(pieces[0], 0.15).mesh) == Approx(M_PI * 4.85 * 4.85 * 19.7).epsilon(2e-3));
}

TEST_CASE("Acid on picked faces", "[Workshop]")
{
    SECTION("top of a box, straight and tilted") {
        for (double angle : { 0., 0.7 }) {
            indexed_triangle_set cube = box(20, 20, 10);
            const auto           nb   = its_face_neighbors(cube);
            int                  top  = -1;
            const auto           normals = its_face_normals(cube);
            for (size_t i = 0; i < normals.size(); ++i)
                if (normals[i].z() > 0.9f)
                    top = int(i);
            rotate(cube, Vec3d(1., 0.4, 0.2), angle);
            const auto faces = Workshop::grow_facet_selection(cube, nb, top, 30.);
            REQUIRE(faces.size() == 2);
            auto r = Workshop::erode_facets(cube, faces, 0.3);
            CHECK_FALSE(r.reduced);
            CHECK(its_num_open_edges(r.mesh) == 0);
            CHECK(its_number_of_patches(r.mesh) == 1);
            CHECK(its_volume(r.mesh) == Approx(20. * 20. * 9.7).epsilon(1e-4));
        }
    }
    SECTION("just the hole") {
        const int            n     = 64;
        indexed_triangle_set plate = plate_with_hole(15., 5., 6., n);
        const auto           faces = Workshop::grow_facet_selection(plate, its_face_neighbors(plate), 6, 30.); // facets 6 and 7 are hole wall
        REQUIRE(faces.size() == size_t(2 * n));
        auto r = Workshop::erode_facets(plate, faces, 0.2);
        const double flat = std::cos(M_PI / n);
        const double hole = n * std::pow(5. * flat + 0.2, 2) * std::tan(M_PI / n);
        CHECK(its_number_of_patches(r.mesh) == 1);
        CHECK(its_volume(r.mesh) == Approx((900. - hole) * 6.).epsilon(1e-3));
    }
}

TEST_CASE("Color cut on a painted object keeps everything in place", "[Workshop]")
{
    Model        model;
    ModelObject *object = model.add_object();
    object->name        = "cube";
    ModelVolume *volume = object->add_volume(TriangleMesh(box(20, 20, 10)));
    volume->config.set("extruder", 1);
    ModelInstance *instance = object->add_instance();
    instance->set_offset(Vec3d(100., 90., 25.)); // well above the bed

    // Paint the whole top with filament 2 and one side with filament 3.
    TriangleSelector selector(volume->mesh());
    const auto       normals = its_face_normals(volume->mesh().its);
    for (size_t i = 0; i < normals.size(); ++i) {
        if (normals[i].z() > 0.9f)
            selector.set_facet(int(i), EnforcerBlockerType::Extruder2);
        else if (normals[i].x() > 0.9f)
            selector.set_facet(int(i), EnforcerBlockerType::Extruder3);
    }
    volume->mmu_segmentation_facets.set(selector);

    indexed_triangle_set unpainted;
    const auto           patches = Workshop::painted_patches(*object, 0, *volume, unpainted);
    REQUIRE(patches.size() == 2);
    const auto cut = Workshop::cut_colors(Workshop::world_mesh(*object, 0, *volume), patches, unpainted, 1.2);
    REQUIRE(cut.pieces.size() == 2);
    CHECK(its_volume(cut.pieces[0].second) == Approx(20. * 20. * 1.2).epsilon(1e-3));
    CHECK(its_volume(cut.pieces[1].second) == Approx(20. * 8.8 * 1.2).epsilon(1e-3));
    CHECK(its_volume(cut.body) == Approx(18.8 * 20. * 8.8).epsilon(1e-3));

    std::vector<Workshop::NewPart> parts;
    parts.push_back({ volume, cut.body, 0, "" });
    for (const auto &[extruder, mesh] : cut.pieces)
        parts.push_back({ volume, mesh, extruder, "color" + std::to_string(extruder) });

    const BoundingBoxf3 before = object->instance_bounding_box(0);
    for (bool separate : { false, true }) {
        Model out;
        Workshop::assemble_result(out, *object, 0, parts, separate, false);
        REQUIRE(out.objects.size() == (separate ? 3 : 1));
        BoundingBoxf3 after;
        size_t        volumes = 0;
        for (ModelObject *o : out.objects) {
            after.merge(o->instance_bounding_box(0));
            volumes += o->volumes.size();
        }
        CHECK(volumes == 3);
        CHECK((after.min - before.min).norm() < 1e-3);
        CHECK((after.max - before.max).norm() < 1e-3);

        ModelObject *last  = out.objects.back();
        const double min_z = last->instance_bounding_box(0).min.z();
        CHECK(last->volumes.back()->extruder_id() == 3);
        ModelObject::set_floating_allowed(true);
        last->ensure_on_bed();
        CHECK(last->instance_bounding_box(0).min.z() == Approx(min_z));
        ModelObject::set_floating_allowed(false);
        last->ensure_on_bed();
        CHECK(last->instance_bounding_box(0).min.z() == Approx(0.).margin(1e-6));
    }
}

TEST_CASE("Patch border on a flat face", "[Workshop]")
{
    // One triangle of the top only: the inlay has a border running across the face.
    indexed_triangle_set cube = box(20, 20, 10), patch, others;
    patch.vertices = others.vertices = cube.vertices;
    const auto normals = its_face_normals(cube);
    for (size_t i = 0; i < cube.indices.size(); ++i)
        (normals[i].z() > 0.9f && patch.indices.empty() ? patch : others).indices.push_back(cube.indices[i]);
    const auto cut = Workshop::cut_colors(cube, { { 2, patch } }, others, 1.);
    REQUIRE(cut.pieces.size() == 1);
    CHECK(its_volume(cut.pieces[0].second) == Approx(200.).epsilon(1e-2));
    CHECK(its_volume(cut.pieces[0].second) + its_volume(cut.body) == Approx(4000.).epsilon(1e-4));
}
