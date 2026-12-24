#ifndef slic3r_Workshop_hpp_
#define slic3r_Workshop_hpp_

// Geometry behind the "Workshop" tool: cutting along lines drawn on screen, cutting painted
// colors out as separate pieces, and eating material away from surfaces ("acid").
// Everything here is GUI free. Unless noted otherwise, meshes are in world space (mm), so that
// depths and tolerances stay true for scaled objects.

#include <functional>
#include <string>
#include <vector>

#include "ExPolygon.hpp"
#include "Model.hpp"
#include "TriangleMesh.hpp"

namespace Slic3r {
namespace Workshop {

// ---------------------------------------------------------------- line cut

// One stroke as drawn by the user, in mm on the drawing plane.
struct Stroke
{
    std::vector<Vec2d> points;
    bool               closed { false };
};

// Maps a point of the drawing plane to the 3D segment that cuts there: first = near end, second = far end.
// The segment has to pass all the way through the model.
using UnprojectFn = std::function<std::pair<Vec3d, Vec3d>(const Vec2d &)>;

// Splits the rectangle `view` (which has to enclose the outline of the model on the drawing plane)
// along the strokes and returns one closed cutter solid per resulting region. Ends of open strokes are
// extended straight on until they leave `view`. `gap` > 0 removes a band of that width along the strokes.
// Returns fewer than two cutters when the strokes do not separate anything.
std::vector<indexed_triangle_set> make_stroke_cutters(const std::vector<Stroke> &strokes, const BoundingBoxf &view,
                                                      const UnprojectFn &unproject, double gap = 0.);

// Takes the stair steps out of a hand drawn line without moving its ends.
void smooth_stroke(Stroke &stroke, double spacing);

// Pieces of `mesh`, one per cutter that hits it. With `keep_gap` false the pieces add up to the
// whole mesh. Throws Slic3r::RuntimeError when the mesh boolean fails.
std::vector<indexed_triangle_set> cut_with_cutters(const indexed_triangle_set &mesh,
                                                   const std::vector<indexed_triangle_set> &cutters, bool keep_gap);

// ---------------------------------------------------------------- surface patches

// Closed solid between a surface patch pushed `outward` along its normals and the same patch pushed
// `inward` into the body. `others` is the rest of the body surface; it is used to make the sides
// of the solid slide along the neighbouring faces. `reduced` is set when the requested
// depth had to be reduced somewhere, because the surface curves too tightly for it.
indexed_triangle_set make_patch_solid(const indexed_triangle_set &patch, const indexed_triangle_set &others,
                                      double inward, double outward, bool *reduced = nullptr);

// Facets connected to `facet` without crossing an edge sharper than `max_angle_deg`.
std::vector<int> grow_facet_selection(const indexed_triangle_set &mesh, const std::vector<Vec3i> &neighbors,
                                      int facet, double max_angle_deg);

// ---------------------------------------------------------------- color cut

struct ColorPatch
{
    int                  extruder { 0 }; // 1 based
    indexed_triangle_set facets;
};

struct ColorCut
{
    indexed_triangle_set                                 body;
    std::vector<std::pair<int, indexed_triangle_set>>    pieces; // extruder, mesh
    bool                                                 reduced { false };
};

// Cuts every patch out of `mesh` as its own piece, `depth` mm thick. `unpainted` is the rest of the surface.
ColorCut cut_colors(const indexed_triangle_set &mesh, const std::vector<ColorPatch> &patches,
                    const indexed_triangle_set &unpainted, double depth);

// ---------------------------------------------------------------- acid

struct AcidResult
{
    indexed_triangle_set mesh;
    bool                 reduced { false };     // see make_patch_solid()
    bool                 approximated { false };// went through the voxel path, edges may be slightly rounded
};

// Removes exactly `amount` mm from the whole surface: the outside shrinks, holes and cavities grow.
AcidResult erode_all(const indexed_triangle_set &mesh, double amount);
// Removes `amount` mm from the given facets only.
AcidResult erode_facets(const indexed_triangle_set &mesh, const std::vector<int> &facets, double amount);

// ---------------------------------------------------------------- model level

struct NewPart
{
    const ModelVolume   *source { nullptr };
    indexed_triangle_set mesh;            // world space of the instance passed to assemble_result()
    int                  extruder { 0 };  // 0: inherit from source
    std::string          name;
};

Transform3d          volume_to_world(const ModelObject &object, int instance, const ModelVolume &volume);
indexed_triangle_set world_mesh(const ModelObject &object, int instance, const ModelVolume &volume);

// Color patches painted on a volume (world space), skipping paint equal to the volume's own filament.
std::vector<ColorPatch> painted_patches(const ModelObject &object, int instance, const ModelVolume &volume,
                                        indexed_triangle_set &unpainted);

// Builds replacement object(s) for `object` in `out`: every volume mentioned as a source is
// replaced by its new parts, everything else is kept. Nothing moves in world space.
// separate_objects = false: one object holding all parts; true: one object per new part.
// keep_paint carries color, support, seam and fuzzy skin painting over to the new parts.
void assemble_result(Model &out, const ModelObject &object, int instance, const std::vector<NewPart> &parts,
                     bool separate_objects, bool keep_paint);

} // namespace Workshop
} // namespace Slic3r

#endif // slic3r_Workshop_hpp_
