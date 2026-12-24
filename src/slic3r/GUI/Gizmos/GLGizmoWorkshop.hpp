#ifndef slic3r_GLGizmoWorkshop_hpp_
#define slic3r_GLGizmoWorkshop_hpp_

#include "GLGizmoBase.hpp"
#include "libslic3r/ObjectID.hpp"
#include "libslic3r/Workshop.hpp"
#include "slic3r/GUI/GLModel.hpp"

#include <functional>
#include <map>
#include <memory>
#include <set>
#include <vector>

namespace Slic3r {

class ModelVolume;

namespace GUI {

class MeshRaycaster;

// "Workshop": cut along lines drawn on the model, cut painted colors out as separate parts, and
// eat material away from surfaces. The geometry lives in libslic3r/Workshop.
class GLGizmoWorkshop : public GLGizmoBase
{
public:
    GLGizmoWorkshop(GLCanvas3D &parent, unsigned int sprite_id);
    ~GLGizmoWorkshop() override;

    std::string get_icon_filename(bool is_dark_mode) const override;
    bool        gizmo_event(SLAGizmoEventType action, const Vec2d &mouse_position, bool shift_down, bool alt_down, bool control_down) override;
    void        data_changed(bool is_serializing) override;

    // Drops an unfinished stroke, then the last finished one. Returns false when there is nothing to undo.
    bool        undo_last();

protected:
    bool               on_init() override;
    std::string        on_get_name() const override;
    std::string        on_get_name_str() override { return "Workshop"; }
    bool               on_is_activable() const override;
    void               on_set_state() override;
    void               on_render() override;
    void               on_render_for_picking() override {}
    void               on_render_input_window(float x, float y, float bottom_limit) override;
    CommonGizmosDataID on_get_requirements() const override;

private:
    enum class Tab { Draw, Color, Acid };
    enum class Pen { Line, Freehand, Loop, Circle };

    // Strokes drawn from one direction. The cut walls run along `axis`; strokes live on the plane through
    // `origin` spanned by `u` and `v`, in mm.
    struct DrawPlane
    {
        Vec3d                         origin, u, v, axis;
        std::vector<Workshop::Stroke> strokes;

        Vec3d at(const Vec2d &p) const { return origin + p.x() * u + p.y() * v; }
    };

    // One part of the selected object that the tools work on.
    struct Target
    {
        const ModelVolume                    *volume { nullptr };
        std::shared_ptr<const TriangleMesh>   mesh;
        std::unique_ptr<MeshRaycaster>        raycaster;
        std::vector<Vec3i>                    neighbors; // filled on first use
        std::set<int>                         picked;
    };

    void  update_targets();
    void  clear_all();
    bool  mouse_on_plane(const DrawPlane &plane, const Vec2d &mouse, Vec2d &out) const;
    bool  begin_stroke(const Vec2d &mouse, bool shift_down);
    void  extend_stroke(const Vec2d &mouse, bool shift_down);
    void  finish_stroke();
    bool  hit_target(const Vec2d &mouse, int &target, size_t &facet, Vec3d &world) const;
    bool  pick_face(const Vec2d &mouse, bool shift_down);
    void  update_picked_model();
    void  draw_strokes() const;

    size_t stroke_count() const;
    size_t picked_count() const;

    void  render_draw_tab(float width);
    void  render_color_tab(float width);
    void  render_acid_tab(float width);

    // Leaves the tool and runs `operation` on the selected object; it fills in the replacement objects.
    // Shows the error when it throws. `note` may be filled with something the user should know afterwards.
    using Operation = std::function<void(const ModelObject &object, int instance, Model &out, std::string &note)>;
    void  run(const std::string &snapshot, bool warn_about_paint, Operation operation);
    void  apply_draw();
    void  apply_color();
    void  apply_acid();

    Tab                    m_tab { Tab::Draw };
    Pen                    m_pen { Pen::Line };
    std::vector<DrawPlane> m_planes;
    bool                   m_drawing { false };
    Vec2d                  m_stroke_start { Vec2d::Zero() };
    bool                   m_snap_axis { true };
    float                  m_gap { 0.f };
    float                  m_color_depth { 1.2f };
    float                  m_acid_amount { 0.15f };
    bool                   m_acid_everywhere { true };
    float                  m_pick_angle { 30.f };
    bool                   m_picking { false };
    bool                   m_separate_objects { false };
    bool                   m_busy { false };

    std::vector<Target>    m_targets;
    int                    m_target_instance { -1 };
    ObjectID               m_target_object;
    std::vector<int>       m_painted; // filaments painted on the targets
    GLModel                m_picked_model;
};

} // namespace GUI
} // namespace Slic3r

#endif // slic3r_GLGizmoWorkshop_hpp_
