#include "GLGizmoWorkshop.hpp"

#include "libslic3r/AppConfig.hpp"
#include "libslic3r/Log.hpp"
#include "libslic3r/Model.hpp"

#include "slic3r/GUI/Camera.hpp"
#include "slic3r/GUI/CameraUtils.hpp"
#include "slic3r/GUI/GLCanvas3D.hpp"
#include "slic3r/GUI/GUI.hpp"
#include "slic3r/GUI/GUI_App.hpp"
#include "slic3r/GUI/ImGuiWrapper.hpp"
#include "slic3r/GUI/MeshUtils.hpp"
#include "slic3r/GUI/MsgDialog.hpp"
#include "slic3r/GUI/Plater.hpp"
#include "slic3r/GUI/Selection.hpp"
#include "slic3r/GUI/format.hpp"

#include <GL/glew.h>
#include <wx/utils.h>

#include <algorithm>
#include <cmath>

namespace Slic3r {
namespace GUI {

static constexpr size_t CIRCLE_SEGMENTS = 128;

GLGizmoWorkshop::GLGizmoWorkshop(GLCanvas3D &parent, unsigned int sprite_id) : GLGizmoBase(parent, sprite_id) {}
GLGizmoWorkshop::~GLGizmoWorkshop() = default;

bool GLGizmoWorkshop::on_init() { return true; }

std::string GLGizmoWorkshop::on_get_name() const
{
    if (!on_is_activable() && m_state == EState::Off)
        return _u8L("Workshop") + ":\n" + _u8L("Please select single object.");
    return _u8L("Workshop: draw cut, color cut, acid");
}

std::string GLGizmoWorkshop::get_icon_filename(bool is_dark_mode) const
{
    return is_dark_mode ? "toolbar_workshop_dark.svg" : "toolbar_workshop.svg";
}

bool GLGizmoWorkshop::on_is_activable() const
{
    if (m_parent.get_canvas_type() == GLCanvas3D::ECanvasType::CanvasAssembleView)
        return false;
    const Selection &selection = m_parent.get_selection();
    return !selection.is_empty() && !selection.is_wipe_tower() && (selection.is_single_full_instance() || selection.is_single_volume());
}

CommonGizmosDataID GLGizmoWorkshop::on_get_requirements() const { return CommonGizmosDataID::SelectionInfo; }

void GLGizmoWorkshop::on_set_state()
{
    if (m_state == On)
        update_targets();
    else {
        clear_all();
        m_targets.clear();
        m_target_object = ObjectID();
    }
}

void GLGizmoWorkshop::data_changed(bool) 
{
    if (m_state == On)
        update_targets();
}

void GLGizmoWorkshop::clear_all()
{
    m_planes.clear();
    m_drawing = m_picking = false;
    for (Target &target : m_targets)
        target.picked.clear();
    m_picked_model.reset();
}

void GLGizmoWorkshop::update_targets()
{
    const Selection &selection = m_parent.get_selection();
    const Model     *model     = m_parent.get_model();
    const int        obj_idx   = selection.get_object_idx();
    const int        inst_idx  = selection.get_instance_idx();
    if (model == nullptr || !on_is_activable() || obj_idx < 0 || obj_idx >= int(model->objects.size()) || inst_idx < 0) {
        clear_all();
        m_targets.clear();
        m_painted.clear();
        return;
    }
    const ModelObject *object = model->objects[obj_idx];

    // A single selected part restricts the tools to that part.
    int only = -1;
    if (!selection.is_single_full_instance() && selection.is_single_volume())
        if (const GLVolume *v = selection.get_volume(*selection.get_volume_idxs().begin()))
            only = v->volume_idx();

    std::vector<const ModelVolume *> wanted;
    for (size_t i = 0; i < object->volumes.size(); ++i)
        if (object->volumes[i]->is_model_part() && (only < 0 || only == int(i)))
            wanted.push_back(object->volumes[i]);

    bool same = m_target_object == object->id() && m_target_instance == inst_idx && wanted.size() == m_targets.size();
    for (size_t i = 0; same && i < wanted.size(); ++i)
        same = wanted[i] == m_targets[i].volume && wanted[i]->mesh_ptr() == m_targets[i].mesh.get();
    if (!same) {
        clear_all();
        m_targets.clear();
        for (const ModelVolume *volume : wanted) {
            Target target;
            target.volume    = volume;
            target.mesh      = volume->get_mesh_shared_ptr();
            target.raycaster = std::make_unique<MeshRaycaster>(*target.mesh);
            m_targets.push_back(std::move(target));
        }
        m_target_object   = object->id();
        m_target_instance = inst_idx;
    }

    std::set<int> painted;
    for (const Target &target : m_targets)
        if (!target.volume->mmu_segmentation_facets.empty()) {
            for (int e = 1; e <= int(EnforcerBlockerType::ExtruderMax); ++e)
                if (e != target.volume->extruder_id() && target.volume->mmu_segmentation_facets.has_facets(*target.volume, EnforcerBlockerType(e)))
                    painted.insert(e);
        }
    m_painted.assign(painted.begin(), painted.end());
}

// ---------------------------------------------------------------- mouse

bool GLGizmoWorkshop::hit_target(const Vec2d &mouse, int &target, size_t &facet, Vec3d &world) const
{
    const Model *model = m_parent.get_model();
    const int    idx   = m_parent.get_selection().get_object_idx();
    if (model == nullptr || idx < 0 || idx >= int(model->objects.size()))
        return false;
    const ModelObject &object  = *model->objects[idx];
    const Camera      &camera  = wxGetApp().plater()->get_camera();
    double             closest = std::numeric_limits<double>::max();
    target                     = -1;
    for (size_t i = 0; i < m_targets.size(); ++i) {
        const Transform3d trafo = Workshop::volume_to_world(object, m_target_instance, *m_targets[i].volume);
        Vec3f             pos, normal;
        size_t            f = 0;
        if (!m_targets[i].raycaster->unproject_on_mesh(mouse, trafo, camera, pos, normal, nullptr, &f, false))
            continue;
        const Vec3d  p = trafo * pos.cast<double>();
        const double d = (p - camera.get_position()).dot(camera.get_dir_forward());
        if (d < closest) {
            closest = d;
            target  = int(i);
            facet   = f;
            world   = p;
        }
    }
    return target >= 0;
}

bool GLGizmoWorkshop::mouse_on_plane(const DrawPlane &plane, const Vec2d &mouse, Vec2d &out) const
{
    Vec3d point, dir;
    CameraUtils::ray_from_screen_pos(wxGetApp().plater()->get_camera(), mouse, point, dir);
    const double along = dir.dot(plane.axis);
    if (std::abs(along) < 0.05 * dir.norm())
        return false; // looking along the plane
    const Vec3d hit = point + dir * ((plane.origin - point).dot(plane.axis) / along) - plane.origin;
    out             = Vec2d(hit.dot(plane.u), hit.dot(plane.v));
    return true;
}

bool GLGizmoWorkshop::begin_stroke(const Vec2d &mouse, bool)
{
    if (m_targets.empty())
        return false;
    const Camera &camera = wxGetApp().plater()->get_camera();
    Vec3d         axis   = camera.get_dir_forward().normalized();
    if (m_snap_axis) {
        int k;
        axis.cwiseAbs().maxCoeff(&k);
        if (std::abs(axis[k]) > std::cos(10. * M_PI / 180.))
            axis = Vec3d::Unit(k) * (axis[k] > 0. ? 1. : -1.);
    }
    Vec3d right = camera.get_dir_right() - axis * camera.get_dir_right().dot(axis);
    right.normalize();

    if (m_planes.empty() || m_planes.back().axis.dot(axis) < 0.99999 || m_planes.back().u.dot(right) < 0.99999) {
        DrawPlane plane;
        plane.axis = axis;
        plane.u    = right;
        plane.v    = right.cross(axis);
        // Draw on the surface under the pen, so that a perspective view does not shift the line.
        int    target;
        size_t facet;
        if (!hit_target(mouse, target, facet, plane.origin))
            plane.origin = m_parent.get_selection().get_bounding_box().center();
        m_planes.push_back(std::move(plane));
    }
    Vec2d p;
    if (!mouse_on_plane(m_planes.back(), mouse, p))
        return false;
    Workshop::Stroke stroke;
    stroke.closed  = m_pen == Pen::Loop || m_pen == Pen::Circle;
    stroke.points  = { p };
    m_stroke_start = p;
    m_planes.back().strokes.push_back(std::move(stroke));
    m_drawing = true;
    set_dirty();
    return true;
}

void GLGizmoWorkshop::extend_stroke(const Vec2d &mouse, bool shift_down)
{
    if (!m_drawing || m_planes.empty() || m_planes.back().strokes.empty())
        return;
    Vec2d p;
    if (!mouse_on_plane(m_planes.back(), mouse, p))
        return;
    Workshop::Stroke &stroke = m_planes.back().strokes.back();
    switch (m_pen) {
    case Pen::Line: {
        if (shift_down) { // snap to steps of 15 degrees
            const Vec2d  d     = p - m_stroke_start;
            const double step  = M_PI / 12.;
            const double angle = std::round(std::atan2(d.y(), d.x()) / step) * step;
            p                  = m_stroke_start + d.norm() * Vec2d(std::cos(angle), std::sin(angle));
        }
        stroke.points = { m_stroke_start, p };
        break;
    }
    case Pen::Circle: {
        const double r = (p - m_stroke_start).norm();
        stroke.points.clear();
        for (size_t i = 0; i < CIRCLE_SEGMENTS; ++i) {
            const double a = 2. * M_PI * double(i) / double(CIRCLE_SEGMENTS);
            stroke.points.push_back(m_stroke_start + r * Vec2d(std::cos(a), std::sin(a)));
        }
        break;
    }
    case Pen::Freehand:
    case Pen::Loop:
        if ((p - stroke.points.back()).norm() > 1e-4)
            stroke.points.push_back(p);
        break;
    }
    set_dirty();
}

void GLGizmoWorkshop::finish_stroke()
{
    m_drawing = false;
    if (m_planes.empty() || m_planes.back().strokes.empty())
        return;
    Workshop::Stroke &stroke = m_planes.back().strokes.back();
    const double      pixel  = 1. / wxGetApp().plater()->get_camera().get_zoom(); // mm
    double            length = 0.;
    for (size_t i = 1; i < stroke.points.size(); ++i)
        length += (stroke.points[i] - stroke.points[i - 1]).norm();
    if (length < 6. * pixel) { // a click, not a stroke
        m_planes.back().strokes.pop_back();
        if (m_planes.back().strokes.empty())
            m_planes.pop_back();
    } else if (m_pen == Pen::Freehand || m_pen == Pen::Loop) {
        // A freehand line that comes back to where it started is meant as a loop.
        if (m_pen == Pen::Freehand && length > 60. * pixel && (stroke.points.back() - stroke.points.front()).norm() < 15. * pixel)
            stroke.closed = true;
        Workshop::smooth_stroke(stroke, std::max(0.05, 3. * pixel));
    }
    set_dirty();
}

bool GLGizmoWorkshop::undo_last()
{
    if (m_tab != Tab::Draw || m_planes.empty())
        return false;
    m_drawing = false;
    if (!m_planes.back().strokes.empty())
        m_planes.back().strokes.pop_back();
    if (m_planes.back().strokes.empty())
        m_planes.pop_back();
    set_dirty();
    return true;
}

bool GLGizmoWorkshop::pick_face(const Vec2d &mouse, bool shift_down)
{
    int    target;
    size_t facet;
    Vec3d  world;
    if (!hit_target(mouse, target, facet, world))
        return false;
    Target &t = m_targets[target];
    if (t.neighbors.empty())
        t.neighbors = its_face_neighbors(t.mesh->its);
    const std::vector<int> faces = Workshop::grow_facet_selection(t.mesh->its, t.neighbors, int(facet), shift_down ? 0.5 : double(m_pick_angle));
    if (t.picked.count(int(facet)))
        for (int f : faces)
            t.picked.erase(f);
    else
        t.picked.insert(faces.begin(), faces.end());
    update_picked_model();
    set_dirty();
    return true;
}

bool GLGizmoWorkshop::gizmo_event(SLAGizmoEventType action, const Vec2d &mouse, bool shift_down, bool, bool)
{
    if (m_state != On || m_busy)
        return false;
    switch (action) {
    case SLAGizmoEventType::LeftDown:
        if (m_tab == Tab::Draw)
            return begin_stroke(mouse, shift_down);
        if (m_tab == Tab::Acid && !m_acid_everywhere)
            return m_picking = pick_face(mouse, shift_down);
        return false;
    case SLAGizmoEventType::Dragging:
        if (m_drawing) {
            extend_stroke(mouse, shift_down);
            return true;
        }
        return m_picking;
    case SLAGizmoEventType::LeftUp:
        if (m_drawing) {
            extend_stroke(mouse, shift_down);
            finish_stroke();
            return true;
        }
        if (m_picking) {
            m_picking = false;
            return true;
        }
        return false;
    case SLAGizmoEventType::Delete:
        return undo_last();
    default:
        return false;
    }
}

size_t GLGizmoWorkshop::stroke_count() const
{
    size_t n = 0;
    for (const DrawPlane &plane : m_planes)
        n += plane.strokes.size();
    return n;
}

size_t GLGizmoWorkshop::picked_count() const
{
    size_t n = 0;
    for (const Target &target : m_targets)
        n += target.picked.size();
    return n;
}

// ---------------------------------------------------------------- rendering

void GLGizmoWorkshop::update_picked_model()
{
    m_picked_model.reset();
    const Model *model = m_parent.get_model();
    const int    idx   = m_parent.get_selection().get_object_idx();
    if (model == nullptr || idx < 0 || idx >= int(model->objects.size()) || picked_count() == 0)
        return;
    indexed_triangle_set its;
    for (const Target &target : m_targets) {
        const Transform3d trafo = Workshop::volume_to_world(*model->objects[idx], m_target_instance, *target.volume);
        for (int f : target.picked) {
            const auto &face = target.mesh->its.indices[f];
            Vec3d       v[3];
            for (int k = 0; k < 3; ++k)
                v[k] = trafo * target.mesh->its.vertices[face[k]].cast<double>();
            Vec3d n = (v[1] - v[0]).cross(v[2] - v[0]);
            n       = n.norm() > 0. ? Vec3d(n.normalized() * 0.03) : Vec3d(Vec3d::Zero());
            if (trafo.matrix().block<3, 3>(0, 0).determinant() < 0.)
                n = -n;
            const int first = int(its.vertices.size());
            for (int k = 0; k < 3; ++k)
                its.vertices.push_back((v[k] + n).cast<float>());
            its.indices.emplace_back(first, first + 1, first + 2);
        }
    }
    m_picked_model.init_from(its);
}

void GLGizmoWorkshop::on_render()
{
    if (m_tab != Tab::Acid || m_acid_everywhere || !m_picked_model.is_initialized())
        return;
    const auto &shader = wxGetApp().get_shader("flat");
    if (!shader)
        return;
    glsafe(::glEnable(GL_DEPTH_TEST));
    glsafe(::glEnable(GL_BLEND));
    glsafe(::glDisable(GL_CULL_FACE));
    wxGetApp().bind_shader(shader);
    const Camera &camera = wxGetApp().plater()->get_camera();
    shader->set_uniform("view_model_matrix", camera.get_view_matrix());
    shader->set_uniform("projection_matrix", camera.get_projection_matrix());
    m_picked_model.set_color({ 1.f, 0.45f, 0.05f, 0.75f });
    m_picked_model.render_geometry();
    wxGetApp().unbind_shader();
    glsafe(::glEnable(GL_CULL_FACE));
    glsafe(::glDisable(GL_BLEND));
}

void GLGizmoWorkshop::draw_strokes() const
{
    const Camera &camera = wxGetApp().plater()->get_camera();
    ImDrawList   *list   = ImGui::GetBackgroundDrawList();
    const float   width  = 2.5f * m_imgui->get_style_scaling();
    for (const DrawPlane &plane : m_planes)
        for (const Workshop::Stroke &stroke : plane.strokes) {
            std::vector<Vec3d> world;
            for (const Vec2d &p : stroke.points)
                world.push_back(plane.at(p));
            std::vector<ImVec2> screen;
            for (const Point &p : CameraUtils::project(camera, world))
                screen.emplace_back(float(p.x()), float(p.y()));
            if (screen.size() < 2)
                continue;
            list->AddPolyline(screen.data(), int(screen.size()), IM_COL32(0, 0, 0, 150), stroke.closed, width * 2.f);
            list->AddPolyline(screen.data(), int(screen.size()), IM_COL32(255, 115, 13, 255), stroke.closed, width);
        }
}

void GLGizmoWorkshop::render_draw_tab(float width)
{
    ImGui::AlignTextToFramePadding();
    m_imgui->text(_L("Draw"));
    const std::pair<Pen, wxString> pens[] = { { Pen::Line, _L("Line") }, { Pen::Freehand, _L("Freehand") }, { Pen::Loop, _L("Loop") }, { Pen::Circle, _L("Circle") } };
    for (const auto &[pen, label] : pens) {
        ImGui::SameLine();
        if (m_imgui->radio_button(label, m_pen == pen))
            m_pen = pen;
    }
    m_imgui->text_wrapped(_L("Drag over the model to draw. Lines run on straight past both ends. Hold Shift for exact angles. Hold Ctrl (Cmd on Mac) while dragging to turn the view."), width);

    ImGui::AlignTextToFramePadding();
    m_imgui->text(_L("Gap"));
    ImGui::SameLine(width * 0.35f);
    ImGui::PushItemWidth(width * 0.3f);
    ImGui::BBLDragFloat("##workshop_gap", &m_gap, 0.01f, 0.f, 20.f, "%.2f mm");
    ImGui::PopItemWidth();
    m_gap = std::clamp(m_gap, 0.f, 20.f);
    m_imgui->bbl_checkbox(_L("Straighten the cut when nearly facing the model"), m_snap_axis);

    m_imgui->disabled_begin(stroke_count() == 0);
    if (m_imgui->button(_L("Undo last line")))
        undo_last();
    ImGui::SameLine();
    if (m_imgui->button(_L("Clear"))) {
        m_planes.clear();
        m_drawing = false;
    }
    m_imgui->disabled_end();
}

void GLGizmoWorkshop::render_color_tab(float width)
{
    if (m_painted.empty()) {
        m_imgui->text_wrapped(_L("Nothing is painted in a second color yet. Paint the model first, then come back here."), width);
    } else {
        std::string list;
        for (int e : m_painted)
            list += (list.empty() ? "" : ", ") + std::to_string(e);
        m_imgui->text_wrapped(GUI::format_wxstr(_L("Painted filaments: %1%. Each one becomes its own part."), list), width);
    }
    if (m_imgui->button(_L("Open color painting")))
        wxGetApp().CallAfter([this]() {
            GLGizmosManager &manager = m_parent.get_gizmos_manager();
            if (manager.get_current_type() == GLGizmosManager::EType::Workshop)
                manager.open_gizmo(GLGizmosManager::EType::MmuSegmentation);
        });
    ImGui::AlignTextToFramePadding();
    m_imgui->text(_L("Depth"));
    ImGui::SameLine(width * 0.35f);
    ImGui::PushItemWidth(width * 0.3f);
    ImGui::BBLDragFloat("##workshop_depth", &m_color_depth, 0.05f, 0.1f, 100.f, "%.2f mm");
    ImGui::PopItemWidth();
    m_color_depth = std::clamp(m_color_depth, 0.1f, 100.f);
}

void GLGizmoWorkshop::render_acid_tab(float width)
{
    ImGui::AlignTextToFramePadding();
    m_imgui->text(_L("Eat away"));
    ImGui::SameLine(width * 0.35f);
    ImGui::PushItemWidth(width * 0.3f);
    ImGui::BBLDragFloat("##workshop_acid", &m_acid_amount, 0.01f, 0.01f, 20.f, "%.2f mm");
    ImGui::PopItemWidth();
    m_acid_amount = std::clamp(m_acid_amount, 0.01f, 20.f);

    if (m_imgui->radio_button(_L("Every surface"), m_acid_everywhere))
        m_acid_everywhere = true;
    ImGui::SameLine();
    if (m_imgui->radio_button(_L("Only faces I pick"), !m_acid_everywhere))
        m_acid_everywhere = false;

    if (m_acid_everywhere) {
        m_imgui->text_wrapped(_L("The outside shrinks and holes grow. The amount comes off each surface, so a hole gets wider by twice that."), width);
    } else {
        m_imgui->text_wrapped(_L("Click a face or a hole to pick it, click again to drop it."), width);
        ImGui::AlignTextToFramePadding();
        m_imgui->text(_L("Follow curves"));
        ImGui::SameLine(width * 0.35f);
        ImGui::PushItemWidth(width * 0.3f);
        ImGui::BBLDragFloat("##workshop_angle", &m_pick_angle, 0.5f, 0.5f, 80.f, "%.0f°");
        ImGui::PopItemWidth();
        m_pick_angle = std::clamp(m_pick_angle, 0.5f, 80.f);
        m_imgui->disabled_begin(picked_count() == 0);
        if (m_imgui->button(_L("Clear picked faces"))) {
            for (Target &target : m_targets)
                target.picked.clear();
            m_picked_model.reset();
        }
        m_imgui->disabled_end();
    }
}

void GLGizmoWorkshop::on_render_input_window(float x, float y, float bottom_limit)
{
    if (m_tab == Tab::Draw)
        draw_strokes();

    y = std::min(y, bottom_limit - m_imgui->scaled(20.f));
    GizmoImguiSetNextWIndowPos(x, y, ImGuiCond_Always, 0.0f, 0.0f);
    ImGuiWrapper::push_toolbar_style(m_parent.get_scale());
    GizmoImguiBegin(get_name(), ImGuiWindowFlags_NoMove | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar);

    const float width = m_imgui->scaled(22.f);

    const std::pair<Tab, wxString> tabs[] = { { Tab::Draw, _L("Draw cut") }, { Tab::Color, _L("Color cut") }, { Tab::Acid, _L("Acid") } };
    for (const auto &[tab, label] : tabs) {
        if (tab != Tab::Draw)
            ImGui::SameLine();
        if (m_imgui->radio_button(label, m_tab == tab) && m_tab != tab) {
            m_tab     = tab;
            m_drawing = m_picking = false;
        }
    }
    ImGui::Separator();

    switch (m_tab) {
    case Tab::Draw: render_draw_tab(width); break;
    case Tab::Color: render_color_tab(width); break;
    case Tab::Acid: render_acid_tab(width); break;
    }

    ImGui::Separator();
    if (m_tab != Tab::Acid) {
        m_imgui->text(_L("After cutting"));
        if (m_imgui->radio_button(_L("Parts of one object"), !m_separate_objects))
            m_separate_objects = false;
        ImGui::SameLine();
        if (m_imgui->radio_button(_L("Separate objects"), m_separate_objects))
            m_separate_objects = true;
    }
    bool floating = ModelObject::floating_allowed();
    if (m_imgui->bbl_checkbox(_L("Let objects float (never drop to the bed)"), floating))
        wxGetApp().CallAfter([floating]() { wxGetApp().set_objects_may_float(floating); });

    const bool ready = !m_busy && !m_targets.empty() &&
                       (m_tab == Tab::Draw ? stroke_count() > 0 && !m_drawing : m_tab == Tab::Color ? !m_painted.empty() : m_acid_everywhere || picked_count() > 0);
    m_imgui->disabled_begin(!ready);
    if (m_imgui->button(m_tab == Tab::Acid ? _L("Apply acid") : _L("Cut"))) {
        // Not from inside the render pass: the operation changes the scene and may open dialogs.
        m_busy = true;
        wxGetApp().CallAfter([this, tab = m_tab]() {
            m_busy = false;
            if (m_state != On)
                return;
            switch (tab) {
            case Tab::Draw: apply_draw(); break;
            case Tab::Color: apply_color(); break;
            case Tab::Acid: apply_acid(); break;
            }
        });
    }
    m_imgui->disabled_end();

    GizmoImguiEnd();
    ImGuiWrapper::pop_toolbar_style();
}

// ---------------------------------------------------------------- operations

void GLGizmoWorkshop::run(const std::string &snapshot, bool warn_about_paint, Operation operation)
{
    Plater   *plater  = wxGetApp().plater();
    const int obj_idx = m_parent.get_selection().get_object_idx();
    const int instance = m_target_instance;
    if (obj_idx < 0 || obj_idx >= int(plater->model().objects.size()))
        return;
    const ModelObject *object = plater->model().objects[obj_idx];
    if (object->id() != m_target_object || instance < 0 || instance >= int(object->instances.size()))
        return;
    if (warn_about_paint && (object->is_mm_painted() || object->is_fuzzy_skin_painted() || object->is_fdm_support_painted() || object->is_seam_painted()))
        if (!wxGetApp().confirm_mesh_paint_warning())
            return;

    Model       result;
    std::string note, error;
    {
        wxBusyCursor wait;
        try {
            operation(*object, instance, result, note);
        } catch (const std::exception &ex) {
            error = ex.what();
        }
    }
    if (error.empty() && result.objects.empty())
        error = note.empty() ? _u8L("Nothing was changed.") : note;
    if (!error.empty()) {
        BOOST_LOG_TRIVIAL(warning) << "Workshop: " << error;
        MessageDialog(plater, from_u8(error), _L("Workshop"), wxOK | wxICON_WARNING).ShowModal();
        return; // the tool stays open, with everything the user drew or picked
    }

    m_parent.reset_all_gizmos();
    {
        Plater::TakeSnapshot take(plater, snapshot);
        plater->apply_cut_object_to_model(size_t(obj_idx), result.objects);
    }
    if (!note.empty())
        MessageDialog(plater, from_u8(note), _L("Workshop"), wxOK | wxICON_INFORMATION).ShowModal();
}

void GLGizmoWorkshop::apply_draw()
{
    // Copies: run() closes the tool, which clears them.
    const std::vector<DrawPlane> planes = m_planes;
    std::vector<const ModelVolume *> volumes;
    for (const Target &target : m_targets)
        volumes.push_back(target.volume);
    const double gap      = m_gap;
    const bool   separate = m_separate_objects;

    run("Draw cut", false, [=](const ModelObject &object, int instance, Model &out, std::string &note) {
        std::vector<Workshop::NewPart> parts;
        for (const ModelVolume *volume : volumes) {
            const indexed_triangle_set        whole  = Workshop::world_mesh(object, instance, *volume);
            std::vector<indexed_triangle_set> pieces = { whole };
            BoundingBoxf3                     box;
            for (const Vec3f &v : whole.vertices)
                box.merge(v.cast<double>());
            for (const DrawPlane &plane : planes) {
                BoundingBoxf view;
                double       reach = 0.;
                for (int c = 0; c < 8; ++c) {
                    const Vec3d corner(c & 1 ? box.max.x() : box.min.x(), c & 2 ? box.max.y() : box.min.y(), c & 4 ? box.max.z() : box.min.z());
                    const Vec3d d = corner - plane.origin;
                    view.merge(Vec2d(d.dot(plane.u), d.dot(plane.v)));
                    reach = std::max(reach, std::abs(d.dot(plane.axis)));
                }
                reach += 1.;
                const auto cutters = Workshop::make_stroke_cutters(
                    plane.strokes, view, [&plane, reach](const Vec2d &p) { return std::make_pair(Vec3d(plane.at(p) - reach * plane.axis), Vec3d(plane.at(p) + reach * plane.axis)); }, gap);
                if (cutters.size() < 2)
                    continue;
                std::vector<indexed_triangle_set> next;
                for (const indexed_triangle_set &piece : pieces)
                    for (indexed_triangle_set &p : Workshop::cut_with_cutters(piece, cutters, gap > 0.))
                        next.push_back(std::move(p));
                pieces = std::move(next);
            }
            if (pieces.size() == 1 && gap <= 0.)
                continue; // the lines missed this part
            for (size_t i = 0; i < pieces.size(); ++i) {
                Workshop::NewPart part;
                part.source = volume;
                part.mesh   = std::move(pieces[i]);
                part.name   = volume->name + "_" + std::to_string(i + 1);
                parts.push_back(std::move(part));
            }
        }
        if (parts.empty()) {
            note = _u8L("The lines do not cut the model in two. Draw all the way across it, or draw a loop on it.");
            return;
        }
        Workshop::assemble_result(out, object, instance, parts, separate, true);
    });
}

void GLGizmoWorkshop::apply_color()
{
    std::vector<const ModelVolume *> volumes;
    for (const Target &target : m_targets)
        volumes.push_back(target.volume);
    const double depth    = m_color_depth;
    const bool   separate = m_separate_objects;

    run("Color cut", false, [=](const ModelObject &object, int instance, Model &out, std::string &note) {
        std::vector<Workshop::NewPart> parts;
        bool                           reduced = false;
        for (const ModelVolume *volume : volumes) {
            indexed_triangle_set                    unpainted;
            const std::vector<Workshop::ColorPatch> patches = Workshop::painted_patches(object, instance, *volume, unpainted);
            if (patches.empty())
                continue;
            Workshop::ColorCut cut = Workshop::cut_colors(Workshop::world_mesh(object, instance, *volume), patches, unpainted, depth);
            if (cut.pieces.empty())
                continue;
            reduced |= cut.reduced;
            if (!cut.body.indices.empty()) {
                Workshop::NewPart part;
                part.source = volume;
                part.mesh   = std::move(cut.body);
                parts.push_back(std::move(part));
            }
            for (auto &[extruder, mesh] : cut.pieces) {
                Workshop::NewPart part;
                part.source   = volume;
                part.mesh     = std::move(mesh);
                part.extruder = extruder;
                part.name     = volume->name + "_color" + std::to_string(extruder);
                parts.push_back(std::move(part));
            }
        }
        if (parts.empty()) {
            note = _u8L("No painted color could be cut out.");
            return;
        }
        if (reduced)
            note = _u8L("Some spots curve too tightly for this depth, so the color is thinner there.");
        Workshop::assemble_result(out, object, instance, parts, separate, false);
    });
}

void GLGizmoWorkshop::apply_acid()
{
    std::vector<std::pair<const ModelVolume *, std::vector<int>>> work;
    for (const Target &target : m_targets)
        if (m_acid_everywhere || !target.picked.empty())
            work.emplace_back(target.volume, std::vector<int>(target.picked.begin(), target.picked.end()));
    const double amount     = m_acid_amount;
    const bool   everywhere = m_acid_everywhere;

    run("Acid", false, [=](const ModelObject &object, int instance, Model &out, std::string &note) {
        std::vector<Workshop::NewPart> parts;
        bool                           reduced = false, approximated = false, dissolved = false;
        for (const auto &[volume, facets] : work) {
            const indexed_triangle_set mesh = Workshop::world_mesh(object, instance, *volume);
            Workshop::AcidResult       acid = everywhere ? Workshop::erode_all(mesh, amount) : Workshop::erode_facets(mesh, facets, amount);
            if (acid.mesh.indices.empty()) {
                dissolved = true;
                continue;
            }
            reduced |= acid.reduced;
            approximated |= acid.approximated;
            Workshop::NewPart part;
            part.source = volume;
            part.mesh   = std::move(acid.mesh);
            parts.push_back(std::move(part));
        }
        if (dissolved) {
            note = _u8L("That would eat a whole part away. Use a smaller amount.");
            return;
        }
        if (reduced)
            note = _u8L("Some spots curve too tightly for this amount, so less was eaten away there.");
        else if (approximated)
            note = _u8L("The shape was too complex for an exact result, so inner corners came out slightly rounded.");
        Workshop::assemble_result(out, object, instance, parts, false, true);
    });
}

} // namespace GUI
} // namespace Slic3r
