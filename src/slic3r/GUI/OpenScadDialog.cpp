// boost::process has to come before anything that pulls in the Windows headers.
#include <boost/process.hpp>
#ifdef _WIN32
#include <boost/process/windows.hpp>
#endif

#include "OpenScadDialog.hpp"

#include "GUI.hpp"
#include "GUI_App.hpp"
#include "GLCanvas3D.hpp"
#include "I18N.hpp"
#include "MsgDialog.hpp"
#include "Plater.hpp"
#include "format.hpp"

#include "libslic3r/AppConfig.hpp"
#include "libslic3r/Log.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Utils.hpp"

#include <boost/filesystem.hpp>
#include <boost/nowide/fstream.hpp>

#include <wx/button.h>
#include <wx/filedlg.h>
#include <wx/sizer.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>

#include <atomic>
#include <sstream>
#include <thread>

namespace fs = boost::filesystem;
namespace bp = boost::process;

namespace Slic3r {
namespace GUI {

static const char *EXAMPLE = "// Sizes in mm. Change a number and press \"Run and update\".\n"
                             "width  = 30;\n"
                             "depth  = 20;\n"
                             "height = 8;\n"
                             "hole   = 6;\n"
                             "\n"
                             "difference() {\n"
                             "    cube([width, depth, height], center = true);\n"
                             "    cylinder(d = hole, h = height + 1, center = true, $fn = 64);\n"
                             "}\n";

static std::string read_text(const fs::path &path)
{
    boost::nowide::ifstream in(path.string(), std::ios::binary);
    std::stringstream       text;
    text << in.rdbuf();
    return text.str();
}

static bool write_text(const fs::path &path, const std::string &text)
{
    boost::nowide::ofstream out(path.string(), std::ios::binary | std::ios::trunc);
    out << text;
    return bool(out);
}

static fs::path draft_path() { return fs::path(data_dir()) / "openscad_draft.scad"; }

std::string find_openscad()
{
    boost::system::error_code ec;
    const std::string configured = wxGetApp().app_config->get("openscad_path");
    if (!configured.empty() && fs::is_regular_file(configured, ec))
        return configured;
    // The copy that ships inside the app comes first: it is known to work with it.
#if defined(__APPLE__)
    const fs::path bundled = fs::path(resources_dir()) / "OpenSCAD.app/Contents/MacOS/OpenSCAD";
#elif defined(_WIN32)
    const fs::path bundled = fs::path(resources_dir()) / "openscad/openscad.com";
#else
    const fs::path bundled = fs::path(resources_dir()) / "openscad/openscad";
#endif
    if (fs::is_regular_file(bundled, ec))
        return bundled.string();
    std::vector<fs::path> places;
#if defined(__APPLE__)
    places = { "/Applications/OpenSCAD.app/Contents/MacOS/OpenSCAD", "/opt/homebrew/bin/openscad", "/usr/local/bin/openscad" };
    if (const char *home = std::getenv("HOME"))
        places.push_back(fs::path(home) / "Applications/OpenSCAD.app/Contents/MacOS/OpenSCAD");
#elif defined(_WIN32)
    // The .com variant is the console program, it does not open a window.
    places = { "C:/Program Files/OpenSCAD/openscad.com", "C:/Program Files (x86)/OpenSCAD/openscad.com" };
#else
    places = { "/usr/bin/openscad", "/usr/local/bin/openscad", "/snap/bin/openscad" };
#endif
    for (const fs::path &place : places)
        if (fs::is_regular_file(place, ec))
            return place.string();
    const fs::path in_path = bp::search_path("openscad");
    return in_path.string();
}

// One run of OpenSCAD. Shared with the worker thread, so it can outlive the dialog.
struct OpenScadDialog::Job
{
    std::string       program;
    fs::path          folder;  // private temporary folder, removed with the job
    fs::path          source;
    fs::path          working_dir;
    fs::path          stl;
    std::string       log;
    int               exit_code { -1 };
    std::atomic<bool> done { false };
    std::atomic<bool> cancel { false };

    ~Job()
    {
        boost::system::error_code ec;
        fs::remove_all(folder, ec);
    }

    void execute()
    {
        const fs::path log_file = folder / "log.txt";
        try {
            bp::child process(program, "-o", stl.string(), source.string(), bp::start_dir = working_dir.string(),
                              bp::std_in < bp::null, (bp::std_out & bp::std_err) > log_file.string()
#ifdef _WIN32
                              , bp::windows::hide
#endif
            );
            while (process.running()) {
                if (cancel) {
                    process.terminate();
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
            process.wait();
            exit_code = cancel ? -1 : process.exit_code();
        } catch (const std::exception &ex) {
            log = ex.what();
        }
        log += read_text(log_file);
        done = true;
    }
};

OpenScadDialog::OpenScadDialog(wxWindow *parent)
    : DPIDialog(parent, wxID_ANY, _L("OpenSCAD"), wxDefaultPosition, wxDefaultSize, wxDEFAULT_DIALOG_STYLE | wxRESIZE_BORDER), m_timer(this)
{
    SetBackgroundColour(*wxWHITE);
    auto *sizer = new wxBoxSizer(wxVERTICAL);

    const wxFont mono(wxFontInfo(12).Family(wxFONTFAMILY_TELETYPE));
    m_code = new wxTextCtrl(this, wxID_ANY, wxEmptyString, wxDefaultPosition, wxSize(FromDIP(620), FromDIP(380)), wxTE_MULTILINE | wxTE_DONTWRAP | wxTE_PROCESS_TAB | wxTE_RICH2);
    m_code->SetFont(mono);
#ifdef __WXOSX__
    m_code->OSXDisableAllSmartSubstitutions(); // curly quotes are not valid OpenSCAD
#endif
    m_log = new wxTextCtrl(this, wxID_ANY, wxEmptyString, wxDefaultPosition, wxSize(-1, FromDIP(110)), wxTE_MULTILINE | wxTE_READONLY | wxTE_DONTWRAP);
    m_log->SetFont(mono);

    auto *files  = new wxBoxSizer(wxHORIZONTAL);
    auto *open   = new wxButton(this, wxID_ANY, _L("Open file"));
    auto *save   = new wxButton(this, wxID_ANY, _L("Save as"));
    files->Add(open, 0, wxRIGHT, FromDIP(8));
    files->Add(save, 0);

    auto *buttons = new wxBoxSizer(wxHORIZONTAL);
    m_stop        = new wxButton(this, wxID_ANY, _L("Stop"));
    m_run_new     = new wxButton(this, wxID_ANY, _L("Run and add as new"));
    m_run         = new wxButton(this, wxID_ANY, _L("Run and update"));
    m_run->SetToolTip(_L("Replaces the object made by the last run. The first run adds it to the plate."));
    buttons->AddStretchSpacer();
    buttons->Add(m_stop, 0, wxRIGHT, FromDIP(8));
    buttons->Add(m_run_new, 0, wxRIGHT, FromDIP(8));
    buttons->Add(m_run, 0);

    sizer->Add(files, 0, wxEXPAND | wxALL, FromDIP(12));
    sizer->Add(m_code, 1, wxEXPAND | wxLEFT | wxRIGHT, FromDIP(12));
    sizer->Add(new wxStaticText(this, wxID_ANY, _L("Messages from OpenSCAD")), 0, wxLEFT | wxTOP, FromDIP(12));
    sizer->Add(m_log, 0, wxEXPAND | wxLEFT | wxRIGHT | wxTOP, FromDIP(12));
    sizer->Add(buttons, 0, wxEXPAND | wxALL, FromDIP(12));
    SetSizerAndFit(sizer);
    CenterOnParent();

    boost::system::error_code ec;
    m_code->ChangeValue(fs::exists(draft_path(), ec) ? from_u8(read_text(draft_path())) : from_u8(EXAMPLE));
    set_running(false);

    open->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) {
        wxFileDialog dialog(this, _L("Open an OpenSCAD file"), wxEmptyString, wxEmptyString, "OpenSCAD (*.scad)|*.scad", wxFD_OPEN | wxFD_FILE_MUST_EXIST);
        if (dialog.ShowModal() == wxID_OK)
            open_file(into_path(dialog.GetPath()));
    });
    save->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) {
        wxFileDialog dialog(this, _L("Save the code"), from_path(m_file.parent_path()), m_file.empty() ? wxString("model.scad") : from_path(m_file.filename()),
                            "OpenSCAD (*.scad)|*.scad", wxFD_SAVE | wxFD_OVERWRITE_PROMPT);
        if (dialog.ShowModal() != wxID_OK)
            return;
        const fs::path path = into_path(dialog.GetPath());
        if (write_text(path, into_u8(m_code->GetValue()))) {
            m_file = path;
            SetTitle(_L("OpenSCAD") + " - " + from_path(m_file.filename()));
        } else
            show_error(this, _L("The file could not be saved."));
    });
    m_run->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { m_as_new = false; run(); });
    m_run_new->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { m_as_new = true; run(); });
    m_stop->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { stop(); });
    Bind(wxEVT_TIMER, [this](wxTimerEvent &) { on_timer(); });
    // Closing only hides the window, so the code is still there next time.
    Bind(wxEVT_CLOSE_WINDOW, [this](wxCloseEvent &evt) {
        save_draft();
        if (evt.CanVeto()) {
            evt.Veto();
            Hide();
        } else
            evt.Skip();
    });
    wxGetApp().UpdateDlgDarkUI(this);
}

OpenScadDialog::~OpenScadDialog() { stop(); }

void OpenScadDialog::on_dpi_changed(const wxRect &)
{
    Fit();
    Refresh();
}

void OpenScadDialog::save_draft() const { write_text(draft_path(), into_u8(m_code->GetValue())); }

void OpenScadDialog::open_file(const fs::path &path)
{
    if (m_job)
        return;
    m_file = path;
    m_code->ChangeValue(from_u8(read_text(path)));
    m_log->Clear();
    m_object = ObjectID();
    SetTitle(_L("OpenSCAD") + " - " + from_path(path.filename()));
}

void OpenScadDialog::set_running(bool running)
{
    m_run->Enable(!running);
    m_run_new->Enable(!running);
    m_stop->Enable(running);
    m_code->SetEditable(!running);
}

bool OpenScadDialog::ask_for_openscad(std::string &program)
{
    MessageDialog info(this, _L("OpenSCAD was not found on this computer. It is a free program that has to be installed once, from openscad.org.\n\nIf it is already installed, choose where it is."),
                       _L("OpenSCAD"), wxOK | wxCANCEL | wxICON_INFORMATION);
    if (info.ShowModal() != wxID_OK)
        return false;
    wxFileDialog dialog(this, _L("Choose the OpenSCAD program"), wxEmptyString, wxEmptyString, wxFileSelectorDefaultWildcardStr, wxFD_OPEN | wxFD_FILE_MUST_EXIST);
    if (dialog.ShowModal() != wxID_OK)
        return false;
    fs::path path = into_path(dialog.GetPath());
#ifdef __APPLE__
    if (path.extension() == ".app")
        path = path / "Contents/MacOS/OpenSCAD";
#endif
    program = path.string();
    wxGetApp().app_config->set("openscad_path", program);
    return true;
}

void OpenScadDialog::run()
{
    if (m_job)
        return;
    save_draft();
    std::string program = find_openscad();
    if (program.empty() && !ask_for_openscad(program))
        return;

    auto job     = std::make_shared<Job>();
    job->program = program;
    job->folder  = fs::temp_directory_path() / fs::unique_path("bambu_scad_%%%%-%%%%-%%%%");
    boost::system::error_code ec;
    fs::create_directories(job->folder, ec);
    const std::string name = m_file.empty() ? "openscad" : m_file.stem().string();
    job->stl               = job->folder / (name + ".stl");
    job->working_dir       = m_file.empty() ? job->folder : m_file.parent_path();
    // include <...>, use <...> and import() are looked up next to the source, so a file opened from disk runs from there.
    job->source = m_file.empty() ? job->folder / (name + ".scad") : job->working_dir / fs::unique_path(".bambu_%%%%%%%%.scad");
    if (!write_text(job->source, into_u8(m_code->GetValue()))) {
        // Read only folder: run from the temporary one, only relative includes will be missing.
        job->source = job->folder / (name + ".scad");
        if (!write_text(job->source, into_u8(m_code->GetValue()))) {
            show_error(this, _L("The code could not be written to a temporary file."));
            return;
        }
    }
    m_log->ChangeValue(_L("Running..."));
    m_job = job;
    set_running(true);
    std::thread([job]() {
        job->execute();
        boost::system::error_code e;
        fs::remove(job->source, e);
    }).detach();
    m_timer.Start(100);
}

void OpenScadDialog::stop()
{
    if (m_job)
        m_job->cancel = true;
}

void OpenScadDialog::on_timer()
{
    if (!m_job || !m_job->done)
        return;
    m_timer.Stop();
    const std::shared_ptr<Job> job = std::move(m_job);
    m_job.reset();
    set_running(false);
    finish(*job);
}

void OpenScadDialog::finish(const Job &job)
{
    boost::system::error_code ec;
    m_log->ChangeValue(job.cancel ? _L("Stopped.") : from_u8(job.log));
    m_log->ShowPosition(m_log->GetLastPosition());
    if (job.cancel)
        return;
    if (job.exit_code != 0 || !fs::exists(job.stl, ec) || fs::file_size(job.stl, ec) == 0) {
        BOOST_LOG_TRIVIAL(warning) << "OpenSCAD failed with exit code " << job.exit_code;
        show_error(this, _L("OpenSCAD could not make a model from this code. The messages at the bottom of the window say why."));
        return;
    }
    add_to_plate(job.stl);
}

void OpenScadDialog::add_to_plate(const fs::path &stl)
{
    Plater                *plater  = wxGetApp().plater();
    const ModelObjectPtrs &objects = plater->model().objects;
    const auto             old     = m_as_new ? objects.end() : std::find_if(objects.begin(), objects.end(), [this](const ModelObject *o) { return o->id() == m_object; });

    if (old == objects.end()) {
        const std::vector<size_t> added = plater->load_files(std::vector<fs::path>{ stl }, LoadStrategy::LoadModel);
        m_object                        = added.empty() ? ObjectID() : plater->model().objects[added.front()]->id();
        return;
    }

    // Same place, same settings, new shape.
    Model result;
    try {
        result = Model::read_from_file(stl.string(), nullptr, nullptr, LoadStrategy::LoadModel);
    } catch (const std::exception &ex) {
        show_error(this, from_u8(ex.what()));
        return;
    }
    if (result.objects.empty())
        return;
    const ModelObject &before = **old;
    ModelObject       &after  = *result.objects.front();
    after.name                = before.name;
    after.config.assign_config(before.config);
    after.center_around_origin();
    after.clear_instances();
    for (size_t i = 0; i < before.instances.size(); ++i) {
        ModelInstance      *instance = after.add_instance(*before.instances[i]);
        const BoundingBoxf3 was      = before.instance_bounding_box(i);
        const BoundingBoxf3 is       = after.instance_bounding_box(i);
        instance->set_offset(instance->get_offset() + Vec3d(was.center().x() - is.center().x(), was.center().y() - is.center().y(), was.min.z() - is.min.z()));
    }
    after.invalidate_bounding_box();
    const size_t         index = size_t(old - objects.begin());
    Plater::TakeSnapshot snapshot(plater, "Update from OpenSCAD");
    plater->canvas3D()->reset_all_gizmos();
    plater->apply_cut_object_to_model(index, result.objects);
    m_object = plater->model().objects.back()->id();
}

} // namespace GUI
} // namespace Slic3r
