// boost::process has to come before anything that pulls in the Windows headers.
#include <boost/process.hpp>

#include "PancakeSlicer.hpp"

#include "GUI.hpp"
#include "GUI_App.hpp"
#include "I18N.hpp"
#include "MsgDialog.hpp"
#include "Plater.hpp"

#include "libslic3r/AppConfig.hpp"
#include "libslic3r/Format/bbs_3mf.hpp"
#include "libslic3r/Log.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Utils.hpp"

#include <boost/filesystem.hpp>

#include <wx/utils.h>

#include <ctime>
#include <vector>

namespace fs = boost::filesystem;

namespace Slic3r {
namespace GUI {

fs::path find_pancake_slicer()
{
    const fs::path        resources(resources_dir());
    std::vector<fs::path> places;
#if defined(__APPLE__)
    places = { resources / "PancakeSlicer.app", "/Applications/PancakeSlicer.app" };
    if (const char *home = std::getenv("HOME"))
        places.push_back(fs::path(home) / "Applications/PancakeSlicer.app");
#elif defined(_WIN32)
    places = { resources / "pancakeslicer/PancakeSlicer.exe" };
    if (const char *local = std::getenv("LOCALAPPDATA"))
        places.push_back(fs::path(local) / "Programs/PancakeSlicer/PancakeSlicer.exe");
#else
    places = { resources / "pancakeslicer/pancakeslicer", "/opt/PancakeSlicer/pancakeslicer", "/usr/bin/pancakeslicer" };
#endif
    boost::system::error_code ec;
    for (const fs::path &place : places)
        if (fs::exists(place, ec))
            return place;
    return {};
}

// A fresh folder for each handover, because PancakeSlicer reads the file only once it is up. Leftovers of earlier days are removed.
static fs::path handover_folder()
{
    const fs::path            root = fs::temp_directory_path() / "bambu_to_pancake";
    boost::system::error_code ec;
    fs::create_directories(root, ec);
    std::vector<fs::path> old;
    for (fs::directory_iterator it(root, ec), end; !ec && it != end; it.increment(ec)) {
        boost::system::error_code time_ec;
        const std::time_t         written = fs::last_write_time(it->path(), time_ec);
        if (!time_ec && std::difftime(std::time(nullptr), written) > 24. * 3600.)
            old.push_back(it->path());
    }
    for (const fs::path &path : old)
        fs::remove_all(path, ec);
    const fs::path folder = root / fs::unique_path("%%%%-%%%%-%%%%");
    fs::create_directories(folder);
    return folder;
}

static void start(const fs::path &program, const fs::path &file = {})
{
#if defined(__APPLE__)
    // Through the system, so that a window that is already open gets the file instead of a second one starting.
    std::vector<std::string> args{ "-a", program.string() };
    if (!file.empty())
        args.push_back(file.string());
    boost::process::spawn("/usr/bin/open", boost::process::args(args));
#elif defined(_WIN32)
    std::vector<std::wstring> args;
    if (!file.empty())
        args.push_back(file.wstring());
    boost::process::spawn(program.wstring(), boost::process::args(args));
#else
    std::vector<std::string> args;
    if (!file.empty())
        args.push_back(file.string());
    boost::process::spawn(program.string(), boost::process::args(args));
#endif
}

void open_in_pancake_slicer()
{
    Plater *plater = wxGetApp().plater();
    if (plater == nullptr)
        return;
    const wxString title = _L("PancakeSlicer");
    if (plater->model().objects.empty()) {
        MessageDialog(plater, _L("There is nothing on the plate yet. Add a model first."), title, wxOK | wxICON_INFORMATION).ShowModal();
        return;
    }
    const fs::path program = find_pancake_slicer();
    if (program.empty()) {
        MessageDialog(plater, _L("PancakeSlicer was not found on this computer. You can get it from pancake.cooking."), title, wxOK | wxICON_INFORMATION).ShowModal();
        return;
    }

    try {
        // Without a printer, PancakeSlicer never finishes importing and its welcome window can't be clicked, so the printer comes first.
        AppConfig *config = wxGetApp().app_config;
        if (config->get("pancake_printer_ready") != "true") {
            start(program);
            MessageDialog first(plater, _L("PancakeSlicer is opening. The first time, it needs to know your printer:\n\n"
                                           "1. In PancakeSlicer, click \"Set up printer\" and follow the steps to the end.\n"
                                           "2. Come back here and click \"Send my model\"."),
                                title, wxOK | wxCANCEL | wxICON_INFORMATION);
            first.SetButtonLabel(wxID_OK, _L("Send my model"));
            if (first.ShowModal() != wxID_OK)
                return;
            config->set("pancake_printer_ready", "true");
        }
        wxBusyCursor wait;
        std::string  name = into_u8(plater->get_project_name());
        for (char &c : name)
            if (std::string("/\\:*?\"<>|").find(c) != std::string::npos)
                c = '_';
        const fs::path file = handover_folder() / ((name.empty() ? std::string("model") : name) + ".3mf");
        if (plater->export_3mf(file, SaveStrategy::Silence | SaveStrategy::SplitModel | SaveStrategy::ShareMesh) < 0 || !fs::exists(file)) {
            show_error(plater, _L("The project could not be handed over to PancakeSlicer."));
            return;
        }
        start(program, file);
    } catch (const std::exception &ex) {
        BOOST_LOG_TRIVIAL(error) << "PancakeSlicer: " << ex.what();
        show_error(plater, _L("PancakeSlicer could not be started."));
    }
}

} // namespace GUI
} // namespace Slic3r
