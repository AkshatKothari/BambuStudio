#ifndef slic3r_GUI_OpenScadDialog_hpp_
#define slic3r_GUI_OpenScadDialog_hpp_

#include "GUI_Utils.hpp"
#include "libslic3r/ObjectID.hpp"

#include <boost/filesystem/path.hpp>
#include <wx/timer.h>

#include <memory>

class wxTextCtrl;
class wxButton;

namespace Slic3r {
namespace GUI {

// Write OpenSCAD code, run it with the OpenSCAD installed on this computer, and get the result on the plate.
// Running it again updates the object in place.
class OpenScadDialog : public DPIDialog
{
public:
    explicit OpenScadDialog(wxWindow *parent);
    ~OpenScadDialog() override;

    void open_file(const boost::filesystem::path &path);

protected:
    void on_dpi_changed(const wxRect &suggested_rect) override;

private:
    struct Job;

    void run();
    void stop();
    void on_timer();
    void finish(const Job &job);
    void add_to_plate(const boost::filesystem::path &stl);
    void set_running(bool running);
    void save_draft() const;
    bool ask_for_openscad(std::string &program);

    wxTextCtrl *m_code { nullptr };
    wxTextCtrl *m_log { nullptr };
    wxButton   *m_run { nullptr };
    wxButton   *m_run_new { nullptr };
    wxButton   *m_stop { nullptr };
    wxTimer     m_timer;

    boost::filesystem::path m_file;            // where the code came from, empty for a draft
    ObjectID                m_object;          // what the last run put on the plate
    bool                    m_as_new { false };
    std::shared_ptr<Job>    m_job;
};

// Full path of the OpenSCAD program: the one chosen by the user, the one inside the app, or an installed one.
// Empty if there is none.
std::string find_openscad();

} // namespace GUI
} // namespace Slic3r

#endif // slic3r_GUI_OpenScadDialog_hpp_
