#ifndef slic3r_GUI_PancakeSlicer_hpp_
#define slic3r_GUI_PancakeSlicer_hpp_

#include <boost/filesystem/path.hpp>

namespace Slic3r {
namespace GUI {

// PancakeSlicer (pancake.cooking) prints curved instead of only flat layers. It is a separate program that ships
// inside ours; the project is handed over as a .3mf file.

// The copy inside the app, or else an installed one. Empty if there is none.
boost::filesystem::path find_pancake_slicer();

// Opens everything on the plates in PancakeSlicer. Tells the user when that is not possible.
void open_in_pancake_slicer();

} // namespace GUI
} // namespace Slic3r

#endif // slic3r_GUI_PancakeSlicer_hpp_
