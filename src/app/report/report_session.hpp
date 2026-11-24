#pragma once

// A problem report of what a Session holds: the window's Help > Report a Problem and librecam-report both make one
// through this, so both carry the same fields. Plain C++, no Qt.

#include <nlohmann/json.hpp>
#include <map>

#include "librecam/report/report.hpp"
#include "session/session.hpp"

namespace librecam::report {

/// Per tracker id, per frame, the solve's reprojection error in pixels.
[[nodiscard]] std::map<int, std::map<int, double>> session_errors(const Session& session);

/// Numbers about the solve the session holds: poses, points, focal length, the last kept solve, the way up against
/// the cameras, and the spread of the errors.
[[nodiscard]] nlohmann::json session_solve_state(const Session& session);

/// A report input for the session's project and plate. `frames` reads the tracking image without touching the
/// session's tracking cache (Session::tracking_view), so it is safe while the window shows frames. `with_frames`
/// false leaves the plates unread (no score maps). The project pointer stays valid as long as the session does and
/// is not changed.
[[nodiscard]] ReportInput session_report_input(const Session& session, bool with_frames);

}  // namespace librecam::report
