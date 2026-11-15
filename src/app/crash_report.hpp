#pragma once

// A crash leaves a readable record: on a fatal error the program writes the exception, the faulting
// address and a symbolised call stack to `librecam-crash.txt` next to the executable (and to
// stderr), then lets the system handle the crash as usual. The window application has no console,
// so without this a crash leaves nothing to report. Windows only; elsewhere it does nothing.

namespace LibreCam {

/// Installs the handlers. Call once, first thing in main().
void install_crash_report();

}  // namespace LibreCam
