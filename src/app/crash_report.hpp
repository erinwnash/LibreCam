#pragma once

// A crash leaves a readable record: on a fatal error the program writes what happened and the call stack to a plain
// text file (and to stderr), then lets the system handle the crash as usual. The window application has no console,
// so without this a crash leaves nothing to report. On the next start the window offers to make a problem report
// with it (docs/report/README.md); the trace holds function and module names, no data.
//
//   Windows  librecam-crash.txt next to the executable (DbgHelp: symbols and source lines when the PDB is there)
//   macOS    ~/Library/Caches/LibreCam/librecam-crash.txt (execinfo backtrace)
//   Linux    $XDG_CACHE_HOME/LibreCam/librecam-crash.txt, else ~/.cache/LibreCam/ (execinfo backtrace)

#include <filesystem>

namespace LibreCam {

/// Installs the handlers. Call once, first thing in main().
void install_crash_report();

/// Where the trace of a crash is written; empty when there is nowhere to write it.
[[nodiscard]] std::filesystem::path crash_trace_path();

}  // namespace LibreCam
