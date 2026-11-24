#include "crash_report.hpp"

#ifdef _WIN32

#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
// clang-format off
#include <windows.h>
#include <dbghelp.h>
// clang-format on

#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>

namespace LibreCam {

namespace {

constexpr int kMaxFrames = 64;
std::string g_trace_path;  // set when the handlers are installed, so nothing is worked out during a crash

std::string executable_dir() {
  char path[MAX_PATH] = {};
  const DWORD n = GetModuleFileNameA(nullptr, path, MAX_PATH);
  std::string dir(path, n);
  const std::size_t slash = dir.find_last_of("\\/");
  return slash == std::string::npos ? std::string(".") : dir.substr(0, slash);
}

void write_report(FILE* out, CONTEXT context, const char* why) {
  std::fprintf(out, "LibreCam crashed: %s\n", why);
  const HANDLE process = GetCurrentProcess();
  SymSetOptions(SYMOPT_LOAD_LINES | SYMOPT_UNDNAME | SYMOPT_DEFERRED_LOADS);
  const std::string dir = executable_dir();
  SymInitialize(process, dir.c_str(), TRUE);

  STACKFRAME64 frame = {};
  frame.AddrPC.Offset = context.Rip;
  frame.AddrFrame.Offset = context.Rbp;
  frame.AddrStack.Offset = context.Rsp;
  frame.AddrPC.Mode = frame.AddrFrame.Mode = frame.AddrStack.Mode = AddrModeFlat;

  alignas(SYMBOL_INFO) char buffer[sizeof(SYMBOL_INFO) + 256] = {};
  for (int i = 0; i < kMaxFrames; ++i) {
    if (!StackWalk64(IMAGE_FILE_MACHINE_AMD64, process, GetCurrentThread(), &frame, &context,
                     nullptr, SymFunctionTableAccess64, SymGetModuleBase64, nullptr) ||
        frame.AddrPC.Offset == 0) {
      break;
    }
    const DWORD64 address = frame.AddrPC.Offset;
    std::string module = "?";
    IMAGEHLP_MODULE64 info = {};
    info.SizeOfStruct = sizeof(info);
    if (SymGetModuleInfo64(process, address, &info)) {
      module = info.ModuleName;
    }
    auto* symbol = reinterpret_cast<SYMBOL_INFO*>(buffer);
    symbol->SizeOfStruct = sizeof(SYMBOL_INFO);
    symbol->MaxNameLen = 255;
    DWORD64 displacement = 0;
    const bool named = SymFromAddr(process, address, &displacement, symbol) != FALSE;
    IMAGEHLP_LINE64 line = {};
    line.SizeOfStruct = sizeof(line);
    DWORD line_displacement = 0;
    const bool lined = SymGetLineFromAddr64(process, address, &line_displacement, &line) != FALSE;
    std::fprintf(out, "  #%02d %s!%s +0x%llx", i, module.c_str(), named ? symbol->Name : "?",
                 static_cast<unsigned long long>(named ? displacement : 0));
    if (lined) {
      std::fprintf(out, "  (%s:%lu)", line.FileName, static_cast<unsigned long>(line.LineNumber));
    }
    std::fprintf(out, "  [0x%llx]\n", static_cast<unsigned long long>(address));
  }
  std::fflush(out);
}

void report(CONTEXT context, const char* why) {
  static volatile LONG entered = 0;
  if (InterlockedExchange(&entered, 1) != 0) {
    return;  // a crash while reporting a crash
  }
  if (FILE* file = std::fopen(g_trace_path.c_str(), "w")) {
    write_report(file, context, why);
    std::fclose(file);
  }
  write_report(stderr, context, why);
}

LONG WINAPI on_exception(EXCEPTION_POINTERS* info) {
  char why[160];
  const void* address = info->ExceptionRecord->ExceptionAddress;
  std::snprintf(why, sizeof(why), "exception 0x%08lx at %p",
                static_cast<unsigned long>(info->ExceptionRecord->ExceptionCode), address);
  report(*info->ContextRecord, why);
  return EXCEPTION_CONTINUE_SEARCH;  // the system still handles the crash as usual
}

void on_terminate() {
  CONTEXT context = {};
  RtlCaptureContext(&context);
  report(context, "std::terminate (an uncaught exception or abort)");
  std::abort();
}

}  // namespace

std::filesystem::path crash_trace_path() {
  return std::filesystem::path(executable_dir()) / "librecam-crash.txt";
}

void install_crash_report() {
  g_trace_path = crash_trace_path().string();
  SetUnhandledExceptionFilter(on_exception);
  std::set_terminate(on_terminate);
  ULONG guarantee = 64 * 1024;  // room on this thread's stack to report a stack overflow
  SetThreadStackGuarantee(&guarantee);
}

}  // namespace LibreCam

#else  // macOS and Linux

#include <execinfo.h>
#include <fcntl.h>
#include <signal.h>
#include <unistd.h>

#include <cstdlib>
#include <cstring>
#include <exception>
#include <string>
#include <system_error>

namespace LibreCam {

namespace {

constexpr int kMaxFrames = 64;
// Everything the handler needs is made before a crash: it may only call functions that are safe inside a signal
// handler (open, write, close, backtrace_symbols_fd), never allocate.
char g_path[4096] = {};
alignas(16) char g_alt_stack[64 * 1024];

void write_text(int fd, const char* text) {
  if (fd >= 0) {
    (void)!::write(fd, text, std::strlen(text));
  }
}

const char* signal_name(int sig) {
  switch (sig) {
    case SIGSEGV:
      return "signal SIGSEGV (bad memory access)";
    case SIGBUS:
      return "signal SIGBUS (bad memory access)";
    case SIGFPE:
      return "signal SIGFPE (arithmetic error)";
    case SIGILL:
      return "signal SIGILL (illegal instruction)";
    case SIGABRT:
      return "signal SIGABRT (abort: an uncaught exception, a failed check or std::terminate)";
    default:
      return "a fatal signal";
  }
}

void write_report(int fd, int sig) {
  void* frames[kMaxFrames];
  const int n = backtrace(frames, kMaxFrames);
  write_text(fd, "LibreCam crashed: ");
  write_text(fd, signal_name(sig));
  write_text(fd, "\n");
  backtrace_symbols_fd(frames, n, fd);
}

void on_signal(int sig) {
  static volatile sig_atomic_t entered = 0;
  if (entered == 0) {
    entered = 1;
    if (g_path[0] != '\0') {
      const int fd = ::open(g_path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
      if (fd >= 0) {
        write_report(fd, sig);
        ::close(fd);
      }
    }
    write_report(STDERR_FILENO, sig);
  }
  // The handler was installed to run once: the default action (a core file, the system's crash report) follows.
  ::raise(sig);
}

}  // namespace

std::filesystem::path crash_trace_path() {
  std::filesystem::path base;
#ifdef __APPLE__
  if (const char* home = std::getenv("HOME"); home != nullptr && *home != '\0') {
    base = std::filesystem::path(home) / "Library" / "Caches";
  }
#else
  if (const char* cache = std::getenv("XDG_CACHE_HOME"); cache != nullptr && *cache != '\0') {
    base = cache;
  } else if (const char* home = std::getenv("HOME"); home != nullptr && *home != '\0') {
    base = std::filesystem::path(home) / ".cache";
  }
#endif
  return base.empty() ? std::filesystem::path() : base / "LibreCam" / "librecam-crash.txt";
}

void install_crash_report() {
  const std::filesystem::path path = crash_trace_path();
  if (!path.empty()) {
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    const std::string text = path.string();
    if (!ec && text.size() < sizeof g_path) {
      std::memcpy(g_path, text.c_str(), text.size() + 1);
    }
  }
  // backtrace loads its unwinder on first use, which allocates: do that now, not inside the handler.
  void* prime[2];
  (void)backtrace(prime, 2);

  // A stack overflow leaves no stack to run the handler on: give it its own.
  stack_t alt{};
  alt.ss_sp = g_alt_stack;
  alt.ss_size = sizeof g_alt_stack;
  (void)sigaltstack(&alt, nullptr);

  struct sigaction action {};
  action.sa_handler = on_signal;
  sigemptyset(&action.sa_mask);
  action.sa_flags = SA_ONSTACK | SA_RESETHAND;
  for (int sig : {SIGSEGV, SIGBUS, SIGFPE, SIGILL, SIGABRT}) {
    (void)sigaction(sig, &action, nullptr);
  }
  // An uncaught exception ends in std::terminate, which aborts: the SIGABRT handler writes the trace.
  std::set_terminate([] { std::abort(); });
}

}  // namespace LibreCam

#endif
