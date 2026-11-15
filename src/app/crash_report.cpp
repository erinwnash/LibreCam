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
  const std::string path = executable_dir() + "\\librecam-crash.txt";
  if (FILE* file = std::fopen(path.c_str(), "w")) {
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

void install_crash_report() {
  SetUnhandledExceptionFilter(on_exception);
  std::set_terminate(on_terminate);
  ULONG guarantee = 64 * 1024;  // room on this thread's stack to report a stack overflow
  SetThreadStackGuarantee(&guarantee);
}

}  // namespace LibreCam

#else

namespace LibreCam {
void install_crash_report() {}
}  // namespace LibreCam

#endif
