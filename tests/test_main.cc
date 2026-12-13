#ifdef _WIN32
// Avoid Win32 GDI/User32 symbol collisions (Rectangle, CloseWindow, ShowCursor, DrawText)
// between doctest's <windows.h> include and <raylib.h>.
#define NOGDI
#define NOUSER
#endif

#define DOCTEST_CONFIG_IMPLEMENT
#include <doctest/doctest.h>
#include <raylib.h>

#include <loguru.hpp>

int main(int argc, char** argv) {
    // Keep unit test output quiet by suppressing routine INFO logs from raylib and loguru.
    SetTraceLogLevel(LOG_WARNING);
    loguru::g_stderr_verbosity = loguru::Verbosity_WARNING;

    doctest::Context context;
    context.applyCommandLine(argc, argv);
    return context.run();
}
