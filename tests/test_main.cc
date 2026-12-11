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
