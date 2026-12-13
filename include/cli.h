#pragma once

#include <ostream>
#include <string>
#include <vector>

namespace cli {

// Returns true if argv contains headless CLI flags (so main() skips opening a GUI window).
bool shouldRunHeadless(int argc, char* argv[]);

// Prints headless CLI usage help to out.
void printUsage(std::ostream& out, const std::string& prog_name = "urdf-editor");

// Executes headless CLI commands (--validate, --stats, --self-collision, --export-urdf, etc.)
// without initializing OpenGL or opening a window.
//
// Args:
//   args: Command-line arguments excluding argv[0].
//   out: Stream for standard output (human-readable text or JSON).
//   err: Stream for error messages.
//
// Returns:
//   0 on success, 1 on load/validation/self-collision/export failure, 2 on invalid CLI usage.
int runHeadless(const std::vector<std::string>& args, std::ostream& out, std::ostream& err);

}  // namespace cli
