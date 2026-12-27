#pragma once

#include <istream>
#include <ostream>
#include <string>
#include <vector>

namespace cli {

// Returns true if argv invokes a headless CLI flag or subcommand (so main() skips opening a GUI
// window). GUI flags such as -v [level] and --agent-bridge return false.
//
// Args:
//   argc: Argument count from main().
//   argv: Argument vector from main() (argv[0] is the program name).
//
// Returns:
//   True when the process should execute in headless CLI mode rather than launching the GUI.
bool shouldRunHeadless(int argc, char* argv[]);

// Prints CLI usage help to out.
//
// Args:
//   out: Destination stream for formatted usage text.
//   prog_name: Executable display name interpolated into usage examples.
void printUsage(std::ostream& out, const std::string& prog_name = "urdf-editor");

// Executes headless CLI commands (structured headless subcommands, `live ...` IPC client commands,
// `capabilities`, and `skill`).
//
// Args:
//   args: Command-line arguments excluding argv[0].
//   out: Stream for standard output (human-readable text or JSON).
//   err: Stream for error messages.
//   in: Optional input stream used when reading JSON/batch payloads from stdin ('-').
//
// Returns:
//   0 on success, 1 on runtime/validation/self-collision/IPC failure, 2 on invalid CLI usage.
int runHeadless(const std::vector<std::string>& args, std::ostream& out, std::ostream& err,
                std::istream* in = nullptr);

}  // namespace cli
