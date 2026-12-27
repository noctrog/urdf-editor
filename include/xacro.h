#pragma once

#include <string>
#include <utility>
#include <vector>

namespace urdf {

// A <xacro:arg name="..." default="..."/> declaration discovered in a .xacro file.
struct XacroArg {
    // Argument identifier from the name="..." attribute.
    std::string name;
    // Default value string from default="..." (empty when omitted).
    std::string default_value;
    // True if a default attribute was explicitly present in XML.
    bool has_default = false;
};

// Result of invoking the external xacro CLI on a .xacro file.
struct XacroResult {
    // True if xacro exited cleanly and produced non-empty URDF XML.
    bool ok = false;
    // True when neither the xacro binary nor the Python module fallback was found.
    bool executable_not_found = false;
    // Expanded URDF XML captured from stdout when ok is true.
    std::string xml;
    // Error description or installation hint when ok is false.
    std::string error;
};

// Scans a .xacro file for <xacro:arg name="..." default="..."/> declarations so the editor can
// let the user review or override arguments before expansion.
std::vector<XacroArg> parseXacroArgs(const std::string& xacro_path);

// Expands a .xacro file into URDF XML by invoking the xacro CLI directly (no shell).
//
// Args:
//   xacro_path: Path to the input .xacro / .urdf.xacro file.
//   args: Optional (name, value) overrides passed as "name:=value".
//   executable: Executable name or path (defaults to "xacro", with Python module fallback).
//
// Returns:
//   XacroResult containing expanded URDF XML on success or error/not-found details on failure.
XacroResult expandXacroFile(const std::string& xacro_path,
                            const std::vector<std::pair<std::string, std::string>>& args = {},
                            const std::string& executable = "xacro");

// Returns a platform-specific installation hint when xacro is not found in PATH.
std::string xacroInstallHint();

// Returns a concise platform-specific command the user can copy to install xacro.
std::string xacroInstallCommand();

}  // namespace urdf
