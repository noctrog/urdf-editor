#pragma once

#include <raylib.h>

namespace urdf {

// Parses a single locale-independent finite float from s into f. Returns false on failure.
bool tryParseFloat(const char* s, float& f);
// Parses three whitespace-separated finite floats from s into vec. Returns false on failure.
bool tryParseVec3(const char* s, Vector3& vec);
// Parses four whitespace-separated finite floats from s into vec. Returns false on failure.
bool tryParseVec4(const char* s, Vector4& vec);

}  // namespace urdf
