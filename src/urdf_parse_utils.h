#pragma once

#include <raylib.h>

namespace urdf {

// Internal string-to-math parsing helpers shared between URDF types and XML I/O.
bool tryParseFloat(const char* s, float& f);
bool tryParseVec3(const char* s, Vector3& vec);
bool tryParseVec4(const char* s, Vector4& vec);

}  // namespace urdf
