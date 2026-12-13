#pragma once

#ifdef __cplusplus
extern "C" {
#endif

// Accumulated trackpad gesture inputs since the previous frame.
typedef struct PlatformGestureDelta {
    float pinch_zoom;  // Magnification delta (positive = zoom in).
    float twist_deg;   // Two-finger rotation delta in degrees (CCW positive).
    int smart_zoom;    // Non-zero if a two-finger double-tap (Smart Zoom) occurred.
} PlatformGestureDelta;

#ifdef __APPLE__
// Registers native macOS AppKit trackpad gesture monitors for the process.
void installPlatformGestures(void);
// Returns and resets all gesture deltas accumulated since the last call.
PlatformGestureDelta consumePlatformGestures(void);
// Unregisters the native gesture monitors.
void removePlatformGestures(void);
#else
// No-op trackpad gesture stubs on platforms without native AppKit gesture monitors.
static inline void installPlatformGestures(void) {}
// Returns a zeroed PlatformGestureDelta on platforms without native gesture monitors.
static inline PlatformGestureDelta consumePlatformGestures(void) {
    PlatformGestureDelta zero = {0.0F, 0.0F, 0};
    return zero;
}
// No-op monitor teardown stub on platforms without native gesture monitors.
static inline void removePlatformGestures(void) {}
#endif

#ifdef __cplusplus
}
#endif
