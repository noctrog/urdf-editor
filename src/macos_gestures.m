#import <Cocoa/Cocoa.h>

#include <platform_gestures.h>

// Active AppKit local event monitor handle (nil when unregistered).
static id g_gesture_monitor = nil;
// Trackpad gesture deltas accumulated between frame polls.
static PlatformGestureDelta g_gesture_delta = {0.0F, 0.0F, 0};

void installPlatformGestures(void) {
    if (g_gesture_monitor != nil) return;
    const NSEventMask mask = NSEventMaskMagnify | NSEventMaskRotate | NSEventMaskSmartMagnify;
    g_gesture_monitor = [NSEvent
        addLocalMonitorForEventsMatchingMask:mask
                                     handler:^NSEvent*(NSEvent* event) {
                                       switch ([event type]) {
                                           case NSEventTypeMagnify:
                                               g_gesture_delta.pinch_zoom +=
                                                   (float)[event magnification];
                                               break;
                                           case NSEventTypeRotate:
                                               g_gesture_delta.twist_deg += (float)[event rotation];
                                               break;
                                           case NSEventTypeSmartMagnify:
                                               g_gesture_delta.smart_zoom = 1;
                                               break;
                                           default:
                                               break;
                                       }
                                       return event;
                                     }];
}

PlatformGestureDelta consumePlatformGestures(void) {
    PlatformGestureDelta out = g_gesture_delta;
    g_gesture_delta.pinch_zoom = 0.0F;
    g_gesture_delta.twist_deg = 0.0F;
    g_gesture_delta.smart_zoom = 0;
    return out;
}

void removePlatformGestures(void) {
    if (g_gesture_monitor != nil) {
        [NSEvent removeMonitor:g_gesture_monitor];
        g_gesture_monitor = nil;
    }
    g_gesture_delta.pinch_zoom = 0.0F;
    g_gesture_delta.twist_deg = 0.0F;
    g_gesture_delta.smart_zoom = 0;
}
