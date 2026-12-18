#pragma once
#include "core/Vec2.hpp"
#include <raylib.h>

// The camera and everything else about how the world is shown.
// Named View because raylib already defines Camera.
struct View {
    Vec2 center;            // frame coordinates at the middle of the screen
    double zoom = 60;       // pixels per unit length
    int frame = 0;          // active frame, index into World::frames
    int selected = -1;      // selected particle, or -1
    bool trails = true;
    bool arrows = true;
    float forceScale = 20;  // pixels per unit force

    // Frame coordinates (y up) <-> screen pixels (y down).
    Vector2 toScreen(Vec2 p) const {
        return {float(GetScreenWidth() / 2 + (p.x - center.x) * zoom),
                float(GetScreenHeight() / 2 - (p.y - center.y) * zoom)};
    }
    Vec2 toFrame(Vector2 s) const {
        return {center.x + (s.x - GetScreenWidth() / 2) / zoom,
                center.y - (s.y - GetScreenHeight() / 2) / zoom};
    }
};
