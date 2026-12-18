#pragma once
#include "Camera.hpp"
#include "core/World.hpp"

// Index of the particle nearest to the mouse in the active view, or -1 if
// none is within `radius` pixels.
inline int pick(const World& w, const View& view, Vector2 mouse, float radius = 12) {
    const Frame& f = w.frames[view.frame];
    int best = -1;
    for (int i = 0; i < int(w.particles.size()); ++i) {
        Vector2 s = view.toScreen(f.toFramePos(w.particles[i].r, w.time));
        float d = std::hypot(s.x - mouse.x, s.y - mouse.y);
        if (d < radius) {
            radius = d;
            best = i;
        }
    }
    return best;
}
