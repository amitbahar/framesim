#include "Renderer.hpp"
#include <algorithm>
#include <raymath.h>
#include <vector>

static void arrow(Vector2 from, Vector2 to, Color color, float thick, bool dashed) {
    float len = Vector2Distance(from, to);
    if (len < 1) return;
    Vector2 dir = Vector2Scale(Vector2Subtract(to, from), 1 / len);
    auto at = [&](float s) { return Vector2Add(from, Vector2Scale(dir, std::min(s, len))); };

    float dash = dashed ? 7 : len, gap = dashed ? 5 : 0;
    for (float s = 0; s < len; s += dash + gap) DrawLineEx(at(s), at(s + dash), thick, color);
    for (float side : {-1.0f, 1.0f})  // arrowhead barbs
        DrawLineEx(to, Vector2Add(to, Vector2Scale(Vector2Rotate(dir, side * 2.6f), 10)), thick, color);
}

static void zigzag(Vector2 from, Vector2 to, Color color) {
    const int segments = 24;
    Vector2 along = Vector2Subtract(to, from);
    Vector2 side = Vector2Scale(Vector2Normalize({-along.y, along.x}), 5);
    Vector2 points[segments + 1];
    for (int i = 0; i <= segments; ++i) {
        float offset = i == 0 || i == segments ? 0 : i % 2 ? 1 : -1;
        points[i] = Vector2Add(Vector2Add(from, Vector2Scale(along, float(i) / segments)),
                               Vector2Scale(side, offset));
    }
    DrawLineStrip(points, segments + 1, color);
}

void drawScene(const World& w, const View& view) {
    const Frame& active = w.frames[view.frame];
    double t = w.time;

    // Active frame: full-screen axes through its origin.
    Vector2 o = view.toScreen({});
    DrawLineV({0, o.y}, {float(GetScreenWidth()), o.y}, DARKGRAY);
    DrawLineV({o.x, 0}, {o.x, float(GetScreenHeight())}, DARKGRAY);
    DrawText(active.name.c_str(), int(o.x) + 6, int(o.y) + 6, 10, GRAY);

    // Other frames: a small pair of axes at each origin.
    for (auto& f : w.frames) {
        if (&f == &active) continue;
        Vector2 s = view.toScreen(active.toFramePos(f.motion.R(t), t));
        for (Vec2 axis : {Vec2{1, 0}, Vec2{0, 1}}) {
            Vec2 d = active.toFrameVec(rotate(axis, f.motion.theta(t)), t);
            DrawLineV(s, {s.x + 14 * float(d.x), s.y - 14 * float(d.y)}, GRAY);
        }
        DrawText(f.name.c_str(), int(s.x) + 6, int(s.y) + 6, 10, GRAY);
    }

    // Trails: each world sample is transformed with the frame's pose at its own time.
    if (view.trails) {
        std::vector<Vector2> points;
        for (int i = 0; i < int(w.particles.size()); ++i) {
            points.clear();
            for (auto& s : w.particles[i].trail)
                points.push_back(view.toScreen(active.toFramePos(s.r, s.t)));
            DrawLineStrip(points.data(), int(points.size()), Fade(particleColor(i), 0.5f));
        }
    }

    // Springs, with a small square marking a fixed end.
    for (auto& spring : w.springs) {
        Vector2 a = view.toScreen(active.toFramePos(w.particles[spring.a].r, t));
        Vector2 b = view.toScreen(active.toFramePos(spring.b < 0 ? spring.anchor : w.particles[spring.b].r, t));
        zigzag(a, b, LIGHTGRAY);
        if (spring.b < 0) DrawRectangleV({b.x - 4, b.y - 4}, {8, 8}, LIGHTGRAY);
    }

    for (int i = 0; i < int(w.particles.size()); ++i) {
        Vector2 s = view.toScreen(active.toFramePos(w.particles[i].r, t));
        DrawCircleV(s, 6, particleColor(i));
        if (i == view.selected) DrawCircleLinesV(s, 10, RAYWHITE);
    }

    // Forces on the selected particle: net (thick), real (solid), fictitious (dashed).
    if (view.arrows && view.selected >= 0) {
        const Particle& p = w.particles[view.selected];
        Vector2 s = view.toScreen(active.toFramePos(p.r, t));
        auto tip = [&](Vec2 f) {
            return Vector2{s.x + view.forceScale * float(f.x), s.y - view.forceScale * float(f.y)};
        };
        ForceReport rep = active.report(view.selected, w, t);
        arrow(s, tip(rep.sum), netColor, 4, false);
        for (auto& [name, f] : rep.real) arrow(s, tip(f), realColor, 2, false);
        for (int k = 0; k < int(rep.fictitious.size()); ++k)
            arrow(s, tip(rep.fictitious[k].second), fictitiousColors[k], 2, true);
    }
}
