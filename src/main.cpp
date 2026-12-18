#include "app/Panels.hpp"
#include "app/Picking.hpp"
#include "app/Renderer.hpp"
#include <algorithm>
#include <imgui.h>
#include <rlImGui.h>

// A puck sliding freely past a turntable, a ball thrown under gravity, and a
// mass on a spring that circles the origin in step with the turntable.
static void demoScene(World& w) {
    int gravity = w.addForce<Gravity>();
    w.addForce<Drag>();
    w.particles.push_back({1.0, {-4, 1}, {1, 0}});
    w.particles.push_back({1.0, {-3, -2}, {2, 7}, {gravity}});
    w.particles.push_back({1.0, {2, 0}, {0, 2}});
    w.springs.push_back({2, -1, {}, 1.0, 0.0});  // k = m omega^2 for omega = 1

    w.frames.push_back({"turntable", {}});
    w.frames.back().motion.add<Rotation>(1.0);
    w.frames.push_back({"elevator", {}});
    w.frames.back().motion.add<Linear>(Vec2{2, 0}, Vec2{}, Vec2{0, 1});
}

static void handleInput(const World& w, View& view, Controls& c) {
    ImGuiIO& io = ImGui::GetIO();
    if (!io.WantCaptureMouse) {
        Vector2 mouse = GetMousePosition();
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) view.selected = pick(w, view, mouse);
        if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT) || IsMouseButtonDown(MOUSE_BUTTON_MIDDLE)) {
            Vector2 d = GetMouseDelta();
            view.center += Vec2{-d.x, d.y} / view.zoom;
        }
        if (float wheel = GetMouseWheelMove(); wheel != 0) {  // zoom about the cursor
            Vec2 anchor = view.toFrame(mouse);
            view.zoom *= std::pow(1.15, wheel);
            view.center += anchor - view.toFrame(mouse);
        }
    }
    if (!io.WantCaptureKeyboard) {
        if (IsKeyPressed(KEY_SPACE)) c.paused = !c.paused;
        if (IsKeyPressed(KEY_RIGHT)) c.step = true;
        if (IsKeyPressed(KEY_LEFT_BRACKET)) c.timeScale /= 1.5f;
        if (IsKeyPressed(KEY_RIGHT_BRACKET)) c.timeScale *= 1.5f;
        if (IsKeyPressed(KEY_T)) view.trails = !view.trails;
        if (IsKeyPressed(KEY_F)) view.arrows = !view.arrows;
        for (int n = 0; n < std::min<int>(10, w.frames.size()); ++n)
            if (IsKeyPressed(KEY_ZERO + n)) view.frame = n;
    }
}

int main() {
    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT | FLAG_VSYNC_HINT);
    InitWindow(1280, 800, "framesim");
    rlImGuiSetup(true);

    World world;
    View view;
    Controls controls;
    demoScene(world);

    const double dt = 1.0 / 240;
    double accumulator = 0;

    while (!WindowShouldClose()) {
        handleInput(world, view, controls);

        if (!controls.paused) {
            accumulator += std::min(GetFrameTime(), 0.1f) * controls.timeScale;
            while (accumulator >= dt) {
                world.step(dt);
                accumulator -= dt;
            }
        } else if (controls.step) {
            world.step(dt);
        }
        controls.step = false;

        BeginDrawing();
        ClearBackground({20, 20, 26, 255});
        drawScene(world, view);
        rlImGuiBegin();
        drawPanels(world, view, controls);
        rlImGuiEnd();
        EndDrawing();
    }

    rlImGuiShutdown();
    CloseWindow();
}
