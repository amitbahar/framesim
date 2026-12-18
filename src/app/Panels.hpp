#pragma once
#include "Camera.hpp"
#include "core/World.hpp"

struct Controls {
    bool paused = false;
    bool step = false;  // advance one step while paused
    float timeScale = 1;
};

// ImGui windows: simulation controls, scene editor, frame list, force inspector.
void drawPanels(World& w, View& view, Controls& controls);
