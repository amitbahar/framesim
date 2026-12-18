#pragma once
#include "Camera.hpp"
#include "core/World.hpp"

// Force colors, shared by the arrows and the inspector panel.
inline const Color realColor = SKYBLUE;
inline const Color netColor = RAYWHITE;
inline const Color fictitiousColors[4] = {ORANGE, VIOLET, LIME, PINK};  // order of ForceReport::fictitious

inline Color particleColor(int i) { return ColorFromHSV(float(i * 67 % 360), 0.55f, 1.0f); }

// Draws the world as seen from the view's active frame.
void drawScene(const World& w, const View& view);
