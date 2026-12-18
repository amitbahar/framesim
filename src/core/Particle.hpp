#pragma once
#include "Vec2.hpp"
#include <deque>
#include <vector>

struct TrailSample {
    double t;
    Vec2 r;  // world coordinates
};

struct Particle {
    double m = 1;
    Vec2 r, v;                      // world coordinates
    std::vector<int> forces = {};   // indices into World::forces
    std::deque<TrailSample> trail = {};  // world samples, filled by World::step
};
