#pragma once
#include "Motion.hpp"
#include "Particle.hpp"
#include <string>
#include <utility>
#include <vector>

struct World;

struct ForceReport {  // what the inspector shows, in frame coordinates
    std::vector<std::pair<std::string, Vec2>> real;
    std::vector<std::pair<std::string, Vec2>> fictitious;
    Vec2 sum, measuredMA;  // for the consistency check
};

// A reference frame is a view of the inertial world: it transforms states and
// reports forces, but never affects the dynamics.
struct Frame {
    std::string name;
    Sum motion;

    Vec2 toFrameVec(Vec2 a, double t) const { return rotate(a, -motion.theta(t)); }
    Vec2 toFramePos(Vec2 r, double t) const { return toFrameVec(r - motion.R(t), t); }
    Vec2 toFrameVel(Vec2 r, Vec2 v, double t) const {
        return toFrameVec(v - motion.V(t), t) - cross(motion.omega(t), toFramePos(r, t));
    }

    ForceReport report(const Particle& p, const World& w, double t) const;
};
