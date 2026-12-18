#pragma once
#include "Force.hpp"
#include "Frame.hpp"
#include "Integrator.hpp"
#include <memory>
#include <vector>

// The single inertial world: owns particles, forces, and frames.
struct World {
    std::vector<Particle> particles;
    std::vector<std::unique_ptr<Force>> forces;
    std::vector<Frame> frames;  // frames[0] is the lab frame
    double time = 0;
    Integrator integrator = Integrator::RK4;
    std::size_t trailLength = 4000;  // samples kept per particle

    World() { frames.push_back({"lab", {}}); }

    // Creates a force and returns its id, to be listed in Particle::forces.
    template <class F, class... Args>
    int addForce(Args&&... args) {
        forces.push_back(std::make_unique<F>(std::forward<Args>(args)...));
        return int(forces.size()) - 1;
    }

    Vec2 netForce(const Particle& p, double t) const;
    void step(double dt);
};
