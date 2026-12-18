#pragma once
#include "Particle.hpp"
#include <string_view>

struct Force {
    virtual ~Force() = default;
    virtual Vec2 eval(const Particle& p, double t) const = 0;
    virtual std::string_view name() const = 0;
};

struct ConstantForce : Force {
    Vec2 f;
    explicit ConstantForce(Vec2 f = {}) : f(f) {}
    Vec2 eval(const Particle&, double) const override { return f; }
    std::string_view name() const override { return "constant"; }
};

struct Gravity : Force {
    Vec2 g;
    explicit Gravity(Vec2 g = {0, -9.81}) : g(g) {}
    Vec2 eval(const Particle& p, double) const override { return p.m * g; }
    std::string_view name() const override { return "gravity"; }
};

struct Drag : Force {
    double k;
    explicit Drag(double k = 0.1) : k(k) {}
    Vec2 eval(const Particle& p, double) const override { return -k * p.v; }
    std::string_view name() const override { return "drag"; }
};

// A Hooke spring between particle `a` and either particle `b` or, when b is
// -1, the fixed world point `anchor`. Unlike a Force it is not attached per
// particle: World::springs lists them.
struct Spring {
    int a = 0, b = -1;
    Vec2 anchor;
    double k = 10, rest = 1;
};
