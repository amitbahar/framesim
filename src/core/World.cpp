#include "World.hpp"

Vec2 World::netForce(const Particle& p, double t) const {
    Vec2 f;
    for (int id : p.forces) f += forces[id]->eval(p, t);
    return f;
}

void World::step(double dt) {
    for (auto& p : particles) {
        // Forces read the particle, so trial states are written into it.
        auto accel = [&](Vec2 r, Vec2 v, double t) {
            p.r = r;
            p.v = v;
            return netForce(p, t) / p.m;
        };
        State s0{p.r, p.v};
        State s1 = integrator == Integrator::RK4 ? rk4(s0, time, dt, accel)
                                                 : verlet(s0, time, dt, accel);
        p.r = s1.r;
        p.v = s1.v;
    }
    time += dt;
    for (auto& p : particles) {
        p.trail.push_back({time, p.r});
        if (p.trail.size() > trailLength) p.trail.pop_front();
    }
}

ForceReport Frame::report(const Particle& p, const World& w, double t) const {
    ForceReport rep;
    auto add = [&](auto& list, std::string name, Vec2 f) {
        list.emplace_back(std::move(name), f);
        rep.sum += f;
    };

    for (int id : p.forces)
        add(rep.real, std::string(w.forces[id]->name()), toFrameVec(w.forces[id]->eval(p, t), t));

    Vec2 r = toFramePos(p.r, t), v = toFrameVel(p.r, p.v, t);
    double om = motion.omega(t);
    add(rep.fictitious, "translational", -p.m * toFrameVec(motion.A(t), t));
    add(rep.fictitious, "Euler", -p.m * cross(motion.alpha(t), r));
    add(rep.fictitious, "Coriolis", -2 * p.m * cross(om, v));
    add(rep.fictitious, "centrifugal", p.m * om * om * r);

    // Measure a' kinematically: extrapolate the world state a short time to
    // either side and difference the frame-observed velocity. This does not
    // use the fictitious-force formulas, so comparing it to the sum is a real check.
    const double h = 1e-4;
    Vec2 a = w.netForce(p, t) / p.m;
    auto vAt = [&](double s) {
        return toFrameVel(p.r + s * p.v + s * s / 2 * a, p.v + s * a, t + s);
    };
    rep.measuredMA = p.m * (vAt(h) - vAt(-h)) / (2 * h);
    return rep;
}
