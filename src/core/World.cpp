#include "World.hpp"
#include <algorithm>

void World::removeParticle(int i) {
    particles.erase(particles.begin() + i);
    auto attached = [&](const Spring& s) { return s.a == i || s.b == i; };
    springs.erase(std::remove_if(springs.begin(), springs.end(), attached), springs.end());
    for (auto& s : springs) {
        if (s.a > i) --s.a;
        if (s.b > i) --s.b;
    }
}

Vec2 World::springForce(const Spring& s, int i) const {
    if (s.a == s.b || (i != s.a && i != s.b)) return {};
    Vec2 other = i == s.b ? particles[s.a].r : s.b < 0 ? s.anchor : particles[s.b].r;
    Vec2 d = other - particles[i].r;
    double len = length(d);
    return len > 0 ? s.k * (len - s.rest) / len * d : Vec2{};
}

Vec2 World::gravityOn(int i) const {
    Vec2 f;
    if (!mutualGravity) return f;
    for (int j = 0; j < int(particles.size()); ++j) {
        if (j == i) continue;
        Vec2 d = particles[j].r - particles[i].r;
        double d2 = dot(d, d) + softening * softening;
        if (d2 > 0) f += G * particles[i].m * particles[j].m / (d2 * std::sqrt(d2)) * d;
    }
    return f;
}

Vec2 World::netForce(int i, double t) const {
    const Particle& p = particles[i];
    Vec2 f;
    for (int id : p.forces) f += forces[id]->eval(p, t);
    for (auto& s : springs) f += springForce(s, i);
    return f + gravityOn(i);
}

void World::step(double dt) {
    std::size_t n = particles.size();
    // Forces read the particles, so trial states are written into them.
    auto accel = [&](const States& s, double t) {
        for (std::size_t i = 0; i < n; ++i) {
            particles[i].r = s[i].r;
            particles[i].v = s[i].v;
        }
        Accels a(n);
        for (std::size_t i = 0; i < n; ++i) a[i] = netForce(int(i), t) / particles[i].m;
        return a;
    };
    States s0(n);
    for (std::size_t i = 0; i < n; ++i) s0[i] = {particles[i].r, particles[i].v};
    States s1 = integrator == Integrator::RK4 ? rk4(s0, time, dt, accel) : verlet(s0, time, dt, accel);
    for (std::size_t i = 0; i < n; ++i) {
        particles[i].r = s1[i].r;
        particles[i].v = s1[i].v;
    }
    time += dt;
    for (auto& p : particles) {
        p.trail.push_back({time, p.r});
        if (p.trail.size() > trailLength) p.trail.pop_front();
    }
}

ForceReport Frame::report(int particle, const World& w, double t) const {
    const Particle& p = w.particles[particle];
    ForceReport rep;
    auto add = [&](auto& list, std::string name, Vec2 f) {
        list.emplace_back(std::move(name), f);
        rep.sum += f;
    };

    for (int id : p.forces)
        add(rep.real, std::string(w.forces[id]->name()), toFrameVec(w.forces[id]->eval(p, t), t));
    for (int k = 0; k < int(w.springs.size()); ++k)
        if (const Spring& s = w.springs[k]; particle == s.a || particle == s.b)
            add(rep.real, "spring " + std::to_string(k), toFrameVec(w.springForce(s, particle), t));
    if (w.mutualGravity) add(rep.real, "mutual gravity", toFrameVec(w.gravityOn(particle), t));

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
    Vec2 a = w.netForce(particle, t) / p.m;
    auto vAt = [&](double s) {
        return toFrameVel(p.r + s * p.v + s * s / 2 * a, p.v + s * a, t + s);
    };
    rep.measuredMA = p.m * (vAt(h) - vAt(-h)) / (2 * h);
    return rep;
}
