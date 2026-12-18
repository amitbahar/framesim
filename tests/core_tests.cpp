// Physics tests for the core. No graphics, no test framework.
#include "core/World.hpp"
#include <algorithm>
#include <cstdio>

static int failures = 0;

static void check(bool ok, const char* what) {
    std::printf("  %s %s\n", ok ? "ok  " : "FAIL", what);
    failures += !ok;
}

static bool near(Vec2 a, Vec2 b, double tol) { return length(a - b) <= tol; }

static void run(World& w, double dt, int steps) {
    for (int i = 0; i < steps; ++i) w.step(dt);
}

static const double dt = 1e-3;

static void freeParticle() {
    std::puts("1. free particle, lab frame");
    World w;
    w.particles.push_back({2.0, {1, 2}, {3, -1}});
    run(w, dt, 5000);
    auto& p = w.particles[0];
    check(near(p.r, Vec2{1, 2} + w.time * Vec2{3, -1}, 1e-9), "straight line");
    check(near(p.v, {3, -1}, 1e-12), "constant velocity");
}

static void uniformGravity() {
    std::puts("2. uniform gravity");
    Vec2 g{0, -9.81}, r0{0, 1}, v0{4, 6};
    for (auto integrator : {Integrator::RK4, Integrator::Verlet}) {
        World w;
        w.integrator = integrator;
        w.particles.push_back({3.0, r0, v0, {w.addForce<Gravity>(g)}});
        run(w, dt, 2000);
        double t = w.time;
        check(near(w.particles[0].r, r0 + t * v0 + t * t / 2 * g, 1e-9),
              integrator == Integrator::RK4 ? "parabola (RK4)" : "parabola (Verlet)");
    }

    // Linear drag has an analytic solution too, and exercises velocity-dependent forces.
    World w;
    double m = 2, k = 0.5;
    w.particles.push_back({m, r0, v0, {w.addForce<Gravity>(g), w.addForce<Drag>(k)}});
    run(w, dt, 2000);
    Vec2 vTerminal = m / k * g;
    check(near(w.particles[0].v, vTerminal + std::exp(-k * w.time / m) * (v0 - vTerminal), 1e-9),
          "gravity + drag velocity (RK4)");
}

static void rotatingFrame() {
    std::puts("3. rotating frame, free particle");
    World w;
    double m = 1.5, om = 0.7;
    Vec2 r0{1, 0.5}, v0{0.3, -0.2};
    w.particles.push_back({m, r0, v0});
    Frame& f = w.frames.emplace_back();
    f.motion.add<Rotation>(om);

    auto path = [&](double t) { return rotate(r0 + t * v0, -om * t); };  // analytic r'(t)
    bool pathOk = true, forcesOk = true;
    for (int i = 0; i < 3000; ++i) {
        w.step(dt);
        auto& p = w.particles[0];
        double t = w.time, h = 1e-4;
        pathOk &= near(f.toFramePos(p.r, t), path(t), 1e-9);
        Vec2 ma = m * (path(t + h) - 2 * path(t) + path(t - h)) / (h * h);
        auto rep = f.report(0, w, t);
        forcesOk &= near(rep.sum, ma, 1e-6) && near(rep.sum, rep.measuredMA, 1e-6);
    }
    check(pathOk, "observed path matches analytic transform");
    check(forcesOk, "sum of fictitious forces = m a'");
    check(f.report(0, w, w.time).real.empty(), "no real forces");
}

static void acceleratingFrame() {
    std::puts("4. uniformly accelerating frame");
    World w;
    double m = 2;
    Vec2 A{1.5, -0.5};
    w.particles.push_back({m, {1, 1}, {0.5, 0}, {w.addForce<Gravity>()}});
    Frame& f = w.frames.emplace_back();
    f.motion.add<Linear>(Vec2{2, 0}, Vec2{1, 1}, A);
    run(w, dt, 1000);

    auto rep = f.report(0, w, w.time);
    for (auto& [name, force] : rep.fictitious)
        check(near(force, name == "translational" ? -m * A : Vec2{}, 1e-12), name.c_str());
    check(near(rep.sum, rep.measuredMA, 1e-6), "sum of forces = m a'");
}

// Every preset combined, plus a real velocity-dependent force: the residual
// between the force sum and the kinematically measured m a' must vanish.
static void generalFrame() {
    std::puts("   general frame: all presets, all four fictitious forces");
    World w;
    w.particles.push_back({1.2, {1, 2}, {-1, 0.5}, {w.addForce<Gravity>(), w.addForce<Drag>(0.3)}});
    Frame& f = w.frames.emplace_back();
    f.motion.add<Linear>(Vec2{1, 0}, Vec2{0.2, 0.1}, Vec2{0.3, -0.4});
    f.motion.add<Rotation>(0.8, 0.3, 0.5);
    f.motion.add<Orbit>(2.0, 1.1, 0.4);
    f.motion.add<Oscillation>(Vec2{0.5, 1}, 2.0, 0.1);

    double worst = 0;
    for (int i = 0; i < 2000; ++i) {
        w.step(dt);
        auto rep = f.report(0, w, w.time);
        worst = std::max(worst, length(rep.sum - rep.measuredMA));
    }
    check(worst < 1e-5, "residual vanishes");

    // The finite-difference fallback agrees with the analytic derivatives.
    Numeric n([&](double t) { return f.motion.R(t); }, [&](double t) { return f.motion.theta(t); });
    double t = 1.3;
    check(near(n.V(t), f.motion.V(t), 1e-6) && near(n.A(t), f.motion.A(t), 1e-5) &&
              std::abs(n.omega(t) - f.motion.omega(t)) < 1e-6 &&
              std::abs(n.alpha(t) - f.motion.alpha(t)) < 1e-5,
          "finite-difference motion matches analytic");
}

static void energy() {
    std::puts("5. energy, Verlet, 1e6 steps");
    struct Spring : Force {  // conservative: U = k r^2 / 2
        double k = 4;
        Vec2 eval(const Particle& p, double) const override { return -k * p.r; }
        std::string_view name() const override { return "spring"; }
    };
    World w;
    w.integrator = Integrator::Verlet;
    w.particles.push_back({1.0, {1, 0}, {0, 1.5}, {w.addForce<Spring>()}});
    auto& p = w.particles[0];
    auto E = [&] { return 0.5 * p.m * dot(p.v, p.v) + 0.5 * 4 * dot(p.r, p.r); };

    double e0 = E(), drift = 0;
    for (int i = 0; i < 1000000; ++i) {
        w.step(0.01);
        drift = std::max(drift, std::abs(E() - e0) / e0);
    }
    std::printf("  max relative drift %.2e\n", drift);
    check(drift < 1e-3, "energy drift stays bounded");
}

static void springs() {
    std::puts("6. springs");
    {   // Anchored at the origin with zero rest length: a 2D harmonic oscillator.
        World w;
        double m = 2, k = 8, om = std::sqrt(k / m);
        Vec2 r0{1, 0.5}, v0{-0.4, 1.2};
        w.particles.push_back({m, r0, v0});
        w.springs.push_back({0, -1, {}, k, 0});
        run(w, dt, 5000);
        double t = w.time;
        check(near(w.particles[0].r, std::cos(om * t) * r0 + std::sin(om * t) / om * v0, 1e-9),
              "anchored spring matches the harmonic oscillator");
    }

    // Two particles joined by a spring while drifting: the separation
    // oscillates with the reduced mass and the centre of mass moves uniformly.
    World w;
    double m0 = 1, m1 = 3, k = 6, rest = 1.5;
    Vec2 drift{0.5, 0.2};
    w.particles.push_back({m0, {0, 0}, drift});
    w.particles.push_back({m1, {2, 0}, drift});
    w.springs.push_back({0, 1, {}, k, rest});
    Frame& f = w.frames.emplace_back();
    f.motion.add<Rotation>(0.7);

    bool reportOk = true;
    for (int i = 0; i < 3000; ++i) {
        w.step(dt);
        auto rep = f.report(0, w, w.time);
        reportOk &= rep.real.size() == 1 && rep.real[0].first == "spring 0" &&
                    near(rep.sum, rep.measuredMA, 1e-6);
    }
    auto& p = w.particles;
    double t = w.time, om = std::sqrt(k * (m0 + m1) / (m0 * m1));
    check(std::abs(length(p[1].r - p[0].r) - (rest + (2 - rest) * std::cos(om * t))) < 1e-9,
          "two-body separation matches the reduced-mass oscillator");
    check(near((m0 * p[0].r + m1 * p[1].r) / (m0 + m1), Vec2{1.5, 0} + t * drift, 1e-9),
          "centre of mass moves uniformly");
    check(reportOk, "spring is reported and sum of forces = m a'");

    // Removing a particle drops its springs and renumbers the others.
    p.push_back({});
    w.springs.push_back({2, 1, {}, k, rest});
    w.springs.push_back({2, -1, {}, k, rest});
    w.removeParticle(0);
    check(w.springs.size() == 2 && w.springs[0].a == 1 && w.springs[0].b == 0 &&
              w.springs[1].a == 1 && w.springs[1].b == -1,
          "removing a particle updates the springs");
}

static void mutualGravity() {
    std::puts("7. mutual gravity");
    // A two-body circular orbit about the centre of mass, with omega = 1.
    double m0 = 3, m1 = 1, d = 2;
    for (auto integrator : {Integrator::RK4, Integrator::Verlet}) {
        World w;
        w.integrator = integrator;
        w.mutualGravity = true;
        w.G = 2;  // omega^2 = G (m0 + m1) / d^3 = 1
        w.softening = 0;
        w.particles.push_back({m0, {-0.5, 0}, {0, -0.5}});
        w.particles.push_back({m1, {1.5, 0}, {0, 1.5}});
        Frame& f = w.frames.emplace_back();
        f.motion.add<Rotation>(1.0);
        auto& p = w.particles;
        auto E = [&] {
            return 0.5 * m0 * dot(p[0].v, p[0].v) + 0.5 * m1 * dot(p[1].v, p[1].v) -
                   w.G * m0 * m1 / length(p[1].r - p[0].r);
        };
        double e0 = E();
        run(w, dt, 5000);
        double t = w.time;

        bool rk4 = integrator == Integrator::RK4;
        double tol = rk4 ? 1e-9 : 1e-4;
        check(near(p[1].r, rotate({1.5, 0}, t), tol) && std::abs(length(p[1].r - p[0].r) - d) < tol,
              rk4 ? "circular orbit (RK4)" : "circular orbit (Verlet)");
        check(near(m0 * p[0].v + m1 * p[1].v, {}, 1e-12), "momentum is conserved");
        check(std::abs(E() - e0) < (rk4 ? 1e-10 : 1e-6) * std::abs(e0), "energy is conserved");

        // In the co-rotating frame both bodies are at rest: gravity balances
        // the centrifugal force.
        auto rep = f.report(1, w, t);
        check(rep.real.size() == 1 && rep.real[0].first == "mutual gravity" &&
                  near(rep.real[0].second, {-w.G * m0 * m1 / (d * d), 0}, rk4 ? 1e-8 : 1e-3) &&
                  length(rep.sum) < (rk4 ? 1e-8 : 1e-3) && near(rep.sum, rep.measuredMA, 1e-6),
              "forces balance in the co-rotating frame");
    }
}

int main() {
    freeParticle();
    uniformGravity();
    rotatingFrame();
    acceleratingFrame();
    generalFrame();
    energy();
    springs();
    mutualGravity();
    std::printf("%s\n", failures ? "FAILED" : "all tests passed");
    return failures != 0;
}
