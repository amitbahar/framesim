#pragma once
#include "Vec2.hpp"
#include <cstddef>
#include <vector>

struct State {
    Vec2 r, v;
};
using States = std::vector<State>;  // one per particle
using Accels = std::vector<Vec2>;

enum class Integrator { RK4, Verlet };

// Both integrators advance the whole system by dt, given accel(states, t).
// The particles move together so that interactions see one consistent state.

// s moved by h along the velocities of `at` and the accelerations a.
inline States advance(const States& s, double h, const States& at, const Accels& a) {
    States out = s;
    for (std::size_t i = 0; i < s.size(); ++i) {
        out[i].r += h * at[i].v;
        out[i].v += h * a[i];
    }
    return out;
}

template <class Accel>
States rk4(const States& s, double t, double dt, Accel&& accel) {
    double h = dt / 2;
    Accels a1 = accel(s, t);
    States s2 = advance(s, h, s, a1);
    Accels a2 = accel(s2, t + h);
    States s3 = advance(s, h, s2, a2);
    Accels a3 = accel(s3, t + h);
    States s4 = advance(s, dt, s3, a3);
    Accels a4 = accel(s4, t + dt);

    States out = s;
    for (std::size_t i = 0; i < s.size(); ++i) {
        out[i].r += dt / 6 * (s[i].v + 2 * s2[i].v + 2 * s3[i].v + s4[i].v);
        out[i].v += dt / 6 * (a1[i] + 2 * a2[i] + 2 * a3[i] + a4[i]);
    }
    return out;
}

// Velocity Verlet. Symplectic for position-only forces; for velocity-dependent
// forces the new acceleration uses a predicted velocity.
template <class Accel>
States verlet(const States& s, double t, double dt, Accel&& accel) {
    Accels a0 = accel(s, t);
    States out = advance(s, dt, s, a0);  // velocities here are the prediction
    for (std::size_t i = 0; i < s.size(); ++i) out[i].r += dt * dt / 2 * a0[i];
    Accels a1 = accel(out, t + dt);
    for (std::size_t i = 0; i < s.size(); ++i) out[i].v = s[i].v + dt / 2 * (a0[i] + a1[i]);
    return out;
}
