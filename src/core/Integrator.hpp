#pragma once
#include "Vec2.hpp"

struct State {
    Vec2 r, v;
};

enum class Integrator { RK4, Verlet };

// Both integrators advance a State by dt, given accel(r, v, t).

template <class Accel>
State rk4(State s, double t, double dt, Accel&& accel) {
    double h = dt / 2;
    Vec2 v1 = s.v,           a1 = accel(s.r, v1, t);
    Vec2 v2 = s.v + h * a1,  a2 = accel(s.r + h * v1, v2, t + h);
    Vec2 v3 = s.v + h * a2,  a3 = accel(s.r + h * v2, v3, t + h);
    Vec2 v4 = s.v + dt * a3, a4 = accel(s.r + dt * v3, v4, t + dt);
    return {s.r + dt / 6 * (v1 + 2 * v2 + 2 * v3 + v4),
            s.v + dt / 6 * (a1 + 2 * a2 + 2 * a3 + a4)};
}

// Velocity Verlet. Symplectic for position-only forces; for velocity-dependent
// forces the new acceleration uses a predicted velocity.
template <class Accel>
State verlet(State s, double t, double dt, Accel&& accel) {
    Vec2 a0 = accel(s.r, s.v, t);
    Vec2 r = s.r + dt * s.v + dt * dt / 2 * a0;
    Vec2 a1 = accel(r, s.v + dt * a0, t + dt);
    return {r, s.v + dt / 2 * (a0 + a1)};
}
