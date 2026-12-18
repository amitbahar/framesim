#pragma once
#include "Vec2.hpp"
#include <functional>
#include <memory>
#include <vector>

// Prescribed frame motion: origin path R(t) and orientation theta(t), with
// their first two derivatives. Everything defaults to zero, so a preset only
// overrides what it contributes and presets combine by summation.
struct Motion {
    virtual ~Motion() = default;
    virtual Vec2 R(double) const { return {}; }
    virtual Vec2 V(double) const { return {}; }
    virtual Vec2 A(double) const { return {}; }
    virtual double theta(double) const { return 0; }
    virtual double omega(double) const { return 0; }
    virtual double alpha(double) const { return 0; }
};

// Stationary, constant velocity, or constant acceleration.
struct Linear : Motion {
    Vec2 r0, v0, a0;
    explicit Linear(Vec2 r0 = {}, Vec2 v0 = {}, Vec2 a0 = {}) : r0(r0), v0(v0), a0(a0) {}
    Vec2 R(double t) const override { return r0 + t * v0 + t * t / 2 * a0; }
    Vec2 V(double t) const override { return v0 + t * a0; }
    Vec2 A(double) const override { return a0; }
};

// Rotation about the frame origin; uniform when alpha0 == 0.
struct Rotation : Motion {
    double theta0, omega0, alpha0;
    explicit Rotation(double omega0 = 1, double theta0 = 0, double alpha0 = 0)
        : theta0(theta0), omega0(omega0), alpha0(alpha0) {}
    double theta(double t) const override { return theta0 + omega0 * t + alpha0 * t * t / 2; }
    double omega(double t) const override { return omega0 + alpha0 * t; }
    double alpha(double) const override { return alpha0; }
};

// Origin moves on a circle of the given radius.
struct Orbit : Motion {
    double radius, w, phase;
    explicit Orbit(double radius = 1, double w = 1, double phase = 0)
        : radius(radius), w(w), phase(phase) {}
    Vec2 R(double t) const override { return rotate({radius, 0}, w * t + phase); }
    Vec2 V(double t) const override { return cross(w, R(t)); }
    Vec2 A(double t) const override { return -w * w * R(t); }
};

// Origin oscillates harmonically along the amplitude vector.
struct Oscillation : Motion {
    Vec2 amplitude;
    double w, phase;
    explicit Oscillation(Vec2 amplitude = {1, 0}, double w = 1, double phase = 0)
        : amplitude(amplitude), w(w), phase(phase) {}
    Vec2 R(double t) const override { return std::sin(w * t + phase) * amplitude; }
    Vec2 V(double t) const override { return w * std::cos(w * t + phase) * amplitude; }
    Vec2 A(double t) const override { return -w * w * R(t); }
};

// Arbitrary user-defined path; derivatives by central finite differences.
struct Numeric : Motion {
    std::function<Vec2(double)> path;
    std::function<double(double)> angle;
    double h = 1e-4;
    Numeric(std::function<Vec2(double)> path, std::function<double(double)> angle)
        : path(std::move(path)), angle(std::move(angle)) {}
    Vec2 R(double t) const override { return path(t); }
    Vec2 V(double t) const override { return (path(t + h) - path(t - h)) / (2 * h); }
    Vec2 A(double t) const override { return (path(t + h) - 2 * path(t) + path(t - h)) / (h * h); }
    double theta(double t) const override { return angle(t); }
    double omega(double t) const override { return (angle(t + h) - angle(t - h)) / (2 * h); }
    double alpha(double t) const override { return (angle(t + h) - 2 * angle(t) + angle(t - h)) / (h * h); }
};

// Sum of motions. Empty means the inertial lab frame.
struct Sum : Motion {
    std::vector<std::unique_ptr<Motion>> parts;

    template <class M, class... Args>
    M& add(Args&&... args) {
        parts.push_back(std::make_unique<M>(std::forward<Args>(args)...));
        return static_cast<M&>(*parts.back());
    }

    Vec2 R(double t) const override { return sum<Vec2>(&Motion::R, t); }
    Vec2 V(double t) const override { return sum<Vec2>(&Motion::V, t); }
    Vec2 A(double t) const override { return sum<Vec2>(&Motion::A, t); }
    double theta(double t) const override { return sum<double>(&Motion::theta, t); }
    double omega(double t) const override { return sum<double>(&Motion::omega, t); }
    double alpha(double t) const override { return sum<double>(&Motion::alpha, t); }

private:
    template <class T>
    T sum(T (Motion::*f)(double) const, double t) const {
        T total{};
        for (auto& p : parts) total = total + ((*p).*f)(t);
        return total;
    }
};
