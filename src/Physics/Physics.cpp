//
// Created by Saúl on 8/01/2026.
//

#include "Physics.h"
static constexpr double EPSILON = 1e-5;

//cuando se usen estas funciones se debe manejar correctamente el uso de dt y dt/2
//para usar leapfrog kdk o leapfrog puro

void force_exerted_from_to(const double m1, const double x1, const double y1, const double z1,
    const double m2, const double x2, const double y2, const double z2,
    double &fx, double &fy, double &fz) {
    //F=G*m1*m2/r^2
    const double rx = x2 - x1;
    const double ry = y2 - y1;
    const double rz = z2 - z1;
    const double dist = std::sqrt(rx * rx + ry * ry + rz * rz) + EPSILON;
    const double s = -units::G * (m1 * m2) / (dist * dist * dist);
    fx = rx * s;
    fy = ry * s;
    fz = rz * s;
}

Vec3 force_exerted_from_to(const double m1, const Vec3& position1,
    const double m2, const Vec3& position2) {
    double fx = 0.0, fy = 0.0, fz = 0.0;
    force_exerted_from_to(m1, position1.get_x(), position1.get_y(), position1.get_z(),
        m2, position2.get_x(), position2.get_y(), position2.get_z(), fx, fy, fz);
    return Vec3(fx, fy, fz);
}

void next_velocity_for_delta_time(const double deltaTime, const double m,
    const double fx, const double fy, const double fz,
    const double vx, const double vy, const double vz,
    double &outX, double &outY, double &outZ) {
    //v(t + dt/2) = v(t) + (F(t)/m) * dt
    const double k = deltaTime / m;
    outX = vx + fx * k;
    outY = vy + fy * k;
    outZ = vz + fz * k;
}

Vec3 next_velocity_for_delta_time(const double deltaTime, const double m,
    const Vec3& force, const Vec3& current_v) { //delta time debería ser dt/2 pero eso no le corresponde a esta funcion
    double outX = 0.0, outY = 0.0, outZ = 0.0;
    next_velocity_for_delta_time(deltaTime, m,
        force.get_x(), force.get_y(), force.get_z(),
        current_v.get_x(), current_v.get_y(), current_v.get_z(),
        outX, outY, outZ);
    return Vec3(outX, outY, outZ);
}

void next_position_for_delta_time(const double deltaTime,
    const double vx, const double vy, const double vz,
    const double x, const double y, const double z,
    double &outX, double &outY, double &outZ) {
    //x(t + dt) = x(t) + v(t + dt/2) * dt
    outX = x + vx * deltaTime;
    outY = y + vy * deltaTime;
    outZ = z + vz * deltaTime;
}

Vec3 next_position_for_delta_time(const double deltaTime, const Vec3& velocity, const Vec3& current_x) {
    double outX = 0.0, outY = 0.0, outZ = 0.0;
    next_position_for_delta_time(deltaTime,
        velocity.get_x(), velocity.get_y(), velocity.get_z(),
        current_x.get_x(), current_x.get_y(), current_x.get_z(),
        outX, outY, outZ);
    return Vec3(outX, outY, outZ);
}
