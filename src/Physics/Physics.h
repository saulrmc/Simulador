//
// Created by Saúl on 24/01/2026.
//

#ifndef GRAVITYSIM_PHYSICS_H
#define GRAVITYSIM_PHYSICS_H
#include <immintrin.h>
#include "Vec3.h"
#include "PhysicsUtils.h"
static constexpr double EPSILON = 1e-6;

void force_exerted_from_to(const double m1, const double x1, const double y1, const double z1,
    const double m2, const double x2, const double y2, const double z2,
    double &fx, double &fy, double &fz);

void force_exerted_from_to(
    __m256d m1s, __m256d x1s, __m256d y1s, __m256d z1s,
    __m256d m2s, __m256d x2s, __m256d y2s, __m256d z2s,
    __m256d &fxs, __m256d &fys, __m256d &fzs) ;

inline void acc_exerted_from_to(const double negGm1, const double x1, const double y1, const double z1,
    const double x2, const double y2, const double z2,
    double &ax, double &ay, double &az) {
     //a = G*m1/r^2 (aceleración sobre el cuerpo en (x2,y2,z2) producida por m1 en (x1,y1,z1)).
     //negGm1 = -units::G * m1 se premultiplica en el caller para evitar 1 mul por interacción.
    const double rx = x2 - x1;
    const double ry = y2 - y1;
    const double rz = z2 - z1;
    const double r2 = rx * rx + ry * ry + rz * rz + EPSILON;
    const double invDist = 1.0 / std::sqrt(r2);
    const double invDist3 = invDist * invDist * invDist;
    const double s = negGm1 * invDist3;
    ax = rx * s;
    ay = ry * s;
    az = rz * s;
}

inline void acc_exerted_from_to(
    __m256d negGm1s, __m256d x1s, __m256d y1s, __m256d z1s,
    __m256d x2s, __m256d y2s, __m256d z2s,
    __m256d &axs, __m256d &ays, __m256d &azs) {
     //a = G*m1/r^2. negGm1s = -units::G * m1 se premultiplica en el caller.
    const __m256d eps = _mm256_set1_pd(EPSILON);
    const __m256d one = _mm256_set1_pd(1.0);

    __m256d rx = _mm256_sub_pd(x2s, x1s);
    __m256d ry = _mm256_sub_pd(y2s, y1s);
    __m256d rz = _mm256_sub_pd(z2s, z1s);

    __m256d r2 = _mm256_fmadd_pd(rx, rx, eps);
    r2 = _mm256_fmadd_pd(ry, ry, r2);
    r2 = _mm256_fmadd_pd(rz, rz, r2);

    __m256d invDist = _mm256_div_pd(one, _mm256_sqrt_pd(r2));
    __m256d invDist3 = _mm256_mul_pd(_mm256_mul_pd(invDist, invDist), invDist);
    __m256d s = _mm256_mul_pd(negGm1s, invDist3);
    axs = _mm256_mul_pd(rx, s);
    ays = _mm256_mul_pd(ry, s);
    azs = _mm256_mul_pd(rz, s);
}

Vec3 force_exerted_from_to(const double m1, const Vec3& position1,
    const double m2, const Vec3& position2);

void next_velocity_for_delta_time(const double deltaTime, const double m,
    const double fx, const double fy, const double fz,
    const double vx, const double vy, const double vz,
    double &outX, double &outY, double &outZ);

inline void next_velocity_for_delta_time(const double deltaTime,
    const double ax, const double ay, const double az,
    const double vx, const double vy, const double vz,
    double &outX, double &outY, double &outZ) {
     //v(t + dt/2) = v(t) + a(t) * dt
    outX = vx + ax * deltaTime;
    outY = vy + ay * deltaTime;
    outZ = vz + az * deltaTime;
}

Vec3 next_velocity_for_delta_time(const double deltaTime, const double m,
    const Vec3& force, const Vec3& current_v);

inline void next_position_for_delta_time(const double deltaTime,
    const double vx, const double vy, const double vz,
    const double x, const double y, const double z,
    double &outX, double &outY, double &outZ) {
    //x(t + dt) = x(t) + v(t + dt/2) * dt
    outX = x + vx * deltaTime;
    outY = y + vy * deltaTime;
    outZ = z + vz * deltaTime;
}

Vec3 next_position_for_delta_time(const double deltaTime, const Vec3& velocity, const Vec3& current_x);

#endif //GRAVITYSIM_PHYSICS_H
