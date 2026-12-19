//
// Created by Saúl on 24/01/2026.
//

#ifndef SIMULADORGRAVITACIONAL_PHYSICS_H
#define SIMULADORGRAVITACIONAL_PHYSICS_H
#include <immintrin.h>
#include "Vec3.h"
#include "PhysicsUtils.h"

void force_exerted_from_to(const double m1, const double x1, const double y1, const double z1,
    const double m2, const double x2, const double y2, const double z2,
    double &fx, double &fy, double &fz);

void force_exerted_from_to(
    __m256d m1s, __m256d x1s, __m256d y1s, __m256d z1s,
    __m256d m2s, __m256d x2s, __m256d y2s, __m256d z2s,
    __m256d &fxs, __m256d &fys, __m256d &fzs) ;

void acc_exerted_from_to(const double m1, const double x1, const double y1, const double z1,
    const double x2, const double y2, const double z2,
    double &ax, double &ay, double &az);

void acc_exerted_from_to(
    __m256d m1s, __m256d x1s, __m256d y1s, __m256d z1s,
    __m256d x2s, __m256d y2s, __m256d z2s,
    __m256d &axs, __m256d &ays, __m256d &azs);

Vec3 force_exerted_from_to(const double m1, const Vec3& position1,
    const double m2, const Vec3& position2);

void next_velocity_for_delta_time(const double deltaTime, const double m,
    const double fx, const double fy, const double fz,
    const double vx, const double vy, const double vz,
    double &outX, double &outY, double &outZ);

void next_velocity_for_delta_time(const double deltaTime,
    const double ax, const double ay, const double az,
    const double vx, const double vy, const double vz,
    double &outX, double &outY, double &outZ);

Vec3 next_velocity_for_delta_time(const double deltaTime, const double m,
    const Vec3& force, const Vec3& current_v);

void next_position_for_delta_time(const double deltaTime,
    const double vx, const double vy, const double vz,
    const double x, const double y, const double z,
    double &outX, double &outY, double &outZ);

Vec3 next_position_for_delta_time(const double deltaTime, const Vec3& velocity, const Vec3& current_x);

#endif //SIMULADORGRAVITACIONAL_PHYSICS_H
