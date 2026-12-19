//
// Created by Saúl on 8/01/2026.
//

#include "Physics.h"
static constexpr double EPSILON = 1e-6;

//cuando se usen estas funciones se debe manejar correctamente el uso de dt y dt/2
//para usar leapfrog kdk o leapfrog puro

void force_exerted_from_to(const double m1, const double x1, const double y1, const double z1,
    const double m2, const double x2, const double y2, const double z2,
    double &fx, double &fy, double &fz) {
    //F=G*m1*m2/r^2
    const double rx = x2 - x1;
    const double ry = y2 - y1;
    const double rz = z2 - z1;
    const double r2 = rx * rx + ry * ry + rz * rz + EPSILON;
    const double invDist = 1.0 / std::sqrt(r2);
    const double invDist3 = invDist * invDist * invDist;
    const double s = -units::G * (m1 * m2) * invDist3;
    fx = rx * s;
    fy = ry * s;
    fz = rz * s;
}


void force_exerted_from_to(
    __m256d m1s, __m256d x1s, __m256d y1s, __m256d z1s,
    __m256d m2s, __m256d x2s, __m256d y2s, __m256d z2s,
    __m256d &fxs, __m256d &fys, __m256d &fzs) {

    //F=G*m1*m2/r^2
    const __m256d eps = _mm256_set1_pd(EPSILON);
    const __m256d negG = _mm256_set1_pd(-units::G);
    const __m256d one = _mm256_set1_pd(1.0);

    __m256d rx = _mm256_sub_pd(x2s, x1s); // const double rx = x2 - x1;
    __m256d ry = _mm256_sub_pd(y2s, y1s); // const double ry = y2 - y1;
    __m256d rz = _mm256_sub_pd(z2s, z1s); // const double rz = z2 - z1;

    //const double r2 = rx * rx + ry * ry + rz * rz + EPSILON;
    __m256d r2 = _mm256_fmadd_pd(rx, rx, eps);
    r2 = _mm256_fmadd_pd(ry, ry, r2);
    r2 = _mm256_fmadd_pd(rz, rz, r2);

    //const double invDist = 1.0 / std::sqrt(r2);
    __m256d invDist = _mm256_div_pd(one, _mm256_sqrt_pd(r2));
    // const double invDist3 = invDist * invDist * invDist;
    __m256d invDist3 = _mm256_mul_pd(_mm256_mul_pd(invDist, invDist), invDist);
    // const double s = -units::G * (m1 * m2) * invDist3;
    __m256d s = _mm256_mul_pd(negG, _mm256_mul_pd(_mm256_mul_pd(m1s, m2s), invDist3));
    fxs = _mm256_mul_pd(rx, s); // fx = rx * s;
    fys = _mm256_mul_pd(ry, s); // fy = ry * s;
    fzs = _mm256_mul_pd(rz, s); // fz = rz * s;
}

void acc_exerted_from_to(const double m1, const double x1, const double y1, const double z1,
    const double x2, const double y2, const double z2,
    double &ax, double &ay, double &az) {
    //a = G*m1/r^2 (aceleración sobre el cuerpo en (x2,y2,z2) producida por m1 en (x1,y1,z1))
    const double rx = x2 - x1;
    const double ry = y2 - y1;
    const double rz = z2 - z1;
    const double r2 = rx * rx + ry * ry + rz * rz + EPSILON;
    const double invDist = 1.0 / std::sqrt(r2);
    const double invDist3 = invDist * invDist * invDist;
    const double s = -units::G * m1 * invDist3;
    ax = rx * s;
    ay = ry * s;
    az = rz * s;
}

void acc_exerted_from_to(
    __m256d m1s, __m256d x1s, __m256d y1s, __m256d z1s,
    __m256d x2s, __m256d y2s, __m256d z2s,
    __m256d &axs, __m256d &ays, __m256d &azs) {

    //a = G*m1/r^2
    const __m256d eps = _mm256_set1_pd(EPSILON);
    const __m256d negG = _mm256_set1_pd(-units::G);
    const __m256d one = _mm256_set1_pd(1.0);

    __m256d rx = _mm256_sub_pd(x2s, x1s);
    __m256d ry = _mm256_sub_pd(y2s, y1s);
    __m256d rz = _mm256_sub_pd(z2s, z1s);

    __m256d r2 = _mm256_fmadd_pd(rx, rx, eps);
    r2 = _mm256_fmadd_pd(ry, ry, r2);
    r2 = _mm256_fmadd_pd(rz, rz, r2);

    __m256d invDist = _mm256_div_pd(one, _mm256_sqrt_pd(r2));
    __m256d invDist3 = _mm256_mul_pd(_mm256_mul_pd(invDist, invDist), invDist);
    __m256d s = _mm256_mul_pd(negG, _mm256_mul_pd(m1s, invDist3));
    axs = _mm256_mul_pd(rx, s);
    ays = _mm256_mul_pd(ry, s);
    azs = _mm256_mul_pd(rz, s);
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

void next_velocity_for_delta_time(const double deltaTime,
    const double ax, const double ay, const double az,
    const double vx, const double vy, const double vz,
    double &outX, double &outY, double &outZ) {
    //v(t + dt/2) = v(t) + a(t) * dt
    outX = vx + ax * deltaTime;
    outY = vy + ay * deltaTime;
    outZ = vz + az * deltaTime;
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
