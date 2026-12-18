//
// Created by Saúl on 20/03/2026.
//
#include "LeapfrogKDK.h"
#include <iostream>
#include <chrono>
void leapfrog_integration_kick(CelestialBodies &bodies) {
    std::chrono::duration<double, std::micro> total_time(0);
    auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < bodies.size(); i++) {
        double vx = 0.0, vy = 0.0, vz = 0.0;
        next_velocity_for_delta_time(units::HALF_DELTA_TIME,
            bodies.get_mass(i),
            bodies.get_forceX(i), bodies.get_forceY(i), bodies.get_forceZ(i),
            bodies.get_velX(i), bodies.get_velY(i), bodies.get_velZ(i),
            vx, vy, vz);
        bodies.set_velocity(i, vx, vy, vz);
    }
    auto end = std::chrono::steady_clock::now();
    total_time = end - start;
    // std::cout << std::endl << "Tiempo de kick en microsegundos : "
    // << total_time.count() << std::endl;
}

void leapfrog_integration_drift(CelestialBodies &bodies) {
    std::chrono::duration<double, std::micro> total_time(0);
    auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < bodies.size(); i++) {
        double px = 0.0, py = 0.0, pz = 0.0;
        next_position_for_delta_time(units::DELTA_TIME,
            bodies.get_velX(i), bodies.get_velY(i), bodies.get_velZ(i),
            bodies.get_posX(i), bodies.get_posY(i), bodies.get_posZ(i),
            px, py, pz);
        bodies.set_position(i, px, py, pz);
    }
    auto end = std::chrono::steady_clock::now();
    total_time = end - start;
    // std::cout << std::endl << "Tiempo de drift en microsegundos : "
    // << total_time.count() << std::endl;
}

void leapfrog_integration_kick_drift(CelestialBodies &bodies) {
    for (int i = 0; i < bodies.size(); i++) {
        double vx = 0.0, vy = 0.0, vz = 0.0;
        double px = 0.0, py = 0.0, pz = 0.0;
        next_velocity_for_delta_time(units::HALF_DELTA_TIME,
            bodies.get_mass(i),
            bodies.get_forceX(i), bodies.get_forceY(i), bodies.get_forceZ(i),
            bodies.get_velX(i), bodies.get_velY(i), bodies.get_velZ(i),
            vx, vy, vz);
        bodies.set_velocity(i, vx, vy, vz);
        next_position_for_delta_time(units::DELTA_TIME,
            bodies.get_velX(i), bodies.get_velY(i), bodies.get_velZ(i),
            bodies.get_posX(i), bodies.get_posY(i), bodies.get_posZ(i),
            px, py, pz);
        bodies.set_position(i, px, py, pz);
    }
}
