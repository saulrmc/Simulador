//
// Created by Saúl on 20/03/2026.
//
#include "LeapfrogKDK.h"
void leapfrog_integration_kick(CelestialBodies &bodies) {
    for (int i = 0; i < bodies.size(); i++) {
        double vx = 0.0, vy = 0.0, vz = 0.0;
        // next_velocity_for_delta_time(units::HALF_DELTA_TIME,
        //     bodies.get_mass(i),
        //     bodies.get_accX(i), bodies.get_accY(i), bodies.get_accZ(i),
        //     bodies.get_velX(i), bodies.get_velY(i), bodies.get_velZ(i),
        //     vx, vy, vz);
        next_velocity_for_delta_time(units::HALF_DELTA_TIME,
            bodies.get_accX(i), bodies.get_accY(i), bodies.get_accZ(i),
            bodies.get_velX(i), bodies.get_velY(i), bodies.get_velZ(i),
            vx, vy, vz);
        bodies.set_velocity(i, vx, vy, vz);
    }
}

void leapfrog_integration_drift(CelestialBodies &bodies) {
    for (int i = 0; i < bodies.size(); i++) {
        double px = 0.0, py = 0.0, pz = 0.0;
        next_position_for_delta_time(units::DELTA_TIME,
            bodies.get_velX(i), bodies.get_velY(i), bodies.get_velZ(i),
            bodies.get_posX(i), bodies.get_posY(i), bodies.get_posZ(i),
            px, py, pz);
        bodies.set_position(i, px, py, pz);
    }
}

void leapfrog_integration_kick_drift(CelestialBodies &bodies) {
    int size = bodies.size();
    for (int i = 0; i < size; ++i) {
        double vx = 0.0, vy = 0.0, vz = 0.0;
        double px = 0.0, py = 0.0, pz = 0.0;
        // next_velocity_for_delta_time(units::HALF_DELTA_TIME,
        //     bodies.get_mass(i),
        //     bodies.get_accX(i), bodies.get_accY(i), bodies.get_accZ(i),
        //     bodies.get_velX(i), bodies.get_velY(i), bodies.get_velZ(i),
        //     vx, vy, vz);
        next_velocity_for_delta_time(units::HALF_DELTA_TIME,
            bodies.get_accX(i), bodies.get_accY(i), bodies.get_accZ(i),
            bodies.get_velX(i), bodies.get_velY(i), bodies.get_velZ(i),
            vx, vy, vz);
        next_position_for_delta_time(units::DELTA_TIME,
        vx, vy, vz,
        bodies.get_posX(i), bodies.get_posY(i), bodies.get_posZ(i),
        px, py, pz);
        bodies.set_velocity(i, vx, vy, vz);
        bodies.set_position(i, px, py, pz);
    }
}
