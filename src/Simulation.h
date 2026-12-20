//
// Created by Saúl on 17/01/2026.
//

#ifndef SIMULADORGRAVITACIONAL_SIMULATION_H
#define SIMULADORGRAVITACIONAL_SIMULATION_H
#include <cstdint>

#include "Creation/Creation.h"
#include "Physics/CalculationManager.h"

enum class DistributionType {
    Cusp,
    Uniform,
    Disk,
};

enum class SpaceSizeMode {
    Small,
    Medium,
    Big,
    Accurate,
};

class Simulation {
    public:
    Simulation();
    virtual ~Simulation();
    // Ejecuta una corrida de benchmark. Devuelve 0 si todo salio bien.
    int run_simulation(int argc, char** argv);
    private:
    CalculationManager calcManager{};
    CelestialBodies  bodies;
};

// Genera la distribucion de prueba (cusp, uniforme o disco) mas la masa central.
// No forma parte de la medicion: se llama antes de cualquier cronometro.
void create_many_bodies(CelestialBodies& bodies, int N, uint64_t seed,
                        DistributionType distribution, double creationBound);

#endif //SIMULADORGRAVITACIONAL_SIMULATION_H
