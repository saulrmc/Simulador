//
// Created by Saúl on 20/03/2026.
//

#ifndef GRAVITYSIM_LEAPFROGKDK_H
#define GRAVITYSIM_LEAPFROGKDK_H
#include "../Commons/CelestialBodies.h"
#include "Physics.h"

void leapfrog_integration_kick(CelestialBodies &);
void leapfrog_integration_drift(CelestialBodies &);
void leapfrog_integration_kick_drift(CelestialBodies &bodies);

#endif //GRAVITYSIM_LEAPFROGKDK_H