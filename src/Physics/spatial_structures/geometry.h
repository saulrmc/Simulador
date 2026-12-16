//
// Created by Saúl on 15/02/2026.
//

#pragma once
#ifndef SIMULADORGRAVITACIONAL_GEOMETRY_H
#define SIMULADORGRAVITACIONAL_GEOMETRY_H
#include "Vec3.h"

class CelestialBodies;

void closest_point(double nodeCenterX, double nodeCenterY, double nodeCenterZ,
    double nodeSize, double bodyCenterX, double bodyCenterY, double bodyCenterZ,
    double &outX, double &outY, double &outZ);
Vec3 closest_point(const Vec3& nodeCenter, double nodeSize, const Vec3& bodyCenter);
bool overlap_node(double nodeCenterX, double nodeCenterY, double nodeCenterZ,
    double nodeSize, CelestialBodies& bodies, int bodyIndex);
bool overlap_node(const Vec3& nodeCenter, double nodeSize, CelestialBodies& bodies, int bodyIndex);
bool overlap_body(double c1x, double c1y, double c1z, double c2x, double c2y, double c2z,
    double radius1, double radius2);
bool overlap_body(const Vec3& center1, const Vec3& center2, double radius1, double radius2);

#endif //SIMULADORGRAVITACIONAL_GEOMETRY_H
