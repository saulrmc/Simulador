//
// Created by Saúl on 15/02/2026.
//

#pragma once
#ifndef GRAVITYSIM_GEOMETRY_H
#define GRAVITYSIM_GEOMETRY_H
#include "Vec3.h"
#include "CelestialBodies.h"

class CelestialBodies;

inline void closest_point(double nodeCenterX, double nodeCenterY, double nodeCenterZ,
    double nodeSize, double bodyCenterX, double bodyCenterY, double bodyCenterZ,
    double &outX, double &outY, double &outZ) {
    const double half = nodeSize * 0.5;
    outX = std::clamp(bodyCenterX, nodeCenterX - half, nodeCenterX + half);
    outY = std::clamp(bodyCenterY, nodeCenterY - half, nodeCenterY + half);
    outZ = std::clamp(bodyCenterZ, nodeCenterZ - half, nodeCenterZ + half);
}
inline Vec3 closest_point(const Vec3& nodeCenter, double nodeSize, const Vec3& bodyCenter) {
    double x = 0.0, y = 0.0, z = 0.0;
    closest_point(nodeCenter.get_x(), nodeCenter.get_y(), nodeCenter.get_z(),
        nodeSize, bodyCenter.get_x(), bodyCenter.get_y(), bodyCenter.get_z(), x, y, z);
    return Vec3(x, y, z);
}
inline bool overlap_node(double nodeCenterX, double nodeCenterY, double nodeCenterZ,
    double nodeSize, CelestialBodies& bodies, int bodyIndex) {
    if (bodyIndex < 0 || bodyIndex >= (int)bodies.size()) return false;
    if (bodies.is_deleted(bodyIndex)) return false;
    const double bx = bodies.get_posX(bodyIndex);
    const double by = bodies.get_posY(bodyIndex);
    const double bz = bodies.get_posZ(bodyIndex);
    double cx = 0.0, cy = 0.0, cz = 0.0;
    closest_point(nodeCenterX, nodeCenterY, nodeCenterZ, nodeSize, bx, by, bz, cx, cy, cz);
    const double dx = cx - bx;
    const double dy = cy - by;
    const double dz = cz - bz;
    const double r = bodies.get_radius(bodyIndex);
    return (dx * dx + dy * dy + dz * dz) <= r * r;
}
bool overlap_node(const Vec3& nodeCenter, double nodeSize, CelestialBodies& bodies, int bodyIndex);
inline bool overlap_body(double c1x, double c1y, double c1z, double c2x, double c2y, double c2z,
    double radius1, double radius2) {
    const double dx = c2x - c1x;
    const double dy = c2y - c1y;
    const double dz = c2z - c1z;
    const double r = radius1 + radius2;
    return (dx * dx + dy * dy + dz * dz) <= r * r;
}
bool overlap_body(const Vec3& center1, const Vec3& center2, double radius1, double radius2);

#endif //GRAVITYSIM_GEOMETRY_H
