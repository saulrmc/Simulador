//
// Created by Saúl on 15/02/2026.
//

#include "geometry.h"
#include "CelestialBodies.h"

void closest_point(double nodeCenterX, double nodeCenterY, double nodeCenterZ,
    double nodeSize, double bodyCenterX, double bodyCenterY, double bodyCenterZ,
    double &outX, double &outY, double &outZ) {
    const double half = nodeSize / 2.0;
    if (nodeCenterX - half < bodyCenterX and nodeCenterX + half > bodyCenterX)
        outX = bodyCenterX;
    else if (nodeCenterX < bodyCenterX)
        outX = nodeCenterX + half;
    else outX = nodeCenterX - half;

    if (nodeCenterY - half < bodyCenterY and nodeCenterY + half > bodyCenterY)
        outY = bodyCenterY;
    else if (nodeCenterY < bodyCenterY)
        outY = nodeCenterY + half;
    else outY = nodeCenterY - half;

    if (nodeCenterZ - half < bodyCenterZ and nodeCenterZ + half > bodyCenterZ)
        outZ = bodyCenterZ;
    else if (nodeCenterZ < bodyCenterZ)
        outZ = nodeCenterZ + half;
    else outZ = nodeCenterZ - half;
}

Vec3 closest_point(const Vec3& nodeCenter, double nodeSize, const Vec3& bodyCenter) {
    double x = 0.0, y = 0.0, z = 0.0;
    closest_point(nodeCenter.get_x(), nodeCenter.get_y(), nodeCenter.get_z(),
        nodeSize, bodyCenter.get_x(), bodyCenter.get_y(), bodyCenter.get_z(), x, y, z);
    return Vec3(x, y, z);
}

bool overlap_node(double nodeCenterX, double nodeCenterY, double nodeCenterZ,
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

bool overlap_node(const Vec3& nodeCenter, double nodeSize, CelestialBodies& bodies, int bodyIndex) {
    return overlap_node(nodeCenter.get_x(), nodeCenter.get_y(), nodeCenter.get_z(),
        nodeSize, bodies, bodyIndex);
}

bool overlap_body(double c1x, double c1y, double c1z, double c2x, double c2y, double c2z,
    double radius1, double radius2) {
    const double dx = c2x - c1x;
    const double dy = c2y - c1y;
    const double dz = c2z - c1z;
    const double r = radius1 + radius2;
    return (dx * dx + dy * dy + dz * dz) <= r * r;
}

bool overlap_body(const Vec3& center1, const Vec3& center2, double radius1, double radius2) {
    return overlap_body(center1.get_x(), center1.get_y(), center1.get_z(),
        center2.get_x(), center2.get_y(), center2.get_z(), radius1, radius2);
}
