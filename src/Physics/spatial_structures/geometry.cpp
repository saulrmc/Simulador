//
// Created by Saúl on 15/02/2026.
//

#include "geometry.h"


bool overlap_node(const Vec3& nodeCenter, double nodeSize, CelestialBodies& bodies, int bodyIndex) {
    return overlap_node(nodeCenter.get_x(), nodeCenter.get_y(), nodeCenter.get_z(),
        nodeSize, bodies, bodyIndex);
}

bool overlap_body(const Vec3& center1, const Vec3& center2, double radius1, double radius2) {
    return overlap_body(center1.get_x(), center1.get_y(), center1.get_z(),
        center2.get_x(), center2.get_y(), center2.get_z(), radius1, radius2);
}
