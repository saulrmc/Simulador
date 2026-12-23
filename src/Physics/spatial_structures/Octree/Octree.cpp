//
// Created by saul on 23/07/26.
//
#include "Octree.h"

#include <avxintrin.h>

#include "../../space_filling_curves/Morton.h"

void Octree::recursive_refresh_nodes(NodeOctree* node) {
    if (!node) return;
    if (node->has_children()) {
        for (int i = 0; i < 8; i++) {
            recursive_refresh_nodes(&node->children[i]);
        }
        node->calc_avg_values();
        node->calc_max_radius();
    }
}

void Octree::build_node(NodeOctree* node, CelestialBodies& bodies, uint32_t lo, uint32_t hi, int depth) {
    const uint32_t count = hi - lo;
    node->element_octree.firstBody = lo;
    node->element_octree.numBodies = count;
    node->element_octree.mass = 0.0;
    node->element_octree.centerOfMass = Vec3(0.0, 0.0, 0.0);
    node->element_octree.maxRadius = 0.0;

    for (uint32_t i = lo; i < hi; ++i) {
        const double bodyMass = bodies.get_mass(static_cast<int>(i));
        node->element_octree.mass += bodyMass;
        node->element_octree.centerOfMass = node->element_octree.centerOfMass
            + bodies.get_position(static_cast<int>(i)) * bodyMass;
        const double bodyRadius = bodies.get_radius(static_cast<int>(i));
        if (bodyRadius > node->element_octree.maxRadius)
            node->element_octree.maxRadius = bodyRadius;
    }
    if (node->element_octree.mass > 0.0)
        node->element_octree.centerOfMass = node->element_octree.centerOfMass / node->element_octree.mass;

    if (count <= static_cast<uint32_t>(CAPACITY) || depth >= morton::kResolutionLevel)
        return;

    node->create_children();
    const int shift = 3 * (morton::kResolutionLevel - depth - 1);
    uint32_t k = lo;
    while (k < hi) {
        const uint32_t octant = static_cast<uint32_t>((bodies.get_code(static_cast<int>(k)) >> shift) & 7ULL);
        uint32_t k2 = k + 1;
        while (k2 < hi) {
            const uint32_t nextOctant = static_cast<uint32_t>((bodies.get_code(static_cast<int>(k2)) >> shift) & 7ULL);
            if (nextOctant != octant) break;
            ++k2;
        }
        build_node(&node->children[octant], bodies, k, k2, depth + 1);
        k = k2;
    }

    // Nodos internos: los agregados ya están calculados; el rango de hoja no aplica.
    node->element_octree.firstBody = 0;
    node->element_octree.numBodies = 0;
}

void Octree::recursively_calc_forces(const NodeOctree* node,
    CelestialBodies& bodies, int bodyIndex, double px, double py, double pz,
    double &ax, double &ay, double &az) {
    if (!node || node->element_octree.mass == 0) return;
    const double comX = node->element_octree.centerOfMass.get_x();
    const double comY = node->element_octree.centerOfMass.get_y();
    const double comZ = node->element_octree.centerOfMass.get_z();

    const double d_x = px - comX;
    const double d_y = py - comY;
    const double d_z = pz - comZ;
    const double d_2 = d_x * d_x + d_y * d_y + d_z * d_z;
    const double size_2 = node->element_octree.size * node->element_octree.size;

    // podría darse el caso de que el propio nodo (no necesariamente hoja) que contiene al cuerpo
    // cumpla esta condición así que se debe verificar que ese nodo NO
    // contenga al cuerpo en cuestión. Caso contrario se debe seguir
    // bajando por la estructura
    const double half = node->element_octree.size * 0.5;
    const Vec3& c = node->element_octree.center;
    if (size_2 < d_2 * theta2) {
        const bool contains =
        std::abs(px - c.get_x()) <= half &&
        std::abs(py - c.get_y()) <= half &&
        std::abs(pz - c.get_z()) <= half;
        if (!contains) {
            double dax = 0.0, day = 0.0, daz = 0.0;
            // force_exerted_from_to(
            //     node->element_octree.mass, comX, comY, comZ,
            //     bodyMass, px, py, pz,
            //     dfx, dfy, dfz);
            acc_exerted_from_to(
                node->element_octree.mass, comX, comY, comZ,
                px, py, pz,
                dax, day, daz);
            ax += dax;
            ay += day;
            az += daz;
            return;
        }
        //si lo contiene entonces no se debe aproximar nada
    }
    if (!node->has_children()) {
        const uint32_t start = node->element_octree.firstBody;
        const uint32_t end = start + node->element_octree.numBodies;
        for (uint32_t otherIndex = start; otherIndex < end; ++otherIndex) {
            if (static_cast<int>(otherIndex) != bodyIndex) {
                double dax = 0.0, day = 0.0, daz = 0.0;
                // force_exerted_from_to(
                //     bodies.get_mass(static_cast<int>(otherIndex)),
                //     bodies.get_posX(static_cast<int>(otherIndex)), bodies.get_posY(static_cast<int>(otherIndex)), bodies.get_posZ(static_cast<int>(otherIndex)),
                //     bodyMass, px, py, pz,
                //     dfx, dfy, dfz);
                acc_exerted_from_to(
                    bodies.get_mass(static_cast<int>(otherIndex)),
                    bodies.get_posX(static_cast<int>(otherIndex)), bodies.get_posY(static_cast<int>(otherIndex)), bodies.get_posZ(static_cast<int>(otherIndex)),
                    px, py, pz,
                    dax, day, daz);
                ax += dax;
                ay += day;
                az += daz;
            }
        }
        return;
    }
    for (int i = 0; i < 8; i++)
        recursively_calc_forces(&node->children[i], bodies, bodyIndex, px, py, pz, ax, ay, az);
}

void Octree::iterative_calc_forces(CelestialBodies& bodies,
    int bodyIndex, double px, double py, double pz,
    double &ax, double &ay, double &az) const {
    if (!root || root->element_octree.mass == 0) return;
    const NodeOctree* stack[256];
    int top = 0;
    stack[top++] = root;
    while (top > 0) {
        const NodeOctree* node = stack[--top];
        const double comX = node->element_octree.centerOfMass.get_x();
        const double comY = node->element_octree.centerOfMass.get_y();
        const double comZ = node->element_octree.centerOfMass.get_z();

        const double d_x = px - comX;
        const double d_y = py - comY;
        const double d_z = pz - comZ;
        const double d_2 = d_x * d_x + d_y * d_y + d_z * d_z;
        const double size_2 = node->element_octree.size * node->element_octree.size;

        // podría darse el caso de que el propio nodo (no necesariamente hoja) que contiene al cuerpo
        // cumpla esta condición así que se debe verificar que ese nodo NO
        // contenga al cuerpo en cuestión. Caso contrario se debe seguir
        // bajando por la estructura
        if (size_2 < d_2 * theta2) {
            const double half = node->element_octree.size * 0.5;
            const Vec3& c = node->element_octree.center;
            const bool contains =
            std::abs(px - c.get_x()) <= half &&
            std::abs(py - c.get_y()) <= half &&
            std::abs(pz - c.get_z()) <= half;
            if (!contains) {
                double dax = 0.0, day = 0.0, daz = 0.0;
                // force_exerted_from_to(
                //     node->element_octree.mass, comX, comY, comZ,
                //     bodyMass, px, py, pz,
                //     dfx, dfy, dfz);
                acc_exerted_from_to(
                    node->element_octree.mass, comX, comY, comZ,
                    px, py, pz,
                    dax, day, daz);
                ax += dax;
                ay += day;
                az += daz;
                continue;
            }
            //si lo contiene entonces no se debe aproximar nada
        }
        if (!node->has_children()) {
            const uint32_t start = node->element_octree.firstBody;
            const uint32_t end = start + node->element_octree.numBodies;
            for (uint32_t otherIndex = start; otherIndex < end; ++otherIndex) {
                if (static_cast<int>(otherIndex) != bodyIndex) {
                    double dax = 0.0, day = 0.0, daz = 0.0;
                    // force_exerted_from_to(
                    //     bodies.get_mass(static_cast<int>(otherIndex)),
                    //     bodies.get_posX(static_cast<int>(otherIndex)), bodies.get_posY(static_cast<int>(otherIndex)), bodies.get_posZ(static_cast<int>(otherIndex)),
                    //     bodyMass, px, py, pz,
                    //     dfx, dfy, dfz);
                    acc_exerted_from_to(
                        bodies.get_mass(static_cast<int>(otherIndex)),
                        bodies.get_posX(static_cast<int>(otherIndex)), bodies.get_posY(static_cast<int>(otherIndex)), bodies.get_posZ(static_cast<int>(otherIndex)),
                        px, py, pz,
                        dax, day, daz);
                    ax += dax;
                    ay += day;
                    az += daz;
                }
            }
        }
        else {
            for (int i = 0; i < 8; i++) {
                const NodeOctree* child = &node->children[i];
                if (child->element_octree.mass > 0) {
                    stack[top++] = child;
                }
            }
        }
    }
}

// void Octree::iterative_calc_forces(CelestialBodies& bodies,
//     int bodyIndex, double px, double py, double pz,
//     double &ax, double &ay, double &az) const {
//     if (!root || root->element_octree.mass == 0) return;
//     const NodeOctree* stack[256];
//     int top = 0;
//     stack[top++] = root;
//     while (top > 0) {
//         const NodeOctree* node = stack[--top];
//         const double comX = node->element_octree.centerOfMass.get_x();
//         const double comY = node->element_octree.centerOfMass.get_y();
//         const double comZ = node->element_octree.centerOfMass.get_z();
//
//         const double d_x = px - comX;
//         const double d_y = py - comY;
//         const double d_z = pz - comZ;
//         const double d_2 = d_x * d_x + d_y * d_y + d_z * d_z;
//         const double size_2 = node->element_octree.size * node->element_octree.size;
//
//         // podría darse el caso de que el propio nodo (no necesariamente hoja) que contiene al cuerpo
//         // cumpla esta condición así que se debe verificar que ese nodo NO
//         // contenga al cuerpo en cuestión. Caso contrario se debe seguir
//         // bajando por la estructura
//         if (size_2 < d_2 * theta2) {
//             const double half = node->element_octree.size * 0.5;
//             const Vec3& c = node->element_octree.center;
//             const bool contains =
//             std::abs(px - c.get_x()) <= half &&
//             std::abs(py - c.get_y()) <= half &&
//             std::abs(pz - c.get_z()) <= half;
//             if (!contains) {
//                 double dax = 0.0, day = 0.0, daz = 0.0;
//                 // force_exerted_from_to(
//                 //     node->element_octree.mass, comX, comY, comZ,
//                 //     bodyMass, px, py, pz,
//                 //     dfx, dfy, dfz);
//                 acc_exerted_from_to(
//                     node->element_octree.mass, comX, comY, comZ,
//                     px, py, pz,
//                     dax, day, daz);
//                 ax += dax;
//                 ay += day;
//                 az += daz;
//                 continue;
//             }
//             //si lo contiene entonces no se debe aproximar nada
//         }
//         if (!node->has_children()) {
//             //El SoA ya está ordenado físicamente por Morton: el rango de la hoja
//             //es contiguo en memoria y se puede cargar secuencialmente.
//             const double* baseMass = bodies.get_masses_data();
//             const double* basePosX = bodies.get_posX_data();
//             const double* basePosY = bodies.get_posY_data();
//             const double* basePosZ = bodies.get_posZ_data();
//             __m256d axs = _mm256_setzero_pd();
//             __m256d ays = _mm256_setzero_pd();
//             __m256d azs = _mm256_setzero_pd();
//             const uint32_t start = node->element_octree.firstBody;
//             const uint32_t end = start + node->element_octree.numBodies;
//             uint32_t i = start;
//             for (; i + 4 <= end; i += 4) {
//                 __m256i othersIds = _mm256_setr_epi64x(i, i + 1, i + 2, i + 3);
//                 __m256i cmp_eq = _mm256_cmpeq_epi64(othersIds, _mm256_set1_epi64x(bodyIndex));
//                 __m256d mask_pd = _mm256_castsi256_pd(_mm256_xor_si256(cmp_eq, _mm256_set1_epi64x(-1)));
//
//                 __m256d daxs, days, dazs;
//                 // force_exerted_from_to(
//                 //     _mm256_loadu_pd(baseMass + i),
//                 //     _mm256_loadu_pd(basePosX + i),
//                 //     _mm256_loadu_pd(basePosY + i),
//                 //     _mm256_loadu_pd(basePosZ + i),
//                 //     bmass,
//                 //     _mm256_set1_pd(px), _mm256_set1_pd(py), _mm256_set1_pd(pz),
//                 //     dfxs, dfys, dfzs);
//                 acc_exerted_from_to(
//                     _mm256_loadu_pd(baseMass + i),
//                     _mm256_loadu_pd(basePosX + i),
//                     _mm256_loadu_pd(basePosY + i),
//                     _mm256_loadu_pd(basePosZ + i),
//                     _mm256_set1_pd(px), _mm256_set1_pd(py), _mm256_set1_pd(pz),
//                     daxs, days, dazs);
//
//                 axs = _mm256_add_pd(axs, _mm256_and_pd(daxs, mask_pd));
//                 ays = _mm256_add_pd(ays, _mm256_and_pd(days, mask_pd));
//                 azs = _mm256_add_pd(azs, _mm256_and_pd(dazs, mask_pd));
//             }
//             ax += hsum_double_avx(axs);
//             ay += hsum_double_avx(ays);
//             az += hsum_double_avx(azs);
//             for (; i < end; ++i) {
//                 if (static_cast<int>(i) == bodyIndex) continue;
//                 double dax = 0.0, day = 0.0, daz = 0.0;
//                 // force_exerted_from_to(
//                 //     bodies.get_mass(static_cast<int>(i)),
//                 //     bodies.get_posX(static_cast<int>(i)), bodies.get_posY(static_cast<int>(i)), bodies.get_posZ(static_cast<int>(i)),
//                 //     bodyMass, px, py, pz, dfx, dfy, dfz);
//                 acc_exerted_from_to(
//                     bodies.get_mass(static_cast<int>(i)),
//                     bodies.get_posX(static_cast<int>(i)), bodies.get_posY(static_cast<int>(i)), bodies.get_posZ(static_cast<int>(i)),
//                     px, py, pz, dax, day, daz);
//                 ax += dax; ay += day; az += daz;
//             }
//         }
//         else {
//             for (int i = 0; i < 8; i++) {
//                 const NodeOctree* child = &node->children[i];
//                 if (child->element_octree.mass > 0) {
//                     stack[top++] = child;
//                 }
//             }
//         }
//     }
// }

void Octree::insert_impl(CelestialBodies& bodies) {
    num_bodies = static_cast<int>(bodies.size());
    // El SoA ya fue reordenado físicamente por Morton en CalculationManager.
    build_node(root, bodies, 0, static_cast<uint32_t>(num_bodies), 0);
}

void Octree::calc_forces_impl(CelestialBodies& bodies) {
    for (int i = 0; i < bodies.size(); i++) {
        const double px = bodies.get_posX(i);
        const double py = bodies.get_posY(i);
        const double pz = bodies.get_posZ(i);
        double ax = 0.0, ay = 0.0, az = 0.0;
        // const double bodyMass = bodies.get_mass(i);
        // double fx = 0.0, fy = 0.0, fz = 0.0;
        // // recursively_calc_forces(root, bodies, i, px, py, pz, bodyMass, fx, fy, fz);
        // iterative_calc_forces(bodies, i, px, py, pz, bodyMass, fx, fy, fz);
        // bodies.set_acceleration(i, fx, fy, fz);
        iterative_calc_forces(bodies, i, px, py, pz, ax, ay, az);
        bodies.set_acceleration(i, ax, ay, az);
    }
}
