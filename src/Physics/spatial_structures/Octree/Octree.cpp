//
// Created by saul on 23/07/26.
//
#include "Octree.h"

#include <algorithm>
#include <avxintrin.h>
#include <numeric>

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
        const int bodyIndex = static_cast<int>(orderedBodies[i]);
        const double bodyMass = bodies.get_mass(bodyIndex);
        node->element_octree.mass += bodyMass;
        node->element_octree.centerOfMass = node->element_octree.centerOfMass
            + bodies.get_position(bodyIndex) * bodyMass;
        const double bodyRadius = bodies.get_radius(bodyIndex);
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
        const int bodyIndex = static_cast<int>(orderedBodies[k]);
        const uint32_t octant = static_cast<uint32_t>((bodies.get_code(bodyIndex) >> shift) & 7ULL);
        uint32_t k2 = k + 1;
        while (k2 < hi) {
            const int nextIndex = static_cast<int>(orderedBodies[k2]);
            const uint32_t nextOctant = static_cast<uint32_t>((bodies.get_code(nextIndex) >> shift) & 7ULL);
            if (nextOctant != octant) break;
            ++k2;
        }
        build_node(&node->children[octant], bodies, k, k2, depth + 1);
        k = k2;
    }

    // Los hijos quedan construidos con su rango/agregados; los internos no usan numBodies.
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
        for (uint32_t i = 0; i < node->element_octree.numBodies; i++) {
            int otherIndex = static_cast<int>(orderedBodies[node->element_octree.firstBody + i]);
            if (otherIndex != bodyIndex) {
                double dax = 0.0, day = 0.0, daz = 0.0;
                // force_exerted_from_to(
                //     bodies.get_mass(otherIndex),
                //     bodies.get_posX(otherIndex), bodies.get_posY(otherIndex), bodies.get_posZ(otherIndex),
                //     bodyMass, px, py, pz,
                //     dfx, dfy, dfz);
                acc_exerted_from_to(
                    bodies.get_mass(otherIndex),
                    bodies.get_posX(otherIndex), bodies.get_posY(otherIndex), bodies.get_posZ(otherIndex),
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
            for (uint32_t i = 0; i < node->element_octree.numBodies; i++) {
                int otherIndex = static_cast<int>(orderedBodies[node->element_octree.firstBody + i]);
                if (otherIndex != bodyIndex) {
                    double dax = 0.0, day = 0.0, daz = 0.0;
                    // force_exerted_from_to(
                    //     bodies.get_mass(otherIndex),
                    //     bodies.get_posX(otherIndex), bodies.get_posY(otherIndex), bodies.get_posZ(otherIndex),
                    //     bodyMass, px, py, pz,
                    //     dfx, dfy, dfz);
                    acc_exerted_from_to(
                        bodies.get_mass(otherIndex),
                        bodies.get_posX(otherIndex), bodies.get_posY(otherIndex), bodies.get_posZ(otherIndex),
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
//             //los ids sí están contiguos en el orden Morton, pero los cuerpos
//             //a los que les pertenece esos ids no están reordenados físicamente en el SoA...
//             const double* baseMass = bodies.get_masses_data();
//             const double* basePosX = bodies.get_posX_data();
//             const double* basePosY = bodies.get_posY_data();
//             const double* basePosZ = bodies.get_posZ_data();
//             __m256d axs = _mm256_setzero_pd();
//             __m256d ays = _mm256_setzero_pd();
//             __m256d azs = _mm256_setzero_pd();
//             size_t i = 0;
//             for (; i + 4 <= node->element_octree.numBodies; i+=4) {
//                 __m128i othersIds = _mm_loadu_si128(reinterpret_cast<const __m128i*>(&orderedBodies[node->element_octree.firstBody + i]));
//                 //reemplazar la condicional con una comparación simultánea
//                 __m128i cmp_eq = _mm_cmpeq_epi32(othersIds, _mm_set1_epi32(bodyIndex));
//                 //invertir bits
//                 __m128i mask32 = _mm_xor_si128(cmp_eq, _mm_set1_epi32(-1));
//                 //expansión de la máscara... es que uso el vector<int> normal ps
//                 __m256d mask_pd = _mm256_castsi256_pd(_mm256_cvtepi32_epi64(mask32));
//
//                 __m256d daxs, days, dazs;
//                 // force_exerted_from_to(
//                 //     _mm256_i32gather_pd(baseMass, othersIds, 8),
//                 //     _mm256_i32gather_pd(basePosX, othersIds, 8),
//                 //     _mm256_i32gather_pd(basePosY, othersIds, 8),
//                 //     _mm256_i32gather_pd(basePosZ, othersIds, 8),
//                 //     bmass,
//                 //     _mm256_set1_pd(px), _mm256_set1_pd(py), _mm256_set1_pd(pz),
//                 //     dfxs, dfys, dfzs);
//                 acc_exerted_from_to(
//                     _mm256_i32gather_pd(baseMass, othersIds, 8),
//                     _mm256_i32gather_pd(basePosX, othersIds, 8),
//                     _mm256_i32gather_pd(basePosY, othersIds, 8),
//                     _mm256_i32gather_pd(basePosZ, othersIds, 8),
//                     _mm256_set1_pd(px), _mm256_set1_pd(py), _mm256_set1_pd(pz),
//                     daxs, days, dazs);
//
//                 axs = _mm256_add_pd(axs,_mm256_and_pd(daxs, mask_pd));
//                 ays = _mm256_add_pd(ays,_mm256_and_pd(days, mask_pd));
//                 azs = _mm256_add_pd(azs,_mm256_and_pd(dazs, mask_pd));
//             }
//             ax += hsum_double_avx(axs);
//             ay += hsum_double_avx(ays);
//             az += hsum_double_avx(azs);
//             for (; i < node->element_octree.numBodies; ++i) {
//                 int otherIndex = static_cast<int>(orderedBodies[node->element_octree.firstBody + i]);
//                 if (otherIndex == bodyIndex) continue;
//                 double dax = 0.0, day = 0.0, daz = 0.0;
//                 // force_exerted_from_to(
//                 //     bodies.get_mass(otherIndex),
//                 //     bodies.get_posX(otherIndex), bodies.get_posY(otherIndex), bodies.get_posZ(otherIndex),
//                 //     bodyMass, px, py, pz, dfx, dfy, dfz);
//                 acc_exerted_from_to(
//                     bodies.get_mass(otherIndex),
//                     bodies.get_posX(otherIndex), bodies.get_posY(otherIndex), bodies.get_posZ(otherIndex),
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
    orderedBodies.resize(static_cast<size_t>(num_bodies));
    std::iota(orderedBodies.begin(), orderedBodies.end(), 0);

    // Códigos Morton derivados de las posiciones actuales; el SoA físico no se reordena.
    morton::recompute_codes(bodies, size, center);
    std::sort(orderedBodies.begin(), orderedBodies.end(),
        [&bodies](uint32_t a, uint32_t b) {
            return morton::less_by_morton(bodies, static_cast<int>(a), static_cast<int>(b));
        });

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
