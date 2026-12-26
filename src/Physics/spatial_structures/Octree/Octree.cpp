//
// Created by saul on 23/07/26.
//
#include "Octree.h"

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

    // Los nodos internos conservan el rango [lo, hi) para que el recorrido
    // agrupado pueda comprobar exactamente si contienen algún target del grupo.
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
                -units::G * node->element_octree.mass, comX, comY, comZ,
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
                    -units::G * bodies.get_mass(static_cast<int>(otherIndex)),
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
//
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
//             const uint32_t start = node->element_octree.firstBody;
//             const uint32_t end = start + node->element_octree.numBodies;
//             for (uint32_t otherIndex = start; otherIndex < end; ++otherIndex) {
//                 if (static_cast<int>(otherIndex) != bodyIndex) {
//                     double dax = 0.0, day = 0.0, daz = 0.0;
//                     // force_exerted_from_to(
//                     //     bodies.get_mass(static_cast<int>(otherIndex)),
//                     //     bodies.get_posX(static_cast<int>(otherIndex)), bodies.get_posY(static_cast<int>(otherIndex)), bodies.get_posZ(static_cast<int>(otherIndex)),
//                     //     bodyMass, px, py, pz,
//                     //     dfx, dfy, dfz);
//                     acc_exerted_from_to(
//                         bodies.get_mass(static_cast<int>(otherIndex)),
//                         bodies.get_posX(static_cast<int>(otherIndex)), bodies.get_posY(static_cast<int>(otherIndex)), bodies.get_posZ(static_cast<int>(otherIndex)),
//                         px, py, pz,
//                         dax, day, daz);
//                     ax += dax;
//                     ay += day;
//                     az += daz;
//                 }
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
                    -units::G * node->element_octree.mass, comX, comY, comZ,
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
            //El SoA ya está ordenado físicamente por Morton: el rango de la hoja
            //es contiguo en memoria y se puede cargar secuencialmente.
            const double* baseMass = bodies.get_masses_data();
            const double* basePosX = bodies.get_posX_data();
            const double* basePosY = bodies.get_posY_data();
            const double* basePosZ = bodies.get_posZ_data();
            __m256d axs = _mm256_setzero_pd();
            __m256d ays = _mm256_setzero_pd();
            __m256d azs = _mm256_setzero_pd();
            const uint32_t start = node->element_octree.firstBody;
            const uint32_t end = start + node->element_octree.numBodies;
            uint32_t i = start;
            for (; i + 4 <= end; i += 4) {
                __m256i othersIds = _mm256_setr_epi64x(i, i + 1, i + 2, i + 3);
                __m256i cmp_eq = _mm256_cmpeq_epi64(othersIds, _mm256_set1_epi64x(bodyIndex));
                __m256d mask_pd = _mm256_castsi256_pd(_mm256_xor_si256(cmp_eq, _mm256_set1_epi64x(-1)));

                __m256d daxs, days, dazs;
                // force_exerted_from_to(
                //     _mm256_loadu_pd(baseMass + i),
                //     _mm256_loadu_pd(basePosX + i),
                //     _mm256_loadu_pd(basePosY + i),
                //     _mm256_loadu_pd(basePosZ + i),
                //     bmass,
                //     _mm256_set1_pd(px), _mm256_set1_pd(py), _mm256_set1_pd(pz),
                //     dfxs, dfys, dfzs);
                acc_exerted_from_to(
                    _mm256_mul_pd(_mm256_set1_pd(-units::G), _mm256_loadu_pd(baseMass + i)),
                    _mm256_loadu_pd(basePosX + i),
                    _mm256_loadu_pd(basePosY + i),
                    _mm256_loadu_pd(basePosZ + i),
                    _mm256_set1_pd(px), _mm256_set1_pd(py), _mm256_set1_pd(pz),
                    daxs, days, dazs);

                axs = _mm256_add_pd(axs, _mm256_and_pd(daxs, mask_pd));
                ays = _mm256_add_pd(ays, _mm256_and_pd(days, mask_pd));
                azs = _mm256_add_pd(azs, _mm256_and_pd(dazs, mask_pd));
            }
            ax += hsum_double_avx(axs);
            ay += hsum_double_avx(ays);
            az += hsum_double_avx(azs);
            for (; i < end; ++i) {
                if (static_cast<int>(i) == bodyIndex) continue;
                double dax = 0.0, day = 0.0, daz = 0.0;
                // force_exerted_from_to(
                //     bodies.get_mass(static_cast<int>(i)),
                //     bodies.get_posX(static_cast<int>(i)), bodies.get_posY(static_cast<int>(i)), bodies.get_posZ(static_cast<int>(i)),
                //     bodyMass, px, py, pz, dfx, dfy, dfz);
                acc_exerted_from_to(
                    -units::G * bodies.get_mass(static_cast<int>(i)),
                    bodies.get_posX(static_cast<int>(i)), bodies.get_posY(static_cast<int>(i)), bodies.get_posZ(static_cast<int>(i)),
                    px, py, pz, dax, day, daz);
                ax += dax; ay += day; az += daz;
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

void Octree::insert_impl(CelestialBodies& bodies) {
    num_bodies = static_cast<int>(bodies.size());
    // El SoA ya fue reordenado físicamente por Morton en CalculationManager.
    build_node(root, bodies, 0, static_cast<uint32_t>(num_bodies), 0);
}

void Octree::calc_forces_impl(CelestialBodies& bodies) {
    // Versión original (un recorrido por cuerpo):
    // for (int i = 0; i < bodies.size(); i++) {
    //     const double px = bodies.get_posX(i);
    //     const double py = bodies.get_posY(i);
    //     const double pz = bodies.get_posZ(i);
    //     double ax = 0.0, ay = 0.0, az = 0.0;
    //     // const double bodyMass = bodies.get_mass(i);
    //     // double fx = 0.0, fy = 0.0, fz = 0.0;
    //     // // recursively_calc_forces(root, bodies, i, px, py, pz, bodyMass, fx, fy, fz);
    //     // iterative_calc_forces(bodies, i, px, py, pz, bodyMass, fx, fy, fz);
    //     // bodies.set_acceleration(i, fx, fy, fz);
    //     iterative_calc_forces(bodies, i, px, py, pz, ax, ay, az);
    //     bodies.set_acceleration(i, ax, ay, az);
    // }

    // Versión agrupada: un único recorrido por bloque de 4 targets contiguos,
    // independiente de CAPACITY (bloques de 4 lanes dentro de cada hoja).
    // Las hojas se procesan on-the-fly al descubrirlas (DFS con pila explícita)
    // para evitar una segunda pasada y un buffer temporal de hojas.
    const bool useAVX = true;   // false = escalar, true = AVX2
    if (!root) return;
    std::vector<const NodeOctree*> stack;
    stack.push_back(root);
    while (!stack.empty()) {
        const NodeOctree* node = stack.back();
        stack.pop_back();
        if (node->has_children()) {
            for (int c = 7; c >= 0; --c)
                stack.push_back(&node->children[c]);
        } else if (node->element_octree.numBodies > 0) {
            const uint32_t a = node->element_octree.firstBody;
            const uint32_t b = a + node->element_octree.numBodies;
            for (uint32_t start = a; start < b; start += 4) {
                const int count = static_cast<int>(std::min<uint32_t>(4, b - start));
                calc_forces_impl_grouped(bodies, start, count, useAVX);
            }
        }
    }
}

void Octree::calc_forces_impl_grouped(CelestialBodies& bodies,
    uint64_t gStart, int gCount, bool useAVX) const {
    if (!root || root->element_octree.mass == 0 || gCount <= 0 || gCount > 4) return;
    const double* massData = bodies.get_masses_data();
    const double* posXData = bodies.get_posX_data();
    const double* posYData = bodies.get_posY_data();
    const double* posZData = bodies.get_posZ_data();
    const uint64_t gEnd = gStart + static_cast<uint64_t>(gCount);

    alignas(32) double tx[4] = {0, 0, 0, 0}, ty[4] = {0, 0, 0, 0}, tz[4] = {0, 0, 0, 0};
    for (int l = 0; l < gCount; ++l) {
        tx[l] = posXData[gStart + l];
        ty[l] = posYData[gStart + l];
        tz[l] = posZData[gStart + l];
    }
    double minX = tx[0], maxX = tx[0];
    double minY = ty[0], maxY = ty[0];
    double minZ = tz[0], maxZ = tz[0];
    for (int l = 1; l < gCount; ++l) {
        minX = std::min(minX, tx[l]); maxX = std::max(maxX, tx[l]);
        minY = std::min(minY, ty[l]); maxY = std::max(maxY, ty[l]);
        minZ = std::min(minZ, tz[l]); maxZ = std::max(maxZ, tz[l]);
    }

    __m256d vtx = _mm256_setzero_pd(), vty = _mm256_setzero_pd(), vtz = _mm256_setzero_pd();
    __m256d axs = _mm256_setzero_pd(), ays = _mm256_setzero_pd(), azs = _mm256_setzero_pd();
    __m256i ids = _mm256_setzero_si256(), allOnes = _mm256_set1_epi64x(-1);
    alignas(32) double ax[4] = {0, 0, 0, 0}, ay[4] = {0, 0, 0, 0}, az[4] = {0, 0, 0, 0};
    if (useAVX) {
        vtx = _mm256_load_pd(tx);
        vty = _mm256_load_pd(ty);
        vtz = _mm256_load_pd(tz);
        ids = _mm256_setr_epi64x(
            (long long)gStart, (long long)gStart + 1,
            (long long)gStart + 2, (long long)gStart + 3);
    }

    auto d_min_2 = [&](double cx, double cy, double cz) {
        const double qx = std::min(std::max(cx, minX), maxX);
        const double qy = std::min(std::max(cy, minY), maxY);
        const double qz = std::min(std::max(cz, minZ), maxZ);
        const double dx = cx - qx, dy = cy - qy, dz = cz - qz;
        return dx * dx + dy * dy + dz * dz;
    };

    auto accept_monopole = [&](const ElementOctree& el) {
        if (el.mass == 0) return true;
        const uint64_t srcStart = el.firstBody;
        const uint64_t srcEnd = srcStart + el.numBodies;
        if (srcStart < gEnd && gStart < srcEnd) return false;
        const double comX = el.centerOfMass.get_x();
        const double comY = el.centerOfMass.get_y();
        const double comZ = el.centerOfMass.get_z();
        const double dm2 = d_min_2(comX, comY, comZ);
        return dm2 > 0.0 && el.size * el.size < dm2 * theta2;
    };

    auto add_monopole = [&](const ElementOctree& el) {
        if (el.mass == 0) return;
        const double negGm = -units::G * el.mass; //se me acabaron ideas para el nombre xd
        const double cx = el.centerOfMass.get_x();
        const double cy = el.centerOfMass.get_y();
        const double cz = el.centerOfMass.get_z();
        if (useAVX) {
            __m256d daxs, days, dazs;
            acc_exerted_from_to(
                _mm256_set1_pd(negGm), _mm256_set1_pd(cx),
                _mm256_set1_pd(cy), _mm256_set1_pd(cz),
                vtx, vty, vtz, daxs, days, dazs);
            axs = _mm256_add_pd(axs, daxs);
            ays = _mm256_add_pd(ays, days);
            azs = _mm256_add_pd(azs, dazs);
        } else {
            for (int l = 0; l < gCount; ++l) {
                double dax, day, daz;
                acc_exerted_from_to(negGm, cx, cy, cz, tx[l], ty[l], tz[l], dax, day, daz);
                ax[l] += dax; ay[l] += day; az[l] += daz;
            }
        }
    };

    auto add_brute_force = [&](uint64_t a, uint64_t b) {
        if (useAVX) {
            for (uint64_t k = a; k < b; ++k) {
                const __m256i cmp = _mm256_cmpeq_epi64(ids, _mm256_set1_epi64x((long long)k));
                const __m256d mask = _mm256_castsi256_pd(_mm256_andnot_si256(cmp, allOnes));
                __m256d daxs, days, dazs;
                acc_exerted_from_to(
                    _mm256_set1_pd(-units::G * massData[k]),
                    _mm256_set1_pd(posXData[k]), _mm256_set1_pd(posYData[k]), _mm256_set1_pd(posZData[k]),
                    vtx, vty, vtz, daxs, days, dazs);
                axs = _mm256_add_pd(axs, _mm256_and_pd(daxs, mask));
                ays = _mm256_add_pd(ays, _mm256_and_pd(days, mask));
                azs = _mm256_add_pd(azs, _mm256_and_pd(dazs, mask));
            }
        } else {
            for (uint64_t k = a; k < b; ++k) {
                const double negGm = -units::G * massData[k];
                const double sx = posXData[k], sy = posYData[k], sz = posZData[k];
                for (int l = 0; l < gCount; ++l) {
                    if (gStart + static_cast<uint64_t>(l) == k) continue;
                    double dax, day, daz;
                    acc_exerted_from_to(negGm, sx, sy, sz, tx[l], ty[l], tz[l], dax, day, daz);
                    ax[l] += dax; ay[l] += day; az[l] += daz;
                }
            }
        }
    };

    const NodeOctree* stack[512];
    int top = 0;
    stack[top++] = root;
    while (top > 0) {
        const NodeOctree* node = stack[--top];
        const ElementOctree& el = node->element_octree;
        if (el.mass == 0) continue;
        if (accept_monopole(el)) {
            add_monopole(el);
            continue;
        }
        if (!node->has_children()) {
            add_brute_force(el.firstBody, el.firstBody + el.numBodies);
            continue;
        }
        for (int c = 7; c >= 0; --c) {
            const NodeOctree* child = &node->children[c];
            if (child->element_octree.mass > 0) stack[top++] = child;
        }
    }

    if (useAVX) {
        alignas(32) double resX[4], resY[4], resZ[4];
        _mm256_store_pd(resX, axs);
        _mm256_store_pd(resY, ays);
        _mm256_store_pd(resZ, azs);
        for (int l = 0; l < gCount; ++l)
            bodies.set_acceleration(static_cast<int>(gStart) + l, resX[l], resY[l], resZ[l]);
    } else {
        for (int l = 0; l < gCount; ++l)
            bodies.set_acceleration(static_cast<int>(gStart) + l, ax[l], ay[l], az[l]);
    }
}
