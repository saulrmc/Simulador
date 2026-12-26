//
// Created by saul on 23/07/26.
//

#include "LinearOctree.h"

#include <cmath>

void LinearOctree::create_space_impl() {
    numBodies = 0;
    treeDepth = 0;
    leafOffset = 0;
    massCenters.clear();
    leafStart.clear();
    maxRadius.clear();
    leafVirtual.clear();
}

void LinearOctree::insert_impl(CelestialBodies &bodies) {
    // El SoA ya fue reordenado físicamente por Morton en CalculationManager.
    numBodies = bodies.size();

    //las inserciones son por lote, por lo que la profundidad del árbol solo depende
    //de la cantidad de cuerpos actual
    uint64_t leavesNeeded = ((uint64_t)numBodies + CAPACITY - 1) / CAPACITY;
    treeDepth = 0;
    uint64_t numLeaves = 1;
    while (numLeaves < leavesNeeded && treeDepth < morton::kResolutionLevel) {
        numLeaves *= 8;
        treeDepth++;
    }
    leafOffset = (numLeaves - 1) / 7;
}

void LinearOctree::refresh_nodes_impl(CelestialBodies &bodies) {
    uint64_t numLeaves = uint64_t(1) << (3 * treeDepth);
    uint64_t totalNodes = leafOffset + numLeaves;

    massCenters.assign(totalNodes, MassCenter{0, Vec3(0, 0, 0)});
    maxRadius.assign(totalNodes, 0.0);
    leafStart.assign(numLeaves + 1, 0);

    //sweep O(n): contar cuántos cuerpos caen en cada hoja
    const int shift = 3 * (morton::kResolutionLevel - treeDepth);
    for (int i = 0; i < numBodies; ++i) {
        leafStart[bodies.get_code(i) >> shift]++;
    }
    //prefijo acumulado: leafStart[l] = inicio del rango de cuerpos de la hoja l
    uint32_t running = 0;
    for (uint64_t l = 0; l < numLeaves; l++) {
        uint32_t count = leafStart[l];
        leafStart[l] = running;
        running += count;
    }
    leafStart[numLeaves] = running;

    //llenar las hojas con rangos contiguos del SoA
    for (int i = 0; i < numBodies; ++i) {
        const uint32_t leafIdx = static_cast<uint32_t>(bodies.get_code(i) >> shift);
        MassCenter& mc = massCenters[leafOffset + leafIdx];
        const double m = bodies.get_mass(i);
        mc.mass += m;
        mc.centerOfMass = mc.centerOfMass + bodies.get_position(i) * m;
        const double r = bodies.get_radius(i);
        if (r > maxRadius[leafOffset + leafIdx]) maxRadius[leafOffset + leafIdx] = r;
    }
    for (uint64_t l = 0; l < numLeaves; l++) {
        MassCenter& mc = massCenters[leafOffset + l];
        if (mc.mass > 0) mc.centerOfMass = mc.centerOfMass / mc.mass;
    }

    compute_mass_centers_bottom_up();
    build_virtual_octrees(bodies);
}

void LinearOctree::build_virtual_octrees(CelestialBodies &bodies) {
    uint64_t numLeaves = uint64_t(1) << (3 * treeDepth);
    leafVirtual.assign((size_t)numLeaves, std::vector<VirtualNode>());
    for (uint64_t l = 0; l < numLeaves; l++) {
        uint64_t a = leafStart[l], b = leafStart[l + 1];
        if (b - a > (uint64_t)CAPACITY)
            build_virtual_tree(bodies, leafVirtual[(size_t)l], a, b, (int)treeDepth);
    }
}

void LinearOctree::build_virtual_tree(CelestialBodies &bodies,
    std::vector<VirtualNode>& nodes, uint64_t a, uint64_t b, int startDepth) {
    struct Item {
        uint64_t start, count;
        int depth;
        size_t nodeIdx;
    };
    std::vector<Item> cur, next;
    VirtualNode root;
    root.mass = 0;
    root.com = Vec3(0, 0, 0);
    root.maxR = 0;
    root.start = (uint32_t)a;
    root.count = (uint32_t)(b - a);
    root.childIdx = 0;
    root.childMask = 0;
    nodes.push_back(root);
    cur.push_back({a, b - a, startDepth, 0});
    while (!cur.empty()) {
        size_t nextStart = nodes.size();
        size_t acc = 0;
        next.clear();
        for (const Item& it : cur) {
            double m = 0;
            Vec3 c(0, 0, 0);
            double mr = 0;
            for (uint64_t j = it.start; j < it.start + it.count; j++) {
                double mi = bodies.get_mass(static_cast<int>(j));
                m += mi;
                c = c + bodies.get_position(static_cast<int>(j)) * mi;
                double ri = bodies.get_radius(static_cast<int>(j));
                if (ri > mr) mr = ri;
            }
            c = c / m;
            nodes[it.nodeIdx].mass = m;
            nodes[it.nodeIdx].com = c;
            nodes[it.nodeIdx].maxR = mr;
            if (it.count <= (uint64_t)CAPACITY || it.depth >= morton::kResolutionLevel) continue;
            //los hijos directos de todos los nodos del nivel van contiguos en
            //el siguiente nivel; childIdx apunta al primero de ellos. No se
            //guardan referencias a nodes a través del push_back (puede realocar)
            uint32_t childIdxVal = (uint32_t)(nextStart + acc);
            uint8_t mask = 0;
            const int shift = 3 * (morton::kResolutionLevel - it.depth - 1);
            auto octant_at = [&](uint64_t pos) {
                return (bodies.get_code(static_cast<int>(pos)) >> shift) & 7ULL;
            };
            uint64_t end = it.start + it.count;
            uint64_t k = it.start;
            while (k < end) {
                uint64_t octant = octant_at(k);
                uint64_t k2 = k + 1;
                while (k2 < end && octant_at(k2) == octant) k2++;
                VirtualNode ch;
                ch.mass = 0;
                ch.com = Vec3(0, 0, 0);
                ch.maxR = 0;
                ch.start = (uint32_t)k;
                ch.count = (uint32_t)(k2 - k);
                ch.childIdx = 0;
                ch.childMask = 0;
                nodes.push_back(ch);
                next.push_back({k, k2 - k, it.depth + 1, nodes.size() - 1});
                mask = (uint8_t)(mask | (uint8_t)(1u << octant));
                acc++;
                k = k2;
            }
            nodes[it.nodeIdx].childIdx = childIdxVal;
            nodes[it.nodeIdx].childMask = mask;
        }
        cur.swap(next);
    }
}

void LinearOctree::compute_mass_centers_bottom_up() {
    //recorrido inverso por índices: los hijos (8i+1..8i+8) siempre tienen
    //índices mayores que el padre, así que un solo pase en orden descendente basta
    for (uint64_t i = leafOffset; i-- > 0;) {
        MassCenter& parent = massCenters[i];
        for (int c = 0; c < 8; c++) {
            const MassCenter& child = massCenters[8 * i + 1 + c];
            if (child.mass > 0) {
                double newMass = parent.mass + child.mass;
                parent.centerOfMass = (parent.centerOfMass * parent.mass
                    + child.centerOfMass * child.mass) / newMass;
                parent.mass = newMass;
            }
            double childMax = maxRadius[8 * i + 1 + c];
            if (childMax > maxRadius[i]) maxRadius[i] = childMax;
        }
    }
}

void LinearOctree::calc_forces_impl(CelestialBodies &bodies) {
    // Versión original (un recorrido por cuerpo):
    // for (int i = 0; i < bodies.size(); i++) {
    //     const double px = bodies.get_posX(i);
    //     const double py = bodies.get_posY(i);
    //     const double pz = bodies.get_posZ(i);
    //     double ax = 0.0, ay = 0.0, az = 0.0;
    //     calc_forces_impl_iterative(bodies, i, px, py, pz, ax, ay, az);
    //     bodies.set_acceleration(i, ax, ay, az);
    // }

    // Versión agrupada: bloques de 4 lanes independientes de CAPACITY, con un
    // único recorrido compartido por los targets del bloque.
    const bool useAVX = true;   // false = escalar, true = AVX2
    const uint64_t numLeaves = uint64_t(1) << (3 * treeDepth);
    for (uint64_t l = 0; l < numLeaves; ++l) {
        const uint64_t a = leafStart[l], b = leafStart[l + 1];
        for (uint64_t start = a; start < b; start += 4) {
            const int count = static_cast<int>(std::min<uint64_t>(4, b - start));
            calc_forces_impl_grouped(bodies, start, count, useAVX);
        }
    }
}

void LinearOctree::calc_forces_impl_grouped(CelestialBodies &bodies,
    uint64_t gStart, int gCount, bool useAVX) {
    if (gCount <= 0 || gCount > 4) return;
    // Recorrido compartido: la decisión de aceptar un monopolo o abrir un nodo
    // se toma una sola vez para todo el grupo, sin máscaras por lane.
    const double* massData = bodies.get_masses_data();
    const double* posXData = bodies.get_posX_data();
    const double* posYData = bodies.get_posY_data();
    const double* posZData = bodies.get_posZ_data();
    const uint64_t gEnd = gStart + static_cast<uint64_t>(gCount);

    // AABB del grupo: la distancia de su punto más cercano al COM de un nodo
    // fuente es una cota inferior de la distancia real de cualquier target del
    // grupo. Si esa cota satisface Barnes-Hut, el monopolo es válido para todos.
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

    // Un nodo fuente solo se agrega como monopolo si no contiene ningún target
    // del grupo (rango de índices solapado => algún cuerpo del grupo está dentro)
    // y si la cota inferior de distancia cumple el criterio θ para todos.
    auto accept_monopole = [&](double cellSize, double mass,
        double cx, double cy, double cz, uint64_t srcStart, uint64_t srcEnd) {
        if (mass == 0) return true;
        if (srcStart < gEnd && gStart < srcEnd) return false;
        const double dm2 = d_min_2(cx, cy, cz);
        return dm2 > 0.0 && cellSize * cellSize < dm2 * theta * theta;
    };

    auto add_monopole = [&](double mass, double cx, double cy, double cz) {
        if (mass == 0) return;
        const double negGm = -units::G * mass;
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

    // Recorrido único para todo el grupo (pila explícita, sin recursión).
    struct StackFrame { int nodeIndex; int depth; };
    StackFrame stack[512];
    int top = 0;
    stack[top++] = {0, 0};

    while (top > 0) {
        const StackFrame frame = stack[--top];
        const int nodeIndex = frame.nodeIndex;
        const int depth = frame.depth;
        const MassCenter& mc = massCenters[nodeIndex];
        if (mc.mass == 0) continue;

        const double nodeSize = spatialSize / static_cast<double>(uint64_t(1) << depth);
        // Los nodos físicos cubren un rango contiguo de hojas (y de índices del
        // SoA ordenado por Morton), lo que permite la prueba exacta de solapamiento.
        const uint64_t leavesUnder = uint64_t(1) << (3 * (treeDepth - depth));
        const uint64_t offsetAtDepth = ((uint64_t(1) << (3 * depth)) - 1) / 7;
        const uint64_t firstLeaf = ((uint64_t)nodeIndex - offsetAtDepth) * leavesUnder;
        const uint64_t srcStart = leafStart[firstLeaf];
        const uint64_t srcEnd = leafStart[firstLeaf + leavesUnder];

        const double comX = mc.centerOfMass.get_x();
        const double comY = mc.centerOfMass.get_y();
        const double comZ = mc.centerOfMass.get_z();
        if (accept_monopole(nodeSize, mc.mass, comX, comY, comZ, srcStart, srcEnd)) {
            add_monopole(mc.mass, comX, comY, comZ);
            continue;
        }

        if (depth == (int)treeDepth) {
            const uint64_t leafIdx = (uint64_t)nodeIndex - leafOffset;
            const std::vector<VirtualNode>& vnodes = leafVirtual[(size_t)leafIdx];
            if (!vnodes.empty()) {
                struct VirtualFrame { uint32_t vnode; int depth; double cellSize; };
                VirtualFrame vstack[512];
                int vtop = 0;
                vstack[vtop++] = {0, (int)treeDepth, nodeSize};
                while (vtop > 0) {
                    const VirtualFrame vf = vstack[--vtop];
                    const VirtualNode& n = vnodes[vf.vnode];
                    const uint64_t vs = n.start, ve = n.start + n.count;
                    if (n.mass == 0 || vs >= ve) continue;
                    const double vx = n.com.get_x(), vy = n.com.get_y(), vz = n.com.get_z();
                    if (accept_monopole(vf.cellSize, n.mass, vx, vy, vz, vs, ve)) {
                        add_monopole(n.mass, vx, vy, vz);
                        continue;
                    }
                    if (n.count <= (uint64_t)CAPACITY || vf.depth >= morton::kResolutionLevel) {
                        add_brute_force(vs, ve);
                        continue;
                    }
                    for (int c = 7; c >= 0; --c) {
                        if (((n.childMask >> c) & 1) == 0) continue;
                        const uint32_t childIdx = n.childIdx +
                            (uint32_t)__builtin_popcount((unsigned)(n.childMask & ((uint8_t)(1u << c) - 1)));
                        vstack[vtop++] = {childIdx, vf.depth + 1, vf.cellSize * 0.5};
                    }
                }
            } else {
                add_brute_force(srcStart, srcEnd);
            }
            continue;
        }

        for (int c = 7; c >= 0; --c)
            stack[top++] = {8 * nodeIndex + 1 + c, depth + 1};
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

void LinearOctree::cell_center_of(int nodeIndex, int depth, double &cx, double &cy, double &cz) const {
    cx = spatialCenter.get_x();
    cy = spatialCenter.get_y();
    cz = spatialCenter.get_z();
    uint64_t k = (uint64_t)nodeIndex - ((1ULL << (3 * depth)) - 1) / 7;
    for (int level = 0; level < depth; level++) {
        int octant = (int)((k >> (3 * (depth - 1 - level))) & 7ULL);
        double off = (spatialSize / static_cast<double>(uint64_t(1) << (level + 1))) / 2.0;
        cx += (octant & 1) ? off : -off;
        cy += (octant & 2) ? off : -off;
        cz += (octant & 4) ? off : -off;
    }
}

Vec3 LinearOctree::cell_center_of(int nodeIndex, int depth) const {
    double cx = 0.0, cy = 0.0, cz = 0.0;
    cell_center_of(nodeIndex, depth, cx, cy, cz);
    return Vec3(cx, cy, cz);
}

void LinearOctree::calc_subgroup(CelestialBodies &bodies, int bodyIndex,
    double px, double py, double pz,
    double &ax, double &ay, double &az,
    uint64_t a, uint64_t b, int depth, double cellSize, double mass,
    double comX, double comY, double comZ,
    const std::vector<VirtualNode>& vnodes, uint32_t vnode) {
    struct SubgroupFrame {
        uint32_t vnode;
        uint64_t a;
        uint64_t b;
        int depth;
        double cellSize;
        double mass;
        double comX;
        double comY;
        double comZ;
    };

    SubgroupFrame stack[512];
    int top = 0;
    stack[top++] = {vnode, a, b, depth, cellSize, mass, comX, comY, comZ};

    while (top > 0) {
        const SubgroupFrame frame = stack[--top];
        if (frame.a >= frame.b) continue;
        if (frame.b - frame.a <= (uint64_t)CAPACITY || frame.depth >= morton::kResolutionLevel) {
            for (uint64_t k = frame.a; k < frame.b; k++) {
                if (static_cast<int>(k) == bodyIndex) continue;
                double dax = 0.0, day = 0.0, daz = 0.0;
                acc_exerted_from_to(
                    -units::G * bodies.get_mass(static_cast<int>(k)),
                    bodies.get_posX(static_cast<int>(k)), bodies.get_posY(static_cast<int>(k)), bodies.get_posZ(static_cast<int>(k)),
                    px, py, pz,
                    dax, day, daz);
                ax += dax;
                ay += day;
                az += daz;
            }
            continue;
        }

        const double d_x = px - frame.comX;
        const double d_y = py - frame.comY;
        const double d_z = pz - frame.comZ;
        const double d_2 = d_x * d_x + d_y * d_y + d_z * d_z;
        //el subgrupo que contiene al cuerpo consultado nunca se agrega como monopolo
        //(fuerza-bruta local); los demás se agregan si satisfacen el criterio θ
        const bool containsBody = static_cast<uint64_t>(bodyIndex) >= frame.a
            && static_cast<uint64_t>(bodyIndex) < frame.b;
        if (!containsBody && d_2 != 0 && frame.cellSize * frame.cellSize < d_2 * theta * theta) {
            double dax = 0.0, day = 0.0, daz = 0.0;
            acc_exerted_from_to(
                -units::G * frame.mass, frame.comX, frame.comY, frame.comZ,
                px, py, pz,
                dax, day, daz);
            ax += dax;
            ay += day;
            az += daz;
            continue;
        }

        //los subgrupos de la siguiente profundidad ya están precomputados (una vez
        //por refresh) en el arreglo compacto de la hoja: recorrido contiguo en caché
        const VirtualNode& node = vnodes[frame.vnode];
        for (int c = 7; c >= 0; --c) {
            if (((node.childMask >> c) & 1) == 0) continue;
            const uint32_t childIdx = node.childIdx +
                (uint32_t)__builtin_popcount((unsigned)(node.childMask & ((uint8_t)(1u << c) - 1)));
            const VirtualNode& child = vnodes[childIdx];
            stack[top++] = {
                childIdx,
                (uint64_t)child.start,
                (uint64_t)child.start + child.count,
                frame.depth + 1,
                frame.cellSize * 0.5,
                child.mass,
                child.com.get_x(),
                child.com.get_y(),
                child.com.get_z()
            };
        }
    }
}

void LinearOctree::calc_forces_impl_iterative(CelestialBodies &bodies, int bodyIndex,
    double px, double py, double pz,
    double &ax, double &ay, double &az) {
    struct StackFrame {
        int nodeIndex;
        int depth;
    };
    StackFrame stack[512];
    int top = 0;
    stack[top++] = {0, 0};

    while (top > 0) {
        const StackFrame frame = stack[--top];
        const int nodeIndex = frame.nodeIndex;
        const int depth = frame.depth;

        const MassCenter& mc = massCenters[nodeIndex];
        if (mc.mass == 0) continue;

        const double comX = mc.centerOfMass.get_x();
        const double comY = mc.centerOfMass.get_y();
        const double comZ = mc.centerOfMass.get_z();
        const double d_x = px - comX;
        const double d_y = py - comY;
        const double d_z = pz - comZ;
        const double d_2 = d_x * d_x + d_y * d_y + d_z * d_z;

        if (d_2 == 0) continue;
        const double nodeSize = spatialSize / static_cast<double>(uint64_t(1) << depth);
        if (nodeSize * nodeSize < d_2 * theta * theta) {
            double dax = 0.0, day = 0.0, daz = 0.0;
            acc_exerted_from_to(
                -units::G * mc.mass, comX, comY, comZ,
                px, py, pz,
                dax, day, daz);
            ax += dax;
            ay += day;
            az += daz;
        }
        else if (depth == (int)treeDepth) {
            //hoja: los cuerpos que contiene son un rango contiguo de índices;
            //si la hoja está saturada se subdivide con el subárbol virtual
            //precomputado (profundidad adaptativa a la densidad local)
            const uint64_t leafIdx = (uint64_t)nodeIndex - leafOffset;
            const std::vector<VirtualNode>& vnodes = leafVirtual[(size_t)leafIdx];
            calc_subgroup(bodies, bodyIndex,
                px, py, pz, ax, ay, az,
                leafStart[leafIdx], leafStart[leafIdx + 1], depth, nodeSize,
                mc.mass, comX, comY, comZ, vnodes, 0);
        }
        else {
            for (int c = 7; c >= 0; --c)
                stack[top++] = {8 * nodeIndex + 1 + c, depth + 1};
        }
    }
}
