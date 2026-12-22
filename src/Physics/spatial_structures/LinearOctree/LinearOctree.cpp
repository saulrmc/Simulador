//
// Created by saul on 23/07/26.
//

#include "LinearOctree.h"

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
    for (int i = 0; i < bodies.size(); i++) {
        const double px = bodies.get_posX(i);
        const double py = bodies.get_posY(i);
        const double pz = bodies.get_posZ(i);
        double ax = 0.0, ay = 0.0, az = 0.0;
        // const double bodyMass = bodies.get_mass(i);
        // double fx = 0.0, fy = 0.0, fz = 0.0;
        // calc_forces_impl_recursive(bodies, i, px, py, pz, bodyMass, fx, fy, fz, 0, 0);
        // bodies.set_acceleration(i, fx, fy, fz);
        calc_forces_impl_recursive(bodies, i, px, py, pz, ax, ay, az, 0, 0);
        bodies.set_acceleration(i, ax, ay, az);
    }
}

void LinearOctree::calc_subgroup(CelestialBodies &bodies, int bodyIndex,
    double px, double py, double pz,
    double &ax, double &ay, double &az,
    uint64_t a, uint64_t b, int depth, double cellSize, double mass,
    double comX, double comY, double comZ,
    const std::vector<VirtualNode>& vnodes, uint32_t vnode) {
    if (a >= b) return;
    if (b - a <= (uint64_t)CAPACITY || depth >= morton::kResolutionLevel) {
        for (uint64_t k = a; k < b; k++) {
            if (static_cast<int>(k) == bodyIndex) continue;
            double dax = 0.0, day = 0.0, daz = 0.0;
            // force_exerted_from_to(
            //     bodies.get_mass(static_cast<int>(k)),
            //     bodies.get_posX(static_cast<int>(k)), bodies.get_posY(static_cast<int>(k)), bodies.get_posZ(static_cast<int>(k)),
            //     bodyMass, px, py, pz,
            //     dfx, dfy, dfz);
            acc_exerted_from_to(
                bodies.get_mass(static_cast<int>(k)),
                bodies.get_posX(static_cast<int>(k)), bodies.get_posY(static_cast<int>(k)), bodies.get_posZ(static_cast<int>(k)),
                px, py, pz,
                dax, day, daz);
            ax += dax;
            ay += day;
            az += daz;
        }
        return;
    }
    const double d_x = px - comX;
    const double d_y = py - comY;
    const double d_z = pz - comZ;
    const double d_2 = d_x * d_x + d_y * d_y + d_z * d_z;
    //el subgrupo que contiene al cuerpo consultado nunca se agrega como monopolo
    //(fuerza-bruta local); los demás se agregan si satisfacen el criterio θ
    const bool containsBody = static_cast<uint64_t>(bodyIndex) >= a && static_cast<uint64_t>(bodyIndex) < b;
    if (!containsBody && d_2 != 0 && cellSize * cellSize < d_2 * theta * theta) {
        double dax = 0.0, day = 0.0, daz = 0.0;
        // force_exerted_from_to(
        //     mass, comX, comY, comZ,
        //     bodyMass, px, py, pz,
        //     dfx, dfy, dfz);
        acc_exerted_from_to(
            mass, comX, comY, comZ,
            px, py, pz,
            dax, day, daz);
        ax += dax;
        ay += day;
        az += daz;
        return;
    }
    //los subgrupos de la siguiente profundidad ya están precomputados (una vez
    //por refresh) en el arreglo compacto de la hoja: recorrido contiguo en caché
    const VirtualNode& node = vnodes[vnode];
    for (int c = 0; c < 8; c++) {
        if (((node.childMask >> c) & 1) == 0) continue;
        uint32_t childIdx = node.childIdx +
            (uint32_t)__builtin_popcount((unsigned)(node.childMask & ((uint8_t)(1u << c) - 1)));
        const VirtualNode& child = vnodes[childIdx];
        calc_subgroup(bodies, bodyIndex,
            px, py, pz, ax, ay, az,
            (uint64_t)child.start, (uint64_t)child.start + child.count, depth + 1,
            cellSize * 0.5, child.mass,
            child.com.get_x(), child.com.get_y(), child.com.get_z(),
            vnodes, childIdx);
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

void LinearOctree::calc_forces_impl_recursive(CelestialBodies &bodies, int bodyIndex,
    double px, double py, double pz,
    double &ax, double &ay, double &az,
    int nodeIndex, int depth) {
    const MassCenter& mc = massCenters[nodeIndex];
    if (mc.mass == 0) return;

    const double comX = mc.centerOfMass.get_x();
    const double comY = mc.centerOfMass.get_y();
    const double comZ = mc.centerOfMass.get_z();
    const double d_x = px - comX;
    const double d_y = py - comY;
    const double d_z = pz - comZ;
    const double d_2 = d_x * d_x + d_y * d_y + d_z * d_z;

    if (d_2 == 0) return;
    double nodeSize = spatialSize / static_cast<double>(uint64_t(1) << depth);
    if (nodeSize * nodeSize < d_2 * theta * theta) {
        double dax = 0.0, day = 0.0, daz = 0.0;
        // force_exerted_from_to(
        //     mc.mass, comX, comY, comZ,
        //     bodyMass, px, py, pz,
        //     dfx, dfy, dfz);
        acc_exerted_from_to(
            mc.mass, comX, comY, comZ,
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
        uint64_t leafIdx = nodeIndex - leafOffset;
        const std::vector<VirtualNode>& vnodes = leafVirtual[(size_t)leafIdx];
        calc_subgroup(bodies, bodyIndex,
            px, py, pz, ax, ay, az,
            leafStart[leafIdx], leafStart[leafIdx + 1], depth, (double)nodeSize,
            mc.mass, comX, comY, comZ, vnodes, 0);
    }
    else {
        for (int c = 0; c < 8; c++)
            calc_forces_impl_recursive(bodies, bodyIndex, px, py, pz, ax, ay, az,
                8 * nodeIndex + 1 + c, depth + 1);
    }
}

