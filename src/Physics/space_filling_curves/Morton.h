#pragma once
#ifndef SIMULADORGRAVITACIONAL_MORTON_H
#define SIMULADORGRAVITACIONAL_MORTON_H

#include <algorithm>
#include <cstdint>
#include <vector>
#include <x86gprintrin.h>

#include "../../Commons/CelestialBodies.h"

namespace morton {

// Bits por coordenada en el código Morton. 3 * 21 = 63 bits caben en el
// uint64_t usado por las máscaras _pdep_u64 de abajo.
constexpr int kResolutionLevel = 10;
static_assert(kResolutionLevel <= 21, "Morton: máximo 21 bits por coordenada");

inline uint64_t encode3d(double posX, double posY, double posZ,
    double minPosX, double minPosY, double minPosZ,
    double size, int bits = kResolutionLevel) {
    double normX = ((posX - minPosX) / size);
    double normY = ((posY - minPosY) / size);
    double normZ = ((posZ - minPosZ) / size);
    if (normX < 0) normX = 0;
    if (normX > 1) normX = 1;
    if (normY < 0) normY = 0;
    if (normY > 1) normY = 1;
    if (normZ < 0) normZ = 0;
    if (normZ > 1) normZ = 1;

    uint32_t maxVal = 1u << bits;
    uint32_t discrX = static_cast<uint32_t>(normX * maxVal);
    uint32_t discrY = static_cast<uint32_t>(normY * maxVal);
    uint32_t discrZ = static_cast<uint32_t>(normZ * maxVal);
    if (discrX >= maxVal) discrX = maxVal - 1;
    if (discrY >= maxVal) discrY = maxVal - 1;
    if (discrZ >= maxVal) discrZ = maxVal - 1;

    uint64_t mx = _pdep_u64(discrX, 0x1249249249249249ULL);
    uint64_t my = _pdep_u64(discrY, 0x2492492492492492ULL);
    uint64_t mz = _pdep_u64(discrZ, 0x4924924924924924ULL);

    return mx | my | mz;
}

struct MortonIndex {
    uint64_t code = 0;
    int bodyIndex = -1;

    int get_body_index() const { return bodyIndex; }
    int& mutable_body_index() { return bodyIndex; }
};

inline bool less_by_morton(const CelestialBodies &bodies, int a, int b) {
    const uint64_t codeA = bodies.get_code(a);
    const uint64_t codeB = bodies.get_code(b);
    if (codeA != codeB) return codeA < codeB;
    return a < b;
}

template<typename Element>
inline void sort_elements_by_morton(const CelestialBodies &bodies, std::vector<Element> &elements) {
    std::sort(elements.begin(), elements.end(),
        [&bodies](const Element& a, const Element& b) {
            return less_by_morton(bodies, a.get_body_index(), b.get_body_index());
        });
}

template<typename Element>
inline void reorder_bodies_by_index(CelestialBodies &bodies, std::vector<Element> &elements) {
    //Permutación en el lugar: el elemento i debe terminar con el cuerpo A[σ(i)],
    //donde σ(i) = elements[i].get_body_index(). Se recorren los ciclos de σ y se rota
    //los cuerpos hacia atrás a lo largo de cada ciclo con swaps adyacentes.
    size_t n = elements.size();
    for (size_t i = 0; i < n; ++i) {
        if (static_cast<size_t>(elements[i].get_body_index()) == i) continue;
        std::vector<size_t> cycle;
        cycle.push_back(i);
        size_t cur = static_cast<size_t>(elements[i].get_body_index());
        while (cur != i) {
            cycle.push_back(cur);
            cur = static_cast<size_t>(elements[cur].get_body_index());
        }
        for (size_t k = 0; k + 1 < cycle.size(); ++k)
            bodies.swap(cycle[k], cycle[k + 1]);
        for (size_t c : cycle) {
            if constexpr (requires { elements[c].mutable_body_index(); })
                elements[c].mutable_body_index() = static_cast<int>(c);
            else
                elements[c].set_body_index(static_cast<int>(c));
        }
    }
}

inline void recompute_codes(CelestialBodies &bodies, double size, const Vec3 &center) {
    const Vec3 minPos = center - Vec3(size / 2.0, size / 2.0, size / 2.0);
    const int n = static_cast<int>(bodies.size());
    for (int i = 0; i < n; ++i) {
        bodies.set_code(encode3d(
            bodies.get_posX(i), bodies.get_posY(i), bodies.get_posZ(i),
            minPos.get_x(), minPos.get_y(), minPos.get_z(), size), i);
    }
}

inline void sort_bodies_by_morton(CelestialBodies &bodies, double size, const Vec3 &center) {
    recompute_codes(bodies, size, center);

    const int n = static_cast<int>(bodies.size());
    std::vector<MortonIndex> order;
    order.reserve(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i)
        order.push_back(MortonIndex{bodies.get_code(i), i});

    std::sort(order.begin(), order.end(),
        [](const MortonIndex& a, const MortonIndex& b) {
            if (a.code != b.code) return a.code < b.code;
            return a.bodyIndex < b.bodyIndex;
        });

    reorder_bodies_by_index(bodies, order);
}

} // namespace morton

#endif
