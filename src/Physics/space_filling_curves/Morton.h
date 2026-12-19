#pragma once
#ifndef SIMULADORGRAVITACIONAL_MORTON_H
#define SIMULADORGRAVITACIONAL_MORTON_H

#include <algorithm>
#include <cstdint>
#include <vector>
#include <x86gprintrin.h>

#include "../../Commons/CelestialBodies.h"

namespace morton {

inline uint64_t encode3d(double posX, double posY, double posZ,
    double minPosX, double minPosY, double minPosZ,
    int resolutionLevel, double size) {
    double normX = ((posX - minPosX) / size);
    double normY = ((posY - minPosY) / size);
    double normZ = ((posZ - minPosZ) / size);
    if (normX < 0) normX = 0;
    if (normX > 1) normX = 1;
    if (normY < 0) normY = 0;
    if (normY > 1) normY = 1;
    if (normZ < 0) normZ = 0;
    if (normZ > 1) normZ = 1;

    uint32_t maxVal = 1u << resolutionLevel;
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
};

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

} // namespace morton

#endif
