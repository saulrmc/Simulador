#pragma once
#ifndef GRAVITYSIM_OCTREE_H
#define GRAVITYSIM_OCTREE_H
#include <cstdint>
#include <immintrin.h>
#include <cmath>
#include <vector>
#include "CelestialBodies.h"
#include "../../Physics.h"
#include "NodeOctree.h"
#include "../SpatialStructure.h"
#include "../geometry.h"
#include "../../../Commons/SimdOps.h"
#include "../../space_filling_curves/Morton.h"


class Octree : public SpatialStructure<Octree> {
    friend class SpatialStructure<Octree>;
public:
    Octree();
    ~Octree();

private:
    void create_space_impl();
    void insert_impl(CelestialBodies& bodies);
    void calc_forces_impl(CelestialBodies& bodies);
    void refresh_nodes_impl(CelestialBodies& bodies);
    void refresh_theta_value_impl();
    void set_size_impl(double s);
    void set_center_impl(Vec3 c);
    double get_size_impl() const;
    Vec3 get_center_impl() const;
    double get_theta_impl() const;

    template<typename Callback>
    void query_region_impl(Callback&& on_pair, CelestialBodies& bodies, int bodyIndex) {
        recursive_query_region(root, std::forward<Callback>(on_pair), bodies, bodyIndex);
    }

    NodeOctree* root;
    void build_node(NodeOctree* node, CelestialBodies& bodies, uint32_t lo, uint32_t hi, int depth);
    // void recursively_calc_forces(const NodeOctree* node,
    //     CelestialBodies& bodies, int bodyIndex, double px, double py, double pz,
    //     double bodyMass, double &fx, double &fy, double &fz);
    void recursively_calc_forces(const NodeOctree* node,
        CelestialBodies& bodies, int bodyIndex, double px, double py, double pz,
        double &ax, double &ay, double &az);
    // void iterative_calc_forces(CelestialBodies& bodies,
    //     int bodyIndex, double px, double py, double pz,
    //     double &ax, double &ay, double &az) const;
    void iterative_calc_forces(CelestialBodies& bodies,
        int bodyIndex, double px, double py, double pz,
    double &ax, double &ay, double &az) const;
    struct GroupCtx;
    static double d_min_2(const GroupCtx& ctx, double cx, double cy, double cz);
    static bool accept_monopole(const GroupCtx& ctx, const ElementOctree& el);
    static void add_monopole(GroupCtx& ctx, const ElementOctree& el);
    static void add_brute_force(GroupCtx& ctx, uint64_t a, uint64_t b);
    void calc_forces_impl_grouped(CelestialBodies& bodies,
        uint64_t gStart, int gCount) const;

    template<typename Callback>
    void recursive_query_region(NodeOctree* node, Callback&& on_pair,
        CelestialBodies& bodies, int bodyIndex) {
        if (!node) return;
        if (bodies.is_deleted(bodyIndex)) return;
        const double r = bodies.get_radius(bodyIndex) + node->element_octree.maxRadius;
        const double px = bodies.get_posX(bodyIndex);
        const double py = bodies.get_posY(bodyIndex);
        const double pz = bodies.get_posZ(bodyIndex);
        const double ncx = node->element_octree.center.get_x();
        const double ncy = node->element_octree.center.get_y();
        const double ncz = node->element_octree.center.get_z();
        double cx = 0.0, cy = 0.0, cz = 0.0;
        closest_point(ncx, ncy, ncz, node->element_octree.size, px, py, pz, cx, cy, cz);
        const double dx = cx - px;
        const double dy = cy - py;
        const double dz = cz - pz;
        if ((dx * dx + dy * dy + dz * dz) > r * r) return;
        if (node->has_children()) {
            for (int i = 0; i < 8; i++)
                recursive_query_region(&node->children[i], on_pair, bodies, bodyIndex);
        }
        else {
            const uint32_t start = node->element_octree.firstBody;
            const uint32_t end = start + node->element_octree.numBodies;
            for (uint32_t otherIndex = start; otherIndex < end; ++otherIndex) {
                if (static_cast<int>(otherIndex) != bodyIndex && bodyIndex < static_cast<int>(otherIndex))
                    on_pair(bodies, bodyIndex, static_cast<int>(otherIndex));
            }
        }
    }

    void recursive_refresh_nodes(NodeOctree* node);
    int num_bodies;
    double theta = 0, theta2 = 0;
    double size;
    Vec3 center;
};

struct Octree::GroupCtx {
    const double* massData;
    const double* posXData;
    const double* posYData;
    const double* posZData;
    uint64_t gStart;
    uint64_t gEnd;
    double theta2;
    double minX, maxX, minY, maxY, minZ, maxZ;
    __m256d vtx, vty, vtz;
    __m256d axs, ays, azs;
};


inline Octree::Octree() {
    root = nullptr;
    num_bodies = 0;
    theta = 0;
    size = 0;
    name = "Octree";
}

inline Octree::~Octree() {
    delete root;
}

inline void Octree::create_space_impl() {
    if (root != nullptr) delete root;
    root = new NodeOctree();
    root->element_octree.size = this->size;
    root->element_octree.center = this->center;
    num_bodies = 0;
}


inline void Octree::refresh_nodes_impl(CelestialBodies& bodies) {
    recursive_refresh_nodes(root);
}

inline void Octree::refresh_theta_value_impl() {
    // TODO: también sería bueno probarlo para ver si realmente
    // esos valores están buenos para esos rangos
    if (num_bodies < 100) this->theta = 0;
    else if (num_bodies < 1000) this->theta = 0.3;
    else if (num_bodies < 10000) this->theta = 0.5;
    else if (num_bodies < 100000) this->theta = 0.6;
    else if (num_bodies < 1000000) this->theta = 0.7;
    else theta = 0.8;
    theta2 = theta * theta;
}

inline void Octree::set_size_impl(double s) {
    this->size = s;
}

inline void Octree::set_center_impl(Vec3 c) {
    this->center = c;
}

inline double Octree::get_size_impl() const {
    return this->size;
}

inline Vec3 Octree::get_center_impl() const {
    return this->center;
}

inline double Octree::get_theta_impl() const {
    return this->theta;
}

inline void Octree::calc_forces_impl_grouped(CelestialBodies& bodies,
    uint64_t gStart, int gCount) const {
    if (!root || root->element_octree.mass == 0 || gCount <= 0 || gCount > 4) return;
    const double* massData = bodies.get_masses_data();
    const double* posXData = bodies.get_posX_data();
    const double* posYData = bodies.get_posY_data();
    const double* posZData = bodies.get_posZ_data();
    const uint64_t gEnd = gStart + static_cast<uint64_t>(gCount);

    __m256d vtx, vty, vtz;
    if (gCount == 4) {
        vtx = _mm256_loadu_pd(posXData + gStart);
        vty = _mm256_loadu_pd(posYData + gStart);
        vtz = _mm256_loadu_pd(posZData + gStart);
    } else {
        const __m256i mask = _mm256_cmpgt_epi64(
            _mm256_set1_epi64x(static_cast<long long>(gCount)),
            _mm256_setr_epi64x(0, 1, 2, 3));
        // Las lanes inactivas toman el valor de la lane 0 para no contaminar el AABB
        // del grupo (y al no escribirse luego en el epílogo, su valor es irrelevante).
        const __m256d maskPd = _mm256_castsi256_pd(mask);
        const __m256d rawX = _mm256_maskload_pd(posXData + gStart, mask);
        const __m256d rawY = _mm256_maskload_pd(posYData + gStart, mask);
        const __m256d rawZ = _mm256_maskload_pd(posZData + gStart, mask);
        vtx = _mm256_blendv_pd(_mm256_permute4x64_pd(rawX, 0), rawX, maskPd);
        vty = _mm256_blendv_pd(_mm256_permute4x64_pd(rawY, 0), rawY, maskPd);
        vtz = _mm256_blendv_pd(_mm256_permute4x64_pd(rawZ, 0), rawZ, maskPd);
    }

    GroupCtx ctx;
    ctx.massData = massData;
    ctx.posXData = posXData;
    ctx.posYData = posYData;
    ctx.posZData = posZData;
    ctx.gStart = gStart;
    ctx.gEnd = gEnd;
    ctx.theta2 = theta2;
    ctx.minX = hmin_double_avx(vtx); ctx.maxX = hmax_double_avx(vtx);
    ctx.minY = hmin_double_avx(vty); ctx.maxY = hmax_double_avx(vty);
    ctx.minZ = hmin_double_avx(vtz); ctx.maxZ = hmax_double_avx(vtz);
    ctx.vtx = vtx;
    ctx.vty = vty;
    ctx.vtz = vtz;
    ctx.axs = _mm256_setzero_pd();
    ctx.ays = _mm256_setzero_pd();
    ctx.azs = _mm256_setzero_pd();

    const NodeOctree* stack[256];
    int top = 0;
    stack[top++] = root;
    while (top > 0) {
        const NodeOctree* node = stack[--top];
        const ElementOctree& el = node->element_octree;
        if (el.mass == 0) continue;
        if (accept_monopole(ctx, el)) {
            add_monopole(ctx, el);
            continue;
        }
        if (!node->has_children()) {
            add_brute_force(ctx, el.firstBody, el.firstBody + el.numBodies);
            continue;
        }
        for (int c = 7; c >= 0; --c) {
            if (const NodeOctree* child = &node->children[c]; child->element_octree.mass > 0) stack[top++] = child;
        }
    }

    double* accXData = bodies.get_accX_data();
    double* accYData = bodies.get_accY_data();
    double* accZData = bodies.get_accZ_data();
    if (gCount == 4) {
        _mm256_storeu_pd(accXData + gStart, ctx.axs);
        _mm256_storeu_pd(accYData + gStart, ctx.ays);
        _mm256_storeu_pd(accZData + gStart, ctx.azs);
    } else {
        const __m256i mask = _mm256_cmpgt_epi64(
            _mm256_set1_epi64x(static_cast<long long>(gCount)),
            _mm256_setr_epi64x(0, 1, 2, 3));
        _mm256_maskstore_pd(accXData + gStart, mask, ctx.axs);
        _mm256_maskstore_pd(accYData + gStart, mask, ctx.ays);
        _mm256_maskstore_pd(accZData + gStart, mask, ctx.azs);
    }
}

#endif //GRAVITYSIM_OCTREE_H
