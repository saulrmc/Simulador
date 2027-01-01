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



#endif //GRAVITYSIM_OCTREE_H
