//
// Created by Saúl on 21/12/2025.
//
#pragma once
#ifndef GRAVITYSIM_CELESTIALBODY_H
#define GRAVITYSIM_CELESTIALBODY_H
#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>
#include "Vec3.h"

class CelestialBodies {
    public:
    CelestialBodies();
    ~CelestialBodies();

    std::string get_name(int index) const;
    void set_name(const std::string &name, int index);
    Vec3 get_velocity(int index) const;
    void set_velocity(const Vec3 &velocity, int index);
    void set_velocity(int index, const double x, const double y, const double z);
    Vec3 get_position(int index) const;
    void set_position(const Vec3 &position, int index);
    void set_position(int index, const double x, const double y, const double z);
    Vec3 get_acceleration(int index) const;
    void set_acceleration(const Vec3 &acceleration, int index);
    void set_acceleration(int index, const double x, const double y, const double z);
    double get_mass(int index) const;
    void set_mass(const double mass, int index);
    double get_radius(int index) const;
    void set_radius(const double radius, int index);
    uint64_t get_code(int index) const;
    void set_code(const uint64_t code, int index);

    int get_index() const;
    void set_index(const int index);
    double get_posX(int index) const;
    void set_posX(const double x, int index);
    double get_posY(int index) const;
    void set_posY(const double y, int index);
    double get_posZ(int index) const;
    void set_posZ(const double z, int index);
    double get_velX(int index) const;
    void set_velX(const double x, int index);
    double get_velY(int index) const;
    void set_velY(const double y, int index);
    double get_velZ(int index) const;
    void set_velZ(const double z, int index);
    double get_accX(int index) const;
    void set_accX(const double x, int index);
    double get_accY(int index) const;
    void set_accY(const double y, int index);
    double get_accZ(int index) const;
    void set_accZ(const double z, int index);

    const double* get_posX_data() const;
    const double* get_posY_data() const;
    const double* get_posZ_data() const;
    const double* get_masses_data() const;
    const uint64_t* get_codes_data() const;

    double* get_accX_data();
    double* get_accY_data();
    double* get_accZ_data();

    void push_back_name(const std::string &name);
    void push_back_velocity(const Vec3 &velocity);
    void push_back_velocity(const double x, const double y, const double z);
    void push_back_position(const Vec3 &position);
    void push_back_position(const double x, const double y, const double z);
    void push_back_acceleration(const Vec3 &acceleration);
    void push_back_acceleration(const double x, const double y, const double z);
    void push_back_mass(const double mass);
    void push_back_radius(const double radius);
    void push_back_code(const uint64_t code);
    void push_back_deleted(const bool deleted);
    void pop_back_name();
    void pop_back_velocity();
    void pop_back_position();
    void pop_back_acceleration();
    void pop_back_mass();
    void pop_back_radius();
    void pop_back_code();
    void pop_back_deleted();

    bool is_deleted(int index) const;
    void mark_deleted(int index);
    void clear_deleted();
    int apply_deletions();

    std::string back_name() const;
    Vec3 back_position() const;
    Vec3 back_velocity() const;
    Vec3 back_acceleration() const;
    double back_mass() const;
    double back_radius() const;
    uint64_t back_code() const;
    bool back_is_deleted() const;

    unsigned long int size() const;
    void reserve(size_t capacity);

    void operator=(int index);
    bool operator==(int index) const;

    void swap(size_t idx, size_t target_idx) ;

private:
    std::vector<std::string> names{};
    std::vector<double> masses{};
    std::vector<double> radii{};
    std::vector<uint64_t> codes{};
    std::vector<bool> deleted{};
    std::vector<double> posXs{};
    std::vector<double> posYs{};
    std::vector<double> posZs{};
    std::vector<double> velXs{};
    std::vector<double> velYs{};
    std::vector<double> velZs{};
    std::vector<double> accXs{};
    std::vector<double> accYs{};
    std::vector<double> accZs{};
};


inline CelestialBodies::CelestialBodies() {
}

inline CelestialBodies::~CelestialBodies() {
}

inline void CelestialBodies::reserve(size_t capacity) {
    this->names.reserve(capacity);
    this->velXs.reserve(capacity);
    this->velYs.reserve(capacity);
    this->velZs.reserve(capacity);
    this->posXs.reserve(capacity);
    this->posYs.reserve(capacity);
    this->posZs.reserve(capacity);
    this->accXs.reserve(capacity);
    this->accYs.reserve(capacity);
    this->accZs.reserve(capacity);
    this->masses.reserve(capacity);
    this->radii.reserve(capacity);
    this->codes.reserve(capacity);
    this->deleted.reserve(capacity);
}

inline std::string CelestialBodies::get_name(int index) const {
    return names[index];
}

inline void CelestialBodies::set_name(const std::string &name, int index) {
    this->names[index] = name;
}

inline Vec3 CelestialBodies::get_velocity(int index) const {
    return Vec3(this->velXs[index], this->velYs[index], this->velZs[index]);
}

inline void CelestialBodies::set_velocity(const Vec3 &velocity, int index) {
    this->velXs[index] = velocity.get_x();
    this->velYs[index] = velocity.get_y();
    this->velZs[index] = velocity.get_z();
}

inline void CelestialBodies::set_velocity(int index, const double x, const double y, const double z) {
    this->velXs[index] = x;
    this->velYs[index] = y;
    this->velZs[index] = z;
}

inline Vec3 CelestialBodies::get_position(int index) const {
    return Vec3(this->posXs[index], this->posYs[index], this->posZs[index]);
}

inline void CelestialBodies::set_position(const Vec3 &position, int index) {
    this->posXs[index] = position.get_x();
    this->posYs[index] = position.get_y();
    this->posZs[index] = position.get_z();
}

inline void CelestialBodies::set_position(int index, const double x, const double y, const double z) {
    this->posXs[index] = x;
    this->posYs[index] = y;
    this->posZs[index] = z;
}

inline Vec3 CelestialBodies::get_acceleration(int index) const {
    return Vec3(this->accXs[index], this->accYs[index], this->accZs[index]);
}

inline void CelestialBodies::set_acceleration(const Vec3 &acceleration, int index) {
    this->accXs[index] = acceleration.get_x();
    this->accYs[index] = acceleration.get_y();
    this->accZs[index] = acceleration.get_z();
}

inline void CelestialBodies::set_acceleration(int index, const double x, const double y, const double z) {
    this->accXs[index] = x;
    this->accYs[index] = y;
    this->accZs[index] = z;
}

inline double CelestialBodies::get_mass(int index) const {
    return masses[index];
}

inline void CelestialBodies::set_mass(const double mass, int index) {
    this->masses[index] = mass;
}

inline double CelestialBodies::get_radius(int index) const {
    return this->radii[index];

}

inline void CelestialBodies::set_radius(const double radius, int index) {
    this->radii[index] = radius;
}

inline uint64_t CelestialBodies::get_code(int index) const {
    return this->codes[index];
}

inline void CelestialBodies::set_code(const uint64_t code, int index) {
    this->codes[index] = code;
}


inline double CelestialBodies::get_posX(int index) const {
    return posXs[index];
}

inline void CelestialBodies::set_posX(const double x, int index) {
    posXs[index] = x;
}

inline double CelestialBodies::get_posY(int index) const {
    return posYs[index];
}

inline void CelestialBodies::set_posY(const double y, int index) {
    posYs[index] = y;
}

inline double CelestialBodies::get_posZ(int index) const {
    return posZs[index];
}

inline void CelestialBodies::set_posZ(const double z, int index) {
    posZs[index] = z;
}

inline double CelestialBodies::get_velX(int index) const {
    return velXs[index];
}

inline void CelestialBodies::set_velX(const double x, int index) {
    velXs[index] = x;
}

inline double CelestialBodies::get_velY(int index) const {
    return velYs[index];
}

inline void CelestialBodies::set_velY(const double y, int index) {
    velYs[index] = y;
}

inline double CelestialBodies::get_velZ(int index) const {
    return velZs[index];
}

inline void CelestialBodies::set_velZ(const double z, int index) {
    velZs[index] = z;
}

inline double CelestialBodies::get_accX(int index) const {
    return accXs[index];
}

inline void CelestialBodies::set_accX(const double x, int index) {
    accXs[index] = x;
}

inline double CelestialBodies::get_accY(int index) const {
    return accYs[index];
}

inline void CelestialBodies::set_accY(const double y, int index) {
    accYs[index] = y;
}

inline double CelestialBodies::get_accZ(int index) const {
    return accZs[index];
}

inline void CelestialBodies::set_accZ(const double z, int index) {
    accZs[index] = z;
}

inline const double * CelestialBodies::get_posX_data() const {
    return posXs.data();
}

inline const double * CelestialBodies::get_posY_data() const {
    return posYs.data();
}

inline const double * CelestialBodies::get_posZ_data() const {
    return posZs.data();
}

inline const double * CelestialBodies::get_masses_data() const {
    return masses.data();
}

inline const uint64_t * CelestialBodies::get_codes_data() const {
    return codes.data();
}

inline double* CelestialBodies::get_accX_data() {
    return accXs.data();
}

inline double* CelestialBodies::get_accY_data() {
    return accYs.data();
}

inline double* CelestialBodies::get_accZ_data() {
    return accZs.data();
}

inline void CelestialBodies::push_back_name(const std::string &name) {
    this->names.push_back(name);
}

inline void CelestialBodies::push_back_velocity(const Vec3 &velocity) {
    this->push_back_velocity(velocity.get_x(), velocity.get_y(), velocity.get_z());
}

inline void CelestialBodies::push_back_velocity(const double x, const double y, const double z) {
    this->velXs.push_back(x);
    this->velYs.push_back(y);
    this->velZs.push_back(z);
}

inline void CelestialBodies::push_back_position(const Vec3 &position) {
    this->push_back_position(position.get_x(), position.get_y(), position.get_z());
}

inline void CelestialBodies::push_back_position(const double x, const double y, const double z) {
    this->posXs.push_back(x);
    this->posYs.push_back(y);
    this->posZs.push_back(z);
}

inline void CelestialBodies::push_back_acceleration(const Vec3 &acceleration) {
    this->push_back_acceleration(acceleration.get_x(), acceleration.get_y(), acceleration.get_z());
}

inline void CelestialBodies::push_back_acceleration(const double x, const double y, const double z) {
    this->accXs.push_back(x);
    this->accYs.push_back(y);
    this->accZs.push_back(z);
}

inline void CelestialBodies::push_back_mass(const double mass) {
    this->masses.push_back(mass);
}

inline void CelestialBodies::push_back_radius(const double radius) {
    this->radii.push_back(radius);
}

inline void CelestialBodies::push_back_code(const uint64_t code) {
    this->codes.push_back(code);
}

inline void CelestialBodies::pop_back_name() {
    this->names.pop_back();
}

inline void CelestialBodies::pop_back_velocity() {
    this->velXs.pop_back();
    this->velYs.pop_back();
    this->velZs.pop_back();
}

inline void CelestialBodies::pop_back_position() {
    this->posXs.pop_back();
    this->posYs.pop_back();
    this->posZs.pop_back();
}

inline void CelestialBodies::pop_back_acceleration() {
    this->accXs.pop_back();
    this->accYs.pop_back();
    this->accZs.pop_back();
}

inline void CelestialBodies::pop_back_mass() {
    this->masses.pop_back();
}

inline void CelestialBodies::pop_back_radius() {
    this->radii.pop_back();
}

inline void CelestialBodies::pop_back_code() {
    this->codes.pop_back();
}

inline void CelestialBodies::push_back_deleted(const bool isDeleted) {
    this->deleted.push_back(isDeleted);
}

inline void CelestialBodies::pop_back_deleted() {
    this->deleted.pop_back();
}

inline bool CelestialBodies::is_deleted(int index) const {
    return this->deleted[index];
}

inline void CelestialBodies::mark_deleted(int index) {
    this->deleted[index] = true;
}

inline void CelestialBodies::clear_deleted() {
    std::fill(this->deleted.begin(), this->deleted.end(), false);
}

inline int CelestialBodies::apply_deletions() {
    std::vector<int> toDelete;
    for (int i = 0; i < (int)this->deleted.size(); i++) {
        if (this->deleted[i]) toDelete.push_back(i);
    }
    std::sort(toDelete.begin(), toDelete.end(), std::greater<int>());
    for (int idx : toDelete) {
        int last = (int)this->names.size() - 1;
        if (idx != last) {
            this->names[idx] = this->names[last];
            this->posXs[idx] = this->posXs[last];
            this->posYs[idx] = this->posYs[last];
            this->posZs[idx] = this->posZs[last];
            this->velXs[idx] = this->velXs[last];
            this->velYs[idx] = this->velYs[last];
            this->velZs[idx] = this->velZs[last];
            this->accXs[idx] = this->accXs[last];
            this->accYs[idx] = this->accYs[last];
            this->accZs[idx] = this->accZs[last];
            this->masses[idx] = this->masses[last];
            this->radii[idx] = this->radii[last];
            this->codes[idx] = this->codes[last];
            this->deleted[idx] = this->deleted[last];
        }
        this->names.pop_back();
        this->posXs.pop_back();
        this->posYs.pop_back();
        this->posZs.pop_back();
        this->velXs.pop_back();
        this->velYs.pop_back();
        this->velZs.pop_back();
        this->accXs.pop_back();
        this->accYs.pop_back();
        this->accZs.pop_back();
        this->masses.pop_back();
        this->radii.pop_back();
        this->codes.pop_back();
        this->deleted.pop_back();
    }
    return (int)toDelete.size();
}

inline std::string CelestialBodies::back_name() const {
    return this->names.back();
}

inline Vec3 CelestialBodies::back_position() const {
    return Vec3(this->posXs.back(), this->posYs.back(), this->posZs.back());
}

inline Vec3 CelestialBodies::back_velocity() const {
    return Vec3(this->velXs.back(), this->velYs.back(), this->velZs.back());
}

inline Vec3 CelestialBodies::back_acceleration() const {
    return Vec3(this->accXs.back(), this->accYs.back(), this->accZs.back());
}

inline double CelestialBodies::back_mass() const {
    return this->masses.back();
}

inline double CelestialBodies::back_radius() const {
    return this->radii.back();
}

inline uint64_t CelestialBodies::back_code() const {
    return this->codes.back();
}

inline bool CelestialBodies::back_is_deleted() const {
    return this->deleted.back();
}

inline unsigned long int CelestialBodies::size() const {
    const auto n = this->names.size();
    if (this->posXs.size() == n
        and this->posYs.size() == n
        and this->posZs.size() == n
        and this->velXs.size() == n
        and this->velYs.size() == n
        and this->velZs.size() == n
        and this->accXs.size() == n
        and this->accYs.size() == n
        and this->accZs.size() == n
        and this->masses.size() == n
        and this->radii.size() == n
        and this->codes.size() == n
        and this->deleted.size() == n)
        return n;
    return 0;
}

inline void CelestialBodies::swap(size_t idx, size_t target_idx) {
    std::swap(this->names[idx], this->names[target_idx]);
    std::swap(this->posXs[idx], this->posXs[target_idx]);
    std::swap(this->posYs[idx], this->posYs[target_idx]);
    std::swap(this->posZs[idx], this->posZs[target_idx]);
    std::swap(this->velXs[idx], this->velXs[target_idx]);
    std::swap(this->velYs[idx], this->velYs[target_idx]);
    std::swap(this->velZs[idx], this->velZs[target_idx]);
    std::swap(this->accXs[idx], this->accXs[target_idx]);
    std::swap(this->accYs[idx], this->accYs[target_idx]);
    std::swap(this->accZs[idx], this->accZs[target_idx]);
    std::swap(this->masses[idx], this->masses[target_idx]);
    std::swap(this->radii[idx], this->radii[target_idx]);
    std::swap(this->codes[idx], this->codes[target_idx]);
    using std::swap;
    swap(this->deleted[idx], this->deleted[target_idx]);
}


#endif //GRAVITYSIM_CELESTIALBODY_H
