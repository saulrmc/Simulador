#pragma once
#ifndef SIMULADORGRAVITACIONAL_LINEARELEMENT_H
#define SIMULADORGRAVITACIONAL_LINEARELEMENT_H

#include <cstdint>

// Entrada liviana del árbol lineal: posición del cuerpo en el SoA ordenado.
// El código Morton vive en CelestialBodies::codes, no aquí.
class LinearElement {
public:
    LinearElement();
    explicit LinearElement(int bodyIndex);

    int get_body_index() const;
    void set_body_index(const int body_index);
    int& mutable_body_index();

private:
    int bodyIndex;
};

inline LinearElement::LinearElement() : bodyIndex(-1) {}

inline LinearElement::LinearElement(int bodyIndex) : bodyIndex(bodyIndex) {}

inline int LinearElement::get_body_index() const {
    return bodyIndex;
}

inline void LinearElement::set_body_index(const int body_index) {
    bodyIndex = body_index;
}

inline int& LinearElement::mutable_body_index() {
    return bodyIndex;
}

#endif
