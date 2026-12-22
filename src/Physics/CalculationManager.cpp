//
// Created by Saúl on 21/12/2025.
//

#include "CalculationManager.h"

#include <chrono>
#include <iostream>

#include "space_filling_curves/Morton.h"

CalculationManager::CalculationManager() {
    root = new SpatialOctree();
    numStep=0;
    insTime = calcForcTime = kickTime = driftTime = collTime = 0.0;
    uptMassTime = crtSpcTime = delTime = bboxTime = 0.0;
}

CalculationManager::~CalculationManager() {
    delete root;
}

void CalculationManager::create_structure() {
    if (!root) root = new SpatialOctree();
    root->create_space();
}

void CalculationManager::reinsert_bodies(CelestialBodies &bodies) {
    if (!root) {
        root_space(bodies);
        root->create_space();
    }
    root->insert(bodies);
}


void CalculationManager::update_tree(CelestialBodies &bodies) {
    using clock = std::chrono::steady_clock;

    // Destruccion del arbol del paso anterior. En el octree de punteros es un
    // recorrido recursivo con un free() por nodo, asi que se mide aparte.
    auto phaseStart = clock::now();
    if (root) {
        delete root;
        root = nullptr;
    }
    delTime = std::chrono::duration<double, std::micro>(clock::now() - phaseStart).count();

    // Recalculo de la caja contenedora (O(N) por paso).
    phaseStart = clock::now();
    root_space(bodies);
    bboxTime = std::chrono::duration<double, std::micro>(clock::now() - phaseStart).count();

    // Orden físico del SoA por Morton para que las estructuras trabajen sobre
    // rangos contiguos.
    reorder_bodies(bodies);

    std::chrono::duration<double, std::micro> total_time_0(0);
    auto start = std::chrono::steady_clock::now();
    create_structure();
    auto end = std::chrono::steady_clock::now();
    total_time_0 = end - start;
    crtSpcTime = total_time_0.count();

    std::chrono::duration<double, std::micro> total_time(0);
    start = std::chrono::steady_clock::now();
    reinsert_bodies(bodies);
    end = std::chrono::steady_clock::now();
    total_time = end - start;
    insTime = total_time.count();
    // std::cout << std::endl << root->get_name() << std::endl
    //                          << " Tiempo de reinsercion de cuerpos en microsegundos : "
    //                          << total_time.count() << std::endl;
    std::chrono::duration<double, std::micro> total_time4(0);
    start = std::chrono::steady_clock::now();
    root->refresh_nodes(bodies);
    end = std::chrono::steady_clock::now();
    total_time4 = end - start;
    uptMassTime = total_time4.count();

    root->refresh_theta_value();
}

void CalculationManager::update_tree_n_forces(CelestialBodies &bodies) {
    update_tree(bodies);
    const auto start = std::chrono::steady_clock::now();
    root->calc_forces(bodies);
    const auto end = std::chrono::steady_clock::now();
    calcForcTime = std::chrono::duration<double, std::micro>(end - start).count();
}


void CalculationManager::step(CelestialBodies &bodies) {
    leapfrog_integration_kdk(bodies);
    numStep++;
}

void CalculationManager::preserve_root_and_update_forces(CelestialBodies &bodies) {
    root->refresh_theta_value();
    root->refresh_nodes(bodies);
    root->calc_forces(bodies);//fuerzas actualizadas
}

// void CalculationManager::leapfrog_integration_kdk(CelestialBodies &bodies) {
//     //este codigo debe implementar una inicializacion de las fuerzas antes de ser llamado
//     //porque asume que todos los cuerpos ya tienen las fuerzas inicializadas/actualizadas
//     //este código debería ir antes del while principal del programa:
//     //update_forces(bodies);
//     std::chrono::duration<double, std::micro> total_time(0);
//     auto start = std::chrono::steady_clock::now();
//     leapfrog_integration_kick(bodies); //avanza de t a t + dt/2 pero solo las velocidades
//     auto end = std::chrono::steady_clock::now();
//     total_time = end - start;
//     kickTime = total_time.count();
//
//     std::chrono::duration<double, std::micro> total_time2(0);
//     start = std::chrono::steady_clock::now();
//     leapfrog_integration_drift(bodies); //avanza de t a t + dt y se actualiza el resto de atributos
//     //como las posiciones se actualizaron entonces el octree se debe actualizar
//     //porque solo representa un instante t de tiempo
//     end = std::chrono::steady_clock::now();
//     total_time2 = end - start;
//     driftTime = total_time2.count();
//     //acá se deberían resolver las colisiones pero ojo que las velocidades actualizadas van a ser de dt/2
//
//     std::chrono::duration<double, std::micro> total_time3(0);
//     start = std::chrono::steady_clock::now();
//     int deleted = collisions(root, bodies);
//     end = std::chrono::steady_clock::now();
//     total_time3 = end - start;
//     collTime = total_time3.count();
//
//     //  TODO: Realmente vale la pena reconstruir el árbol siempre?
//     // if (numStep % 5 == 0 || deleted > 0) update_forces(bodies);
//     // else preserve_root_and_update_forces(bodies);
//     update_forces(bodies);
//
//     //update_forces(bodies);
//     leapfrog_integration_kick(bodies);
// }

void CalculationManager::leapfrog_integration_kdk(CelestialBodies &bodies) {
    // Este paso asume aceleraciones inicializadas/actualizadas para todos los cuerpos.
    using clock = std::chrono::steady_clock;

    auto start = clock::now();
    leapfrog_integration_kick(bodies); // avanza velocidades de t a t + dt/2
    auto end = clock::now();
    kickTime = std::chrono::duration<double, std::micro>(end - start).count();

    start = clock::now();
    leapfrog_integration_drift(bodies); // avanza posiciones de t a t + dt
    end = clock::now();
    driftTime = std::chrono::duration<double, std::micro>(end - start).count();

    update_tree(bodies);

    // Las velocidades estan en t + dt/2 al resolver colisiones.
    start = clock::now();
    int deleted = collisions(root, bodies);
    end = clock::now();
    collTime = std::chrono::duration<double, std::micro>(end - start).count();

    if (!deleted) {
        root->refresh_theta_value();
        start = clock::now();
        root->calc_forces(bodies);
        end = clock::now();
        calcForcTime = std::chrono::duration<double, std::micro>(end - start).count();
    }
    else {
        // update_tree_n_forces reconstruye el arbol y mide calcForcTime.
        update_tree_n_forces(bodies);
    }

    start = clock::now();
    leapfrog_integration_kick(bodies); // cierra velocidades a t + dt
    end = clock::now();
    kickTime += std::chrono::duration<double, std::micro>(end - start).count();
}

void CalculationManager::set_fixed_space(double size, const Vec3 &center) {
    fixedSpace = true;
    fixedSpaceSize = size;
    fixedSpaceCenter = center;
    if (!root) root = new SpatialOctree();
    root->set_size(fixedSpaceSize);
    root->set_center(fixedSpaceCenter);
}

void CalculationManager::reorder_bodies(CelestialBodies &bodies) {
    // Reordena físicamente el SoA por código Morton para que los rangos de
    // cada estructura sean contiguos en memoria.
    if (!root || bodies.size() == 0) return;
    morton::sort_bodies_by_morton(bodies, root->get_size(), root->get_center());
}

void CalculationManager::prepare_initial_layout(CelestialBodies &bodies) {
    // Establece la geometría del espacio y ordena el SoA una sola vez, antes
    // de cualquier medición.
    root_space(bodies);
    reorder_bodies(bodies);
}

void CalculationManager::root_space(CelestialBodies  &bodies) {
    if (!root) root = new SpatialOctree();
    if (fixedSpace) {
        root->set_size(fixedSpaceSize);
        root->set_center(fixedSpaceCenter);
        return;
    }
    //el index 0 y 1 para xMin y xMax
    //el index 2 y 3 para yMin & yMax
    //el index 4 y 5 para zMin y zMax
    if (bodies.size() == 0) return;
    double frontierValues[6] {
        bodies.get_posX(0), bodies.get_posX(0),
        bodies.get_posY(0), bodies.get_posY(0),
        bodies.get_posZ(0), bodies.get_posZ(0)
    };
    for (int i = 0; i < bodies.size(); i++) {
        if (bodies.get_posX(i) < frontierValues[0])
            frontierValues[0] = bodies.get_posX(i);
        else if (bodies.get_posX(i) > frontierValues[1])
            frontierValues[1] = bodies.get_posX(i);

        if (bodies.get_posY(i) < frontierValues[2])
            frontierValues[2] = bodies.get_posY(i);
        else if (bodies.get_posY(i) > frontierValues[3])
            frontierValues[3] = bodies.get_posY(i);

        if (bodies.get_posZ(i) < frontierValues[4])
            frontierValues[4] = bodies.get_posZ(i);
        else if (bodies.get_posZ(i) > frontierValues[5])
            frontierValues[5] = bodies.get_posZ(i);
    }
    double exactSize = std::max(std::max(frontierValues[1] - frontierValues[0],
        frontierValues[3] - frontierValues[2]),
            frontierValues[5] - frontierValues[4]);
    double nearestPow2 = log2(exactSize);
    int minPow2 = static_cast<int>(nearestPow2);
    int maxPow2 = minPow2 + 1;

    root->set_size(pow(2, maxPow2));
    // std::cout << "tamanio espacial exacto " << exactSize << std::endl;
    // std::cout << "tamanio espacial escalado "  << root->get_size()<<std::endl;
    root->set_center(
        Vec3(
        (frontierValues[0] + frontierValues[1])/2,
        (frontierValues[2] + frontierValues[3])/2,
        (frontierValues[4] + frontierValues[5])/2
        )
        );
}
