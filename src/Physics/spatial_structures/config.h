#pragma once
#ifndef GRAVITYSIM_SPATIAL_STRUCTURE_CONFIG_H
#define GRAVITYSIM_SPATIAL_STRUCTURE_CONFIG_H

// Estructura espacial activa al compilar.
// 0 = Octree con punteros, 1 = LinearOctree.
//
// Se puede sobrescribir desde CMake sin editar este archivo:
//   cmake -DUSE_LINEAR_OCTREE=ON ...
#ifndef USE_LINEAR_OCTREE
#define USE_LINEAR_OCTREE 0
#endif


#endif //GRAVITYSIM_SPATIAL_STRUCTURE_CONFIG_H
