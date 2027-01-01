#pragma once
#include <immintrin.h>

inline double hsum_double_avx(__m256d v) {
    // Teniendo v : [v0, v1, v2, v3]
    // Extrae los 128 bits altos [v2, v3] y los suma con los bajos [v0, v1]
    // Resultado: [v0 + v2, v1 + v3]
    __m128d vlow  = _mm256_castpd256_pd128(v);
    __m128d vhigh = _mm256_extractf128_pd(v, 1);
    vlow = _mm_add_pd(vlow, vhigh);

    // Permuta el elemento alto con el bajo: [v1 + v3, v0 + v2]
    __m128d high64 = _mm_unpackhi_pd(vlow, vlow);

    // Suma escalar de los primeros elementos y extrae el resultado como double
    return _mm_cvtsd_f64(_mm_add_sd(vlow, high64));
}

inline double hmin_double_avx(__m256d v) {
    // Teniendo v : [v0, v1, v2, v3]
    // Extrae los 128 bits altos [v2, v3] y calcula el mínimo con los bajos [v0, v1]
    __m128d vlow  = _mm256_castpd256_pd128(v);
    __m128d vhigh = _mm256_extractf128_pd(v, 1);
    vlow = _mm_min_pd(vlow, vhigh);

    // Permuta el elemento alto con el bajo
    __m128d high64 = _mm_unpackhi_pd(vlow, vlow);

    // Mínimo escalar de los elementos restantes y extrae el resultado como double
    return _mm_cvtsd_f64(_mm_min_sd(vlow, high64));
}

inline double hmax_double_avx(__m256d v) {
    // Teniendo v : [v0, v1, v2, v3]
    // Extrae los 128 bits altos [v2, v3] y calcula el máximo con los bajos [v0, v1]
    __m128d vlow  = _mm256_castpd256_pd128(v);
    __m128d vhigh = _mm256_extractf128_pd(v, 1);
    vlow = _mm_max_pd(vlow, vhigh);

    // Permuta el elemento alto con el bajo
    __m128d high64 = _mm_unpackhi_pd(vlow, vlow);

    // Máximo escalar de los elementos restantes y extrae el resultado como double
    return _mm_cvtsd_f64(_mm_max_sd(vlow, high64));
}
