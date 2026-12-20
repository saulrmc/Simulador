//
// Created by Saúl on 17/01/2026.
//

#include "Simulation.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <random>
#include <string>
#include <string_view>
#include <vector>

#include "Commons/CelestialBodies.h"
#include "Physics/PhysicsUtils.h"
#include "Physics/spatial_structures/SpatialStructure.h"

Simulation::Simulation() {
}

Simulation::~Simulation() {
}

namespace {

struct BenchOptions {
    int bodies = 100000;
    int steps  = 100;
    int warmup = 5;
    uint64_t seed = 1000;
    int runId = 0;
    bool quiet = false;
    DistributionType distribution = DistributionType::Cusp;
    SpaceSizeMode spaceSizeMode = SpaceSizeMode::Accurate;
};

constexpr double SPACE_SMALL  = 1048576.0;       // 2^20
constexpr double SPACE_MEDIUM = 1073741824.0;    // 2^30
constexpr double SPACE_BIG    = 1099511627776.0; // 2^40

struct StepSample {
    double total  = 0.0;
    double create = 0.0;
    double insert = 0.0;
    double mass   = 0.0;
    double forces = 0.0;
    double kick   = 0.0;
    double drift  = 0.0;
    double coll   = 0.0;
    double del    = 0.0;
    double bbox   = 0.0;
    int    n      = 0;
};

double to_microseconds(std::chrono::steady_clock::duration d) {
    return std::chrono::duration<double, std::micro>(d).count();
}

void print_usage(const char* program) {
    std::cerr
        << "Uso: " << program << " [opciones]\n"
        << "  --bodies N      cantidad de cuerpos generados (default 100000)\n"
        << "  --steps S       pasos totales a ejecutar (default 100)\n"
        << "  --warmup W      pasos iniciales descartados de la medicion (default 5)\n"
        << "  --seed K        semilla del generador de cuerpos (default 1000)\n"
        << "  --run-id R      identificador de la corrida, solo para etiquetar (default 0)\n"
        << "  --distribution D  cusp | uniform | disk (default cusp)\n"
        << "  --spaceSize M   SMALL | MEDIUM | BIG | ACCURATE (default ACCURATE)\n"
        << "  --quiet         no imprime el resumen por stderr\n"
        << "  --help          muestra esta ayuda\n"
        << "\nEl valor de theta no se configura: lo decide la estructura segun N.\n";
}

[[noreturn]] void fail(const std::string& message) {
    std::cerr << "error: " << message << '\n';
    std::exit(2);
}

const char* distribution_name(DistributionType distribution) {
    switch (distribution) {
        case DistributionType::Cusp:    return "cusp";
        case DistributionType::Uniform: return "uniform";
        case DistributionType::Disk:    return "disk";
    }
    return "cusp";
}

DistributionType parse_distribution(std::string_view value) {
    if (value == "cusp")    return DistributionType::Cusp;
    if (value == "uniform") return DistributionType::Uniform;
    if (value == "disk")    return DistributionType::Disk;
    fail("--distribution debe ser cusp, uniform o disk");
}

SpaceSizeMode parse_space_size(std::string_view value) {
    if (value == "small" || value == "SMALL")       return SpaceSizeMode::Small;
    if (value == "medium" || value == "MEDIUM")     return SpaceSizeMode::Medium;
    if (value == "big" || value == "BIG")           return SpaceSizeMode::Big;
    if (value == "accurate" || value == "ACCURATE") return SpaceSizeMode::Accurate;
    fail("--spaceSize debe ser SMALL, MEDIUM, BIG o ACCURATE");
}

BenchOptions parse_args(int argc, char** argv) {
    BenchOptions opt;

    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        auto value = [&](const char* name) -> const char* {
            if (i + 1 >= argc) fail(std::string("falta el valor de ") + name);
            return argv[++i];
        };

        if (arg == "--bodies")        opt.bodies = std::atoi(value("--bodies"));
        else if (arg == "--steps")    opt.steps  = std::atoi(value("--steps"));
        else if (arg == "--warmup")   opt.warmup = std::atoi(value("--warmup"));
        else if (arg == "--seed")     opt.seed   = std::strtoull(value("--seed"), nullptr, 10);
        else if (arg == "--run-id")   opt.runId  = std::atoi(value("--run-id"));
        else if (arg == "--distribution") opt.distribution = parse_distribution(value("--distribution"));
        else if (arg == "--spaceSize") opt.spaceSizeMode = parse_space_size(value("--spaceSize"));
        else if (arg == "--quiet")    opt.quiet  = true;
        else if (arg == "--help" || arg == "-h") { print_usage(argv[0]); std::exit(0); }
        else fail(std::string("argumento desconocido: ") + std::string(arg));
    }

    if (opt.bodies <= 0) fail("--bodies debe ser mayor que 0");
    if (opt.steps <= 0)  fail("--steps debe ser mayor que 0");
    if (opt.warmup < 0 || opt.warmup >= opt.steps)
        fail("--warmup debe estar en [0, steps)");

    return opt;
}

struct PhaseMean {
    double total  = 0.0;
    double create = 0.0;
    double insert = 0.0;
    double mass   = 0.0;
    double forces = 0.0;
    double kick   = 0.0;
    double drift  = 0.0;
    double coll   = 0.0;
    double del    = 0.0;
    double bbox   = 0.0;
    double unaccounted = 0.0;
};

PhaseMean mean_of(const std::vector<StepSample>& samples) {
    PhaseMean mean;
    if (samples.empty()) return mean;

    for (const StepSample& s : samples) {
        mean.total  += s.total;
        mean.create += s.create;
        mean.insert += s.insert;
        mean.mass   += s.mass;
        mean.forces += s.forces;
        mean.kick   += s.kick;
        mean.drift  += s.drift;
        mean.coll   += s.coll;
        mean.del    += s.del;
        mean.bbox   += s.bbox;
    }

    const double inv = 1.0 / static_cast<double>(samples.size());
    mean.total  *= inv;
    mean.create *= inv;
    mean.insert *= inv;
    mean.mass   *= inv;
    mean.forces *= inv;
    mean.kick   *= inv;
    mean.drift  *= inv;
    mean.coll   *= inv;
    mean.del    *= inv;
    mean.bbox   *= inv;

    mean.unaccounted = mean.total - (mean.create + mean.insert + mean.mass
                                   + mean.forces + mean.kick + mean.drift
                                   + mean.coll + mean.del + mean.bbox);
    return mean;
}

void print_summary(const std::string& structure, const BenchOptions& opt,
                         const PhaseMean& mean, int nInitial, int nFinal,
                         double thetaInitial, double thetaFinal, size_t measured) {
    std::cerr << std::fixed << std::setprecision(3);
    std::cerr
        << "\n======== " << structure << " ========\n"
        << "cuerpos:        " << nInitial << " -> " << nFinal
        << "   (eliminados: " << (nInitial - nFinal) << ")\n"
        << "theta:          " << thetaInitial;
    if (thetaFinal != thetaInitial) std::cerr << " -> " << thetaFinal << "  (CAMBIO!)";
    std::cerr << "\n"
        << "CAPACITY:       " << CAPACITY << "\n"
        << "pasos medidos:  " << measured << "  (warm-up descartado: " << opt.warmup << ")\n\n"
        << std::left << std::setw(16) << "fase" << std::right << std::setw(14) << "media (us)" << '\n'
        << std::string(30, '-') << '\n';

    auto row = [](const char* name, double value) {
        std::cerr << std::left << std::setw(16) << name
                  << std::right << std::setw(14) << value << '\n';
    };

    row("total",        mean.total);
    row("  delete",     mean.del);
    row("  bbox",       mean.bbox);
    row("  create",     mean.create);
    row("  insert",     mean.insert);
    row("  mass",       mean.mass);
    row("  forces",     mean.forces);
    row("  kick",       mean.kick);
    row("  drift",      mean.drift);
    row("  collisions", mean.coll);
    row("  unaccounted", mean.unaccounted);
    std::cerr << std::string(30, '-') << '\n';
}

// ---------------------------------------------------------------------------
// Generacion de las distribuciones de prueba.
//
// La masa y el radio usan un flujo de RNG distinto al de posiciones. Asi, para
// una misma seed, las masas son identicas en cusp/uniform/disk y la unica
// diferencia entre escenarios es la distribucion espacial.
// ---------------------------------------------------------------------------

constexpr double SOLAR_MASS    = 333000.0;   // masa solar en masas terrestres
constexpr double CENTER_MASS   = SOLAR_MASS; // 1 masa solar
constexpr double CENTER_RADIUS = 1.80983;    // radio solar en unidades del simulador
constexpr double RADIUS_MIN    = 5.0;

constexpr double MASS_MIN = 0.0123;          // masa lunar
constexpr double MASS_MAX = 1.1 * SOLAR_MASS; // algo por encima de 1 masa solar
constexpr double MASS_ALPHA = 2.35;

constexpr double DENSITY_CODE_PER_GCM3 = 9509.0;

Vec3 cross_product(const Vec3& a, const Vec3& b) {
    return Vec3(
        a.get_y() * b.get_z() - a.get_z() * b.get_y(),
        a.get_z() * b.get_x() - a.get_x() * b.get_z(),
        a.get_x() * b.get_y() - a.get_y() * b.get_x());
}

// Muestreo por inversa de una Pareto truncada en [MASS_MIN, MASS_MAX].
double sample_pareto_mass(std::mt19937_64& rng) {
    std::uniform_real_distribution<double> uniform(0.0, 1.0);
    const double a = std::pow(MASS_MIN, 1.0 - MASS_ALPHA);
    const double b = std::pow(MASS_MAX, 1.0 - MASS_ALPHA);
    return std::pow(a + uniform(rng) * (b - a), 1.0 / (1.0 - MASS_ALPHA));
}

// Densidad por tramos: rocoso, gigante gaseoso/enana marron y estelar.
// El radio se deriva de la masa para que no aparezcan densidades absurdas.
double sample_radius_from_mass(double mass, std::mt19937_64& rng) {
    std::uniform_real_distribution<double> uniform(0.0, 1.0);

    double density_gcm3 = 0.0;
    if (mass <= 1.0) {
        density_gcm3 = 3.0 + 3.0 * uniform(rng);          // 3 .. 6
    } else if (mass <= 300.0) {
        density_gcm3 = 0.3 + 1.2 * uniform(rng);          // 0.3 .. 1.5
    } else {
        density_gcm3 = 0.5 + 4.5 * uniform(rng);          // 0.5 .. 5.0
    }

    const double density_code = density_gcm3 * DENSITY_CODE_PER_GCM3;
    return std::cbrt(3.0 * mass / (4.0 * std::numbers::pi * density_code));
}

Vec3 sample_unit_direction(std::mt19937_64& rng) {
    std::uniform_real_distribution<double> uniform(0.0, 1.0);
    const double z   = 2.0 * uniform(rng) - 1.0;
    const double phi = 2.0 * std::numbers::pi * uniform(rng);
    const double s   = std::sqrt(std::max(0.0, 1.0 - z * z));
    return Vec3(s * std::cos(phi), s * std::sin(phi), z);
}

// Velocidad circular en un plano orbital aleatorio que contiene al origen.
Vec3 spherical_circular_velocity(const Vec3& position, std::mt19937_64& rng) {
    const double r = position.magnitude();
    if (r < 1e-12) return Vec3(0.0, 0.0, 0.0);

    const Vec3 radial = position / r;
    const Vec3 reference = (std::abs(radial.get_z()) < 0.9)
        ? Vec3(0.0, 0.0, 1.0)
        : Vec3(1.0, 0.0, 0.0);

    Vec3 tangent1 = cross_product(reference, radial);
    if (tangent1.magnitude() < 1e-12)
        tangent1 = cross_product(Vec3(1.0, 0.0, 0.0), radial);
    tangent1 = tangent1.normalize();

    const Vec3 tangent2 = cross_product(radial, tangent1).normalize();

    std::uniform_real_distribution<double> uniform(0.0, 1.0);
    const double phase = 2.0 * std::numbers::pi * uniform(rng);
    const double speed = std::sqrt(units::G * CENTER_MASS / r);

    return (tangent1 * std::cos(phase) + tangent2 * std::sin(phase)) * speed;
}

void create_center(CelestialBodies& bodies) {
    create_body(bodies, "Center", Vec3(0.0, 0.0, 0.0),
                Vec3(0.0, 0.0, 0.0), 10*CENTER_MASS, 1.5*CENTER_RADIUS);
}

// Cascara esferica: densidad ~ 1/r^2, r uniforme en [RADIUS_MIN, radiusMax].
void create_cusp(CelestialBodies& bodies, int N, uint64_t seed, double radiusMax) {
    std::mt19937_64 rng_mass(seed ^ 0x9E3779B97F4A7C15ULL);
    std::mt19937_64 rng_pos (seed ^ 0xD1B54A32D192ED03ULL);
    std::uniform_real_distribution<double> uniform(0.0, 1.0);

    create_center(bodies);

    for (int i = 0; i < N; ++i) {
        const double mass   = sample_pareto_mass(rng_mass);
        const double radius = sample_radius_from_mass(mass, rng_mass);

        const double r = RADIUS_MIN + (radiusMax - RADIUS_MIN) * uniform(rng_pos);
        const Vec3 position = sample_unit_direction(rng_pos) * r;
        const Vec3 velocity = spherical_circular_velocity(position, rng_pos);

        create_body(bodies, "Body_" + std::to_string(i),
                    position, velocity, mass, radius);
    }
}

// Esfera uniforme en volumen: densidad constante.
void create_uniform(CelestialBodies& bodies, int N, uint64_t seed, double radiusMax) {
    std::mt19937_64 rng_mass(seed ^ 0x9E3779B97F4A7C15ULL);
    std::mt19937_64 rng_pos (seed ^ 0xD1B54A32D192ED03ULL);
    std::uniform_real_distribution<double> uniform(0.0, 1.0);

    create_center(bodies);

    const double r3_min = RADIUS_MIN * RADIUS_MIN * RADIUS_MIN;
    const double r3_max = radiusMax * radiusMax * radiusMax;

    for (int i = 0; i < N; ++i) {
        const double mass   = sample_pareto_mass(rng_mass);
        const double radius = sample_radius_from_mass(mass, rng_mass);

        const double r = std::cbrt(r3_min + uniform(rng_pos) * (r3_max - r3_min));
        const Vec3 position = sample_unit_direction(rng_pos) * r;
        const Vec3 velocity = spherical_circular_velocity(position, rng_pos);

        create_body(bodies, "Body_" + std::to_string(i),
                    position, velocity, mass, radius);
    }
}

// Disco delgado con perfil radial tipo Mestel (Sigma ~ 1/r) y dos brazos
// espirales suaves. La velocidad es circular en el plano xy.
void create_disk(CelestialBodies& bodies, int N, uint64_t seed, double radiusMax) {
    std::mt19937_64 rng_mass(seed ^ 0x9E3779B97F4A7C15ULL);
    std::mt19937_64 rng_pos (seed ^ 0xD1B54A32D192ED03ULL);
    std::uniform_real_distribution<double> uniform(0.0, 1.0);

    create_center(bodies);

    for (int i = 0; i < N; ++i) {
        const double mass   = sample_pareto_mass(rng_mass);
        const double radius = sample_radius_from_mass(mass, rng_mass);

        const double r = RADIUS_MIN + (radiusMax - RADIUS_MIN) * uniform(rng_pos);

        // Brazos espirales: pequena modulacion sobre un azimut uniforme.
        const double phi = 2.0 * std::numbers::pi * uniform(rng_pos)
                         + 0.35 * std::sin(2.0 * std::log(r / RADIUS_MIN));

        std::normal_distribution<double> height(0.0, 0.02 * r);
        const double z = height(rng_pos);
        const double s = std::sqrt(units::G * CENTER_MASS / r);

        const Vec3 position(r * std::cos(phi), r * std::sin(phi), z);
        const Vec3 velocity(-s * std::sin(phi), s * std::cos(phi), 0.0);

        create_body(bodies, "Body_" + std::to_string(i),
                    position, velocity, mass, radius);
    }
}

} // namespace

double space_size_for_mode(SpaceSizeMode mode) {
    switch (mode) {
        case SpaceSizeMode::Small:    return SPACE_SMALL;
        case SpaceSizeMode::Medium:   return SPACE_MEDIUM;
        case SpaceSizeMode::Big:      return SPACE_BIG;
        case SpaceSizeMode::Accurate: return 0.0;
    }
    return 0.0;
}

int Simulation::run_simulation(int argc, char** argv) {
    const BenchOptions opt = parse_args(argc, argv);

    // La region de creacion se acota a una magnitud de potencia de 2 menor
    // que el espacio (extensión de creacion = espacio/2, radio max = espacio/4).
    // En modo ACCURATE se conserva el radio de creacion usado previamente y el
    // espacio se calcula por bounding box.
    constexpr double ACCURATE_CREATION_RADIUS = 1024.0;
    const double creationBound = (opt.spaceSizeMode == SpaceSizeMode::Accurate)
        ? ACCURATE_CREATION_RADIUS
        : space_size_for_mode(opt.spaceSizeMode) / 4.0;

    // Generacion de cuerpos: fuera de toda medicion.
    create_many_bodies(bodies, opt.bodies, opt.seed, opt.distribution, creationBound);

    const int nInitial = static_cast<int>(bodies.size());
    if (nInitial <= 0) fail("no se generaron cuerpos");

    if (opt.spaceSizeMode != SpaceSizeMode::Accurate) {
        calcManager.set_fixed_space(space_size_for_mode(opt.spaceSizeMode), Vec3(0.0, 0.0, 0.0));
    }

    // Orden Morton inicial del SoA: fuera de la medición y antes de construir
    // el árbol/calcular las primeras aceleraciones.
    calcManager.prepare_initial_layout(bodies);

    // Estado inicial consistente: arbol construido y fuerzas calculadas.
    calcManager.update_tree_n_forces(bodies);
    const double thetaInitial = calcManager.get_theta();

    const int measured = opt.steps - opt.warmup;
    std::vector<StepSample> samples;
    samples.reserve(static_cast<size_t>(measured));

    for (int step = 0; step < opt.steps; ++step) {
        const auto t0 = std::chrono::steady_clock::now();
        calcManager.step(bodies);
        const auto t1 = std::chrono::steady_clock::now();

        if (step < opt.warmup) continue;   // arranque en frio: no se mide

        StepSample s;
        s.total  = to_microseconds(t1 - t0);
        s.create = calcManager.crtSpcTime;
        s.insert = calcManager.insTime;
        s.mass   = calcManager.uptMassTime;
        s.forces = calcManager.calcForcTime;
        s.kick   = calcManager.kickTime;
        s.drift  = calcManager.driftTime;
        s.coll   = calcManager.collTime;
        s.del    = calcManager.delTime;
        s.bbox   = calcManager.bboxTime;
        s.n      = static_cast<int>(bodies.size());
        samples.push_back(s);
    }

    const int nFinal = static_cast<int>(bodies.size());
    const int deleted = nInitial - nFinal;
    const double thetaFinal = calcManager.get_theta();
    const std::string& structure = calcManager.get_structure_name();
    const PhaseMean mean = mean_of(samples);

    // Toda la salida de maquina va por stdout, y se emite despues del bucle
    // de medicion para no introducir E/S en la ventana cronometrada.
    std::cout << std::fixed << std::setprecision(4);

    std::cout << "META," << opt.runId << ',' << structure << ','
              << nInitial << ',' << opt.steps << ',' << opt.warmup << ','
              << opt.seed << ',' << thetaFinal << ',' << CAPACITY << ','
              << nFinal << ',' << deleted << ','
              << distribution_name(opt.distribution) << '\n';

    for (size_t k = 0; k < samples.size(); ++k) {
        const StepSample& s = samples[k];
        const double unaccounted = s.total
            - (s.create + s.insert + s.mass + s.forces
               + s.kick + s.drift + s.coll + s.del + s.bbox);

        std::cout << "STEP," << opt.runId << ',' << structure << ','
                  << (static_cast<int>(k) + opt.warmup) << ','
                  << s.total << ',' << s.create << ',' << s.insert << ','
                  << s.mass << ',' << s.forces << ',' << s.kick << ','
                  << s.drift << ',' << s.coll << ',' << s.del << ','
                  << s.bbox << ',' << unaccounted << ',' << s.n << '\n';
    }

    std::cout << "MEAN," << opt.runId << ',' << structure << ','
              << mean.total << ',' << mean.create << ',' << mean.insert << ','
              << mean.mass << ',' << mean.forces << ',' << mean.kick << ','
              << mean.drift << ',' << mean.coll << ',' << mean.del << ','
              << mean.bbox << ',' << mean.unaccounted << '\n';

    if (!opt.quiet)
        print_summary(structure, opt, mean, nInitial, nFinal,
                            thetaInitial, thetaFinal, samples.size());

    return 0;
}

void create_many_bodies(CelestialBodies& bodies, int N, uint64_t seed,
                        DistributionType distribution, double creationBound) {
    // Las distribuciones crean el cuerpo central mas N cuerpos. Reservar una
    // sola vez evita realocar los 13 arreglos SoA durante la generacion.
    bodies.reserve(static_cast<size_t>(bodies.size()) + static_cast<size_t>(N) + 1);

    switch (distribution) {
        case DistributionType::Cusp:
            create_cusp(bodies, N, seed, creationBound);
            break;
        case DistributionType::Uniform:
            create_uniform(bodies, N, seed, creationBound);
            break;
        case DistributionType::Disk:
            create_disk(bodies, N, seed, creationBound);
            break;
    }
}

#if 0
// ============================================================================
// Escenarios manuales que se usaban antes del harness. Se dejan aqui para no
// perderlos; descomentar el bloque entero (o copiar el caso que interese) si
// hace falta volver a probar algo a mano.
//
// create_body(bodies, "M1", Vec3(-0.034/2 + 0.0123, 0, 0), Vec3(0, 0, 0), 1, 0.0165);
// create_body(bodies, "M2", Vec3(0, 0.0165*2, 0), Vec3(0, 0, 0), 0.0123, 0.00452);
//
// create_body(bodies, "M1", Vec3(-0.034/2, 0, 0), Vec3(0, 0, 0), 1, 0.0165);
// create_body(bodies, "M2", Vec3(0, 0.02, 0), Vec3(-3.5, 0, 0), 0.0123 + 0.3, 0.00452);
//
// CelestialBody sun("Sun", Vec3(0, 0, 0), Vec3(0, -2.01e-5, 0), 333030, 1.80983);
// CelestialBody earth("Earth", Vec3(389.1724, 0, 0), Vec3(0, 6.69802, 0), 1, 0.0165);
//
// double v_circular  = sqrt(units::G * (1.0 + 0.0123) / 1.0);
// double v_circular2 = sqrt(units::G * (333030) / 389.1724);
//
// Verificacion de energia mecanica (K + U) y momento:
//
// double g_energy = 0;
// for (size_t i = 0; i < bodies.size(); i++) {
//     for (size_t j = i + 1; j < bodies.size(); j++) {
//         Vec3 r = bodies.get_position(j) - bodies.get_position(i);
//         double dist = r.magnitude();
//         if (dist > 1e-10)
//             g_energy += -units::G * bodies.get_mass(i) * bodies.get_mass(j) / dist;
//     }
// }
// double k_energy = 0;
// for (size_t i = 0; i < bodies.size(); i++)
//     k_energy += 0.5 * bodies.get_mass(i)
//               * bodies.get_velocity(i).magnitude() * bodies.get_velocity(i).magnitude();
// std::cout << "Mechanical energy (K + U) = " << k_energy + g_energy << std::endl;
// ============================================================================
#endif
