#ifndef MICROMOUSE_CPP_HPP
#define MICROMOUSE_CPP_HPP

#include "micromouse_api.h"
#include <memory>

namespace mm {

/**
 * Object-oriented C++20 base class for Micromouse maze-solving algorithms.
 */
class Solver {
public:
    virtual ~Solver() = default;
    virtual const char* name() const { return "Custom C++ Solver"; }
    virtual void init(const MmConfig& config) = 0;
    virtual MmCommand step(const MmSensorReading& sensors) = 0;
};

} // namespace mm

/**
 * Exports a `mm::Solver` subclass across the standard C ABI.
 */
#define MM_EXPORT_CPP_SOLVER(SolverType)                                      \
    static std::unique_ptr<SolverType> g_mm_cpp_solver_instance;              \
    extern "C" uint32_t mm_abi_version(void) { return MM_ABI_VERSION; }       \
    extern "C" const char* mm_algorithm_name(void) {                          \
        if (!g_mm_cpp_solver_instance) {                                      \
            g_mm_cpp_solver_instance = std::make_unique<SolverType>();        \
        }                                                                     \
        return g_mm_cpp_solver_instance->name();                              \
    }                                                                         \
    extern "C" void mm_init(const MmConfig* config) {                         \
        g_mm_cpp_solver_instance = std::make_unique<SolverType>();            \
        if (config) {                                                         \
            g_mm_cpp_solver_instance->init(*config);                          \
        }                                                                     \
    }                                                                         \
    extern "C" MmCommand mm_step(const MmSensorReading* sensors) {            \
        if (!g_mm_cpp_solver_instance || !sensors) {                          \
            return mm_cmd_stop("Uninitialized");                              \
        }                                                                     \
        return g_mm_cpp_solver_instance->step(*sensors);                      \
    }

#endif /* MICROMOUSE_CPP_HPP */
