/**
 * Minimal C++20 SDK Template for Micromouse Simulator.
 *
 * Demonstrates subclassing `mm::Solver` and exporting via `MM_EXPORT_CPP_SOLVER`.
 * Replace `step()` with your own mapping, flood-fill, or slalom cornering solver!
 */

#include "micromouse_cpp.hpp"
#include <algorithm>

class StarterCppTemplate final : public mm::Solver {
public:
    const char* name() const override {
        return "C++20 SDK Starter Template";
    }

    void init(const MmConfig& config) override {
        /* Inspect maze size, cell pitch, and robot grip from `config` */
        (void)config;
    }

    MmCommand step(const MmSensorReading& sensors) override {
        if (sensors.goal_reached) {
            return mm_cmd_stop("Goal Reached!");
        }

        if (!sensors.wall_front && sensors.front_m > 0.085f) {
            float steer_deg = 0.0f;
            if (sensors.wall_left && sensors.wall_right) {
                steer_deg = std::clamp((sensors.left_m - sensors.right_m) * 70.0f, -18.0f, 18.0f);
            }
            return mm_cmd_vector(steer_deg, 0.75f, 4.8f, "C++ Template: Forward");
        }

        float turn_rate_dps = (sensors.left_m >= sensors.right_m) ? 210.0f : -210.0f;
        return mm_cmd_twist(0.0f, turn_rate_dps, 5.5f, "C++ Template: Turn");
    }
};

MM_EXPORT_CPP_SOLVER(StarterCppTemplate)
