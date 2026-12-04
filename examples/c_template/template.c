/**
 * Minimal C11 SDK Template for Micromouse Simulator.
 *
 * Demonstrates reading `MmSensorReading` at `sensor_hz` and returning
 * `mm_cmd_vector` / `mm_cmd_twist` actuation commands.
 * Replace `mm_step` with your own maze-mapping & path-planning algorithm!
 */

#include "micromouse_api.h"

uint32_t mm_abi_version(void) {
    return MM_ABI_VERSION;
}

const char* mm_algorithm_name(void) {
    return "C11 SDK Starter Template";
}

void mm_init(const MmConfig* config) {
    /* Initialize your maze state using config->maze_width, config->maze_height, etc. */
    (void)config;
}

MmCommand mm_step(const MmSensorReading* sensors) {
    if (sensors->goal_reached) {
        return mm_cmd_stop("Goal Reached!");
    }

    /* Simple non-solving demo: cruise straight when clear, turn toward more open side when blocked */
    if (!sensors->wall_front && sensors->front_m > 0.085f) {
        float steer_deg = 0.0f;
        if (sensors->wall_left && sensors->wall_right) {
            steer_deg = (sensors->left_m - sensors->right_m) * 70.0f;
            if (steer_deg > 18.0f) steer_deg = 18.0f;
            if (steer_deg < -18.0f) steer_deg = -18.0f;
        }
        return mm_cmd_vector(steer_deg, 0.70f, 4.5f, "C Template: Forward");
    }

    float turn_rate_dps = (sensors->left_m >= sensors->right_m) ? 210.0f : -210.0f;
    return mm_cmd_twist(0.0f, turn_rate_dps, 5.5f, "C Template: Turn");
}
