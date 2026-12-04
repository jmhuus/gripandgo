#ifndef MICROMOUSE_API_H
#define MICROMOUSE_API_H

#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MM_ABI_VERSION 1u

/**
 * Control modes supported by the simulator's vehicle dynamics controller.
 */
typedef enum MmDriveMode {
    /**
     * Steering-vector command: accelerate at `steer_angle_deg` relative to the
     * robot's current heading toward `target_speed_mps` with `max_accel_mps2`.
     */
    MM_DRIVE_VECTOR = 0,

    /**
     * Chassis twist command: drive at `target_speed_mps` forward velocity and
     * `angular_vel_dps` yaw rate (degrees/sec, +CCW/left, -CW/right).
     */
    MM_DRIVE_TWIST = 1,

    /**
     * Differential wheel velocity command: independent left & right wheel
     * linear speeds in m/s.
     */
    MM_DRIVE_WHEELS = 2,

    /**
     * Brake to a stop and mark the algorithm's run complete.
     */
    MM_DRIVE_STOP_SOLVED = 3
} MmDriveMode;

/**
 * Static maze geometry & physical robot configuration passed to `mm_init`.
 * Note: Wall positions are intentionally NOT exposed here — algorithms must
 * discover walls dynamically through `MmSensorReading` at `sensor_hz`.
 */
typedef struct MmConfig {
    uint32_t maze_width;
    uint32_t maze_height;
    float cell_size_m;
    float wall_thickness_m;
    float sensor_hz;

    float mouse_length_m;
    float mouse_width_m;
    float wheel_track_m;
    float wheelbase_m;
    float mass_kg;
    float mu_static;
    float mu_kinetic;

    uint32_t start_col;
    uint32_t start_row;
    uint32_t num_goals;
    uint32_t goal_cols[4];
    uint32_t goal_rows[4];
} MmConfig;

/**
 * Sensor packet delivered to `mm_step` at the configured polling rate (e.g. 50 Hz).
 * Coordinate convention:
 *   Origin (0, 0) is the south-west corner of cell (0, 0).
 *   +X = East (col+), +Y = North (row+).
 *   Yaw 0 rad = East (+X), +PI/2 rad = North (+Y), +CCW.
 */
typedef struct MmSensorReading {
    uint64_t tick;
    float time_s;
    float dt_s;

    /* 5 ToF / IR rangefinders in meters (from chassis sensor mount to wall) */
    float front_m;        /*   0 deg (straight ahead) */
    float front_left_m;   /* +45 deg (diagonal left)  */
    float front_right_m;  /* -45 deg (diagonal right) */
    float left_m;         /* +90 deg (perpendicular left)  */
    float right_m;        /* -90 deg (perpendicular right) */

    /* Convenience boolean wall detections for the current cell lookahead */
    uint8_t wall_front;
    uint8_t wall_left;
    uint8_t wall_right;
    uint8_t wall_front_left;
    uint8_t wall_front_right;
    uint8_t is_slipping;
    uint8_t wall_contact;
    uint8_t goal_reached;

    /* IMU + Wheel Encoders + Odometry */
    float gyro_yaw_rad;
    float gyro_yaw_rate_rps;
    float accel_long_mps2;
    float accel_lat_mps2;
    float forward_speed_mps;
    float lateral_speed_mps;
    float encoder_left_dist_m;
    float encoder_right_dist_m;

    float pose_x_m;
    float pose_y_m;
    uint32_t current_col;
    uint32_t current_row;
} MmSensorReading;

/**
 * Actuation command returned by `mm_step` on every sensor tick.
 */
typedef struct MmCommand {
    uint32_t mode;           /* MmDriveMode */
    float steer_angle_deg;   /* Used by MM_DRIVE_VECTOR (+left, -right) */
    float target_speed_mps;  /* Used by MM_DRIVE_VECTOR & MM_DRIVE_TWIST */
    float angular_vel_dps;   /* Used by MM_DRIVE_TWIST (+CCW/left, -CW/right) */
    float left_speed_mps;    /* Used by MM_DRIVE_WHEELS */
    float right_speed_mps;   /* Used by MM_DRIVE_WHEELS */
    float max_accel_mps2;    /* Longitudinal acceleration limit (m/s^2) */
    char status_text[64];    /* Optional live telemetry label shown in GUI/CLI */
} MmCommand;

/* ---------------- Helper Constructors for C / C++ Solvers ---------------- */

static inline void mm_set_status(MmCommand* cmd, const char* msg) {
    if (!msg) {
        cmd->status_text[0] = '\0';
        return;
    }
    size_t i = 0;
    while (i < 63 && msg[i] != '\0') {
        cmd->status_text[i] = msg[i];
        i++;
    }
    cmd->status_text[i] = '\0';
}

/**
 * Accelerate along `steer_angle_deg` (relative to mouse heading, +left / -right)
 * toward `target_speed_mps` with max acceleration `max_accel_mps2`.
 */
static inline MmCommand mm_cmd_vector(
    float steer_angle_deg,
    float target_speed_mps,
    float max_accel_mps2,
    const char* status
) {
    MmCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = MM_DRIVE_VECTOR;
    cmd.steer_angle_deg = steer_angle_deg;
    cmd.target_speed_mps = target_speed_mps;
    cmd.max_accel_mps2 = max_accel_mps2;
    mm_set_status(&cmd, status);
    return cmd;
}

/**
 * Drive with chassis forward velocity `target_speed_mps` and angular yaw rate
 * `angular_vel_dps` (deg/s, +left / -right).
 */
static inline MmCommand mm_cmd_twist(
    float target_speed_mps,
    float angular_vel_dps,
    float max_accel_mps2,
    const char* status
) {
    MmCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = MM_DRIVE_TWIST;
    cmd.target_speed_mps = target_speed_mps;
    cmd.angular_vel_dps = angular_vel_dps;
    cmd.max_accel_mps2 = max_accel_mps2;
    mm_set_status(&cmd, status);
    return cmd;
}

/**
 * Drive left and right wheels independently at `left_mps` and `right_mps`.
 */
static inline MmCommand mm_cmd_wheels(
    float left_mps,
    float right_mps,
    float max_accel_mps2,
    const char* status
) {
    MmCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = MM_DRIVE_WHEELS;
    cmd.left_speed_mps = left_mps;
    cmd.right_speed_mps = right_mps;
    cmd.max_accel_mps2 = max_accel_mps2;
    mm_set_status(&cmd, status);
    return cmd;
}

/**
 * Brake to zero speed and signal that the run is complete.
 */
static inline MmCommand mm_cmd_stop(const char* status) {
    MmCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = MM_DRIVE_STOP_SOLVED;
    cmd.max_accel_mps2 = 8.0f;
    mm_set_status(&cmd, status);
    return cmd;
}

/* ---------------- Symbols Exported by a Solver Plugin ---------------- */

uint32_t mm_abi_version(void);
const char* mm_algorithm_name(void);
void mm_init(const MmConfig* config);
MmCommand mm_step(const MmSensorReading* sensors);

#ifdef __cplusplus
}
#endif

#endif /* MICROMOUSE_API_H */
