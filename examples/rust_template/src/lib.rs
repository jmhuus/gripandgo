//! Minimal Rust SDK Template for Micromouse Simulator.
//!
//! Demonstrates implementing `MicromouseSolver` with differential wheel commands
//! (`MmCommand::wheels`) and exporting the C ABI via `export_solver!`.
//! Replace `step()` with your own maze-solving algorithm!

use micromouse_sdk::{export_solver, MicromouseSolver, MmCommand, MmConfig, MmSensorReading};

pub struct StarterRustTemplate {
    wheel_track_meters: f32,
}

impl Default for StarterRustTemplate {
    fn default() -> Self {
        Self::new()
    }
}

impl StarterRustTemplate {
    pub fn new() -> Self {
        Self {
            wheel_track_meters: 0.065,
        }
    }
}

impl MicromouseSolver for StarterRustTemplate {
    fn c_name(&self) -> &'static [u8] {
        b"Rust SDK Starter Template\0"
    }

    fn init(&mut self, config: &MmConfig) {
        self.wheel_track_meters = config.wheel_track_m.max(0.04);
    }

    fn step(&mut self, sensors: &MmSensorReading) -> MmCommand {
        if sensors.goal_reached != 0 {
            return MmCommand::stop_solved("Goal Reached!");
        }

        if sensors.wall_front == 0 && sensors.front_m > 0.085 {
            let mut angular_velocity_rps = 0.0f32;
            if sensors.wall_left != 0 && sensors.wall_right != 0 {
                angular_velocity_rps = ((sensors.left_m - sensors.right_m) * 5.0).clamp(-3.0, 3.0);
            }
            let wheel_speed_diff_mps = 0.5 * self.wheel_track_meters * angular_velocity_rps;
            let forward_speed_mps = 0.70;
            return MmCommand::wheels(
                forward_speed_mps - wheel_speed_diff_mps,
                forward_speed_mps + wheel_speed_diff_mps,
                4.5,
                "Rust Template: Forward",
            );
        }

        let turn_sign = if sensors.left_m >= sensors.right_m {
            1.0
        } else {
            -1.0
        };
        let pivot_wheel_mps = 0.5 * self.wheel_track_meters * turn_sign * 3.8;
        MmCommand::wheels(
            -pivot_wheel_mps,
            pivot_wheel_mps,
            5.5,
            "Rust Template: Turn",
        )
    }
}

export_solver!(StarterRustTemplate::new());
