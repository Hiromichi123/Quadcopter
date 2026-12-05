use std::f64::consts::{FRAC_PI_4, TAU};

#[derive(Debug, Clone, Copy)]
pub struct GotoConfig {
    pub kp_vx: f64,
    pub kp_yaw: f64,
    pub kd_yaw: f64,
    pub max_vx: f64,
    pub max_yaw_rate: f64,
    pub derivative_limit: f64,
    pub tol_xy: f64,
    pub tol_yaw: f64,
}

impl Default for GotoConfig {
    fn default() -> Self {
        Self {
            kp_vx: 0.70,
            kp_yaw: 0.45,
            kd_yaw: 0.12,
            max_vx: 0.40,
            max_yaw_rate: 0.35,
            derivative_limit: 0.15,
            tol_xy: 0.40,
            tol_yaw: 0.50,
        }
    }
}

impl GotoConfig {
    pub fn valid(&self) -> bool {
        [
            (self.kp_vx, 0.10..=2.00),
            (self.kp_yaw, 0.10..=2.00),
            (self.kd_yaw, 0.00..=0.50),
            (self.max_vx, 0.00..=0.50),
            (self.max_yaw_rate, 0.00..=1.00),
            (self.derivative_limit, 0.00..=0.35),
            (self.tol_xy, 0.05..=1.00),
            (self.tol_yaw, 0.02..=1.57),
        ]
        .into_iter()
        .all(|(value, range)| range.contains(&value))
    }
}

#[derive(Debug, Clone, Copy)]
pub struct WaypointGoal {
    pub x: f64,
    pub y: f64,
    pub yaw: Option<f64>,
}

/// One ground-plane pose snapshot for the waypoint controller. Reusing a
/// sample ID keeps the yaw derivative fixed between localization updates.
#[derive(Debug, Clone, Copy)]
pub struct PoseSample {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub sample_id: u64,
    /// Monotonic receive time in seconds from the same clock for all samples.
    pub received_at_sec: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum GotoMode {
    #[default]
    Invalid,
    Arrived,
    Drive,
    Align,
    FinalYaw,
}

#[derive(Debug, Default)]
pub struct GotoControl {
    pub mode: GotoMode,
    pub distance: f64,
    pub bearing_error: f64,
    pub yaw_error: f64,
    pub estimated_yaw_rate: Option<f64>,
    pub p_term: f64,
    pub d_term: f64,
    pub vx: f64,
    pub wz: f64,
}

/// Use one instance per waypoint. The execution layer owns freshness checks,
/// obstacle filtering and actuator commands.
#[derive(Default)]
pub struct GotoController {
    last_sample: Option<PoseSample>,
    estimated_yaw_rate: Option<f64>,
}

impl GotoController {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn update(
        &mut self,
        goal: &WaypointGoal,
        pose: PoseSample,
        config: &GotoConfig,
    ) -> GotoControl {
        let dx = goal.x - pose.x;
        let dy = goal.y - pose.y;
        let distance = dx.hypot(dy);
        let bearing_error = libm::remainder(dy.atan2(dx) - pose.yaw, TAU);
        let yaw_error = goal
            .yaw
            .map_or(0.0, |yaw| libm::remainder(yaw - pose.yaw, TAU));
        if !config.valid()
            || pose.sample_id == 0
            || ![distance, bearing_error, yaw_error, pose.received_at_sec]
                .into_iter()
                .all(f64::is_finite)
        {
            self.reset();
            return GotoControl::default();
        }

        self.update_rate(pose);
        let mut control = GotoControl {
            distance,
            bearing_error,
            yaw_error,
            estimated_yaw_rate: self.estimated_yaw_rate,
            ..GotoControl::default()
        };
        let at_position = distance <= config.tol_xy;
        if at_position && yaw_error.abs() <= config.tol_yaw {
            control.mode = GotoMode::Arrived;
            return control;
        }

        let error = if at_position {
            control.mode = GotoMode::FinalYaw;
            yaw_error
        } else {
            if bearing_error.abs() <= FRAC_PI_4 {
                control.mode = GotoMode::Drive;
                control.vx = config.max_vx.min(config.kp_vx * distance) * bearing_error.cos();
            } else {
                control.mode = GotoMode::Align;
            }
            bearing_error
        };
        let rate = control.estimated_yaw_rate.unwrap_or(0.0);
        control.p_term = config.kp_yaw * error;
        control.d_term =
            (-config.kd_yaw * rate).clamp(-config.derivative_limit, config.derivative_limit);
        control.wz =
            (control.p_term + control.d_term).clamp(-config.max_yaw_rate, config.max_yaw_rate);
        control
    }

    fn update_rate(&mut self, pose: PoseSample) {
        let prior = self.last_sample.replace(pose);
        if prior.is_some_and(|last| last.sample_id == pose.sample_id) {
            self.last_sample = prior;
            return;
        }
        self.estimated_yaw_rate = prior.and_then(|last| {
            let dt = pose.received_at_sec - last.received_at_sec;
            if pose.sample_id < last.sample_id || !(0.02..=0.30).contains(&dt) {
                return None;
            }
            let rate = libm::remainder(pose.yaw - last.yaw, TAU) / dt;
            let filtered = self.estimated_yaw_rate.unwrap_or(0.0);
            rate.is_finite()
                .then(|| filtered + dt / (0.10 + dt) * (rate - filtered))
        });
    }
}
