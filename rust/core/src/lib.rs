use serde::{Deserialize, Deserializer};
use serde_json::value::RawValue;
use std::error::Error;
use std::fs;
use std::path::Path;

pub mod execution;
pub mod navigation;

pub type TaskError = Box<dyn Error + Send + Sync>;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Platform {
    Aircraft,
    PwmDifferential,
    Quadruped,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Posture {
    Standing,
    Locomotion,
    Resting,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub enum Step {
    Takeoff {
        #[serde(deserialize_with = "finite_f32")]
        target_altitude: f32,
        #[serde(deserialize_with = "finite_f32")]
        timeout_sec: f32,
    },
    GoToTarget {
        #[serde(deserialize_with = "finite_f32")]
        x: f32,
        #[serde(deserialize_with = "finite_f32")]
        y: f32,
        #[serde(deserialize_with = "finite_f32")]
        z: f32,
        #[serde(deserialize_with = "finite_f32")]
        yaw: f32,
        #[serde(deserialize_with = "finite_f32")]
        timeout_sec: f32,
        #[serde(deserialize_with = "nonnegative_f32")]
        stable_time_sec: f32,
    },
    TrackVelocity {
        #[serde(deserialize_with = "finite_f32")]
        vx: f32,
        #[serde(deserialize_with = "finite_f32")]
        vy: f32,
        #[serde(deserialize_with = "finite_f32")]
        vz: f32,
        #[serde(deserialize_with = "finite_f32")]
        yaw_rate: f32,
        #[serde(deserialize_with = "finite_f32")]
        duration_sec: f32,
    },
    Land {
        #[serde(deserialize_with = "finite_f32")]
        timeout_sec: f32,
    },
    DriveTo {
        #[serde(deserialize_with = "finite_f32")]
        x: f32,
        #[serde(deserialize_with = "finite_f32")]
        y: f32,
        frame_id: String,
        #[serde(deserialize_with = "finite_f32")]
        timeout_sec: f32,
        #[serde(default, deserialize_with = "optional_finite_f32")]
        yaw: Option<f32>,
    },
    DriveVelocity {
        #[serde(deserialize_with = "finite_f32")]
        vx: f32,
        #[serde(default)]
        vy: f64,
        #[serde(deserialize_with = "finite_f32")]
        yaw_rate: f32,
        #[serde(deserialize_with = "finite_f32")]
        duration_sec: f32,
    },
    CheckStand {
        #[serde(deserialize_with = "finite_f32")]
        timeout_sec: f32,
    },
    SetPosture {
        posture: Posture,
        #[serde(default, deserialize_with = "optional_nonnegative_f32")]
        settle_sec: Option<f32>,
    },
    Wait {
        #[serde(deserialize_with = "nonnegative_f32")]
        duration_sec: f32,
    },
    DetectRegion {
        region_id: u16,
    },
}

#[derive(Debug, PartialEq)]
pub struct TaskSequence {
    pub id: String,
    pub platform: Platform,
    pub steps: Vec<Step>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct TaskDocument<'a> {
    #[serde(default, deserialize_with = "present")]
    version: Option<u32>,
    #[serde(default, deserialize_with = "present")]
    task_id: Option<String>,
    #[serde(default, deserialize_with = "present")]
    mission_id: Option<String>,
    #[serde(default, deserialize_with = "present")]
    platform: Option<Platform>,
    #[serde(borrow)]
    steps: Vec<&'a RawValue>,
}

fn present<'de, D: Deserializer<'de>, T: Deserialize<'de>>(
    deserializer: D,
) -> Result<Option<T>, D::Error> {
    T::deserialize(deserializer).map(Some)
}

fn checked_f32<'de, D: Deserializer<'de>>(deserializer: D, minimum: f64) -> Result<f32, D::Error> {
    let value = f64::deserialize(deserializer)?;
    if (minimum..=f64::from(f32::MAX)).contains(&value) {
        Ok(value as f32)
    } else {
        Err(serde::de::Error::custom(
            "number outside the allowed float range",
        ))
    }
}

fn finite_f32<'de, D: Deserializer<'de>>(deserializer: D) -> Result<f32, D::Error> {
    checked_f32(deserializer, -f64::from(f32::MAX))
}

fn nonnegative_f32<'de, D: Deserializer<'de>>(deserializer: D) -> Result<f32, D::Error> {
    checked_f32(deserializer, 0.0)
}

fn optional_finite_f32<'de, D: Deserializer<'de>>(
    deserializer: D,
) -> Result<Option<f32>, D::Error> {
    finite_f32(deserializer).map(Some)
}

fn optional_nonnegative_f32<'de, D: Deserializer<'de>>(
    deserializer: D,
) -> Result<Option<f32>, D::Error> {
    nonnegative_f32(deserializer).map(Some)
}

impl Step {
    pub fn action_name(&self) -> &'static str {
        match self {
            Self::Takeoff { .. } => "takeoff",
            Self::GoToTarget { .. } => "go_to_target",
            Self::TrackVelocity { .. } => "track_velocity",
            Self::Land { .. } => "land",
            Self::DriveTo { .. } => "drive_to",
            Self::DriveVelocity { .. } => "drive_velocity",
            Self::CheckStand { .. } => "check_stand",
            Self::SetPosture { .. } => "set_posture",
            Self::Wait { .. } => "wait",
            Self::DetectRegion { .. } => "detect_region",
        }
    }

    fn validate(&self, platform: Platform, legacy: bool) -> Result<(), &'static str> {
        let supported = match self {
            Self::DriveTo { .. } | Self::DriveVelocity { .. } => platform != Platform::Aircraft,
            Self::SetPosture { .. } | Self::CheckStand { .. } => platform == Platform::Quadruped,
            Self::Wait { .. } | Self::DetectRegion { .. } => !legacy,
            _ => platform == Platform::Aircraft,
        };
        if !supported {
            return Err("unsupported action for this platform or format");
        }

        let positive = |value: f32| value.is_finite() && value > 0.0;
        let nonnegative = |value: f32| value.is_finite() && value >= 0.0;
        let valid = match *self {
            Self::Takeoff {
                target_altitude,
                timeout_sec,
            } => positive(target_altitude) && positive(timeout_sec),
            Self::GoToTarget {
                x,
                y,
                z,
                yaw,
                timeout_sec,
                stable_time_sec,
            } => {
                [x, y, z, yaw].into_iter().all(f32::is_finite)
                    && positive(timeout_sec)
                    && nonnegative(stable_time_sec)
                    && stable_time_sec <= timeout_sec
            }
            Self::TrackVelocity {
                vx,
                vy,
                vz,
                yaw_rate,
                duration_sec,
            } => [vx, vy, vz, yaw_rate].into_iter().all(f32::is_finite) && positive(duration_sec),
            Self::Land { timeout_sec } | Self::CheckStand { timeout_sec } => positive(timeout_sec),
            Self::DriveTo {
                x,
                y,
                yaw,
                ref frame_id,
                timeout_sec,
            } => {
                x.is_finite()
                    && y.is_finite()
                    && yaw.is_none_or(f32::is_finite)
                    && !frame_id.is_empty()
                    && positive(timeout_sec)
            }
            Self::DriveVelocity {
                vx,
                vy,
                yaw_rate,
                duration_sec,
            } => {
                vx.is_finite()
                    && vy.abs() <= f64::from(f32::MAX)
                    && yaw_rate.is_finite()
                    && positive(duration_sec)
                    && (platform != Platform::PwmDifferential || vy == 0.0)
            }
            Self::SetPosture { settle_sec, .. } => settle_sec.is_none_or(nonnegative),
            Self::Wait { duration_sec } => nonnegative(duration_sec),
            Self::DetectRegion { region_id } => region_id != 0,
        };
        valid.then_some(()).ok_or("invalid action parameters")
    }
}

pub fn parse(input: &str) -> Result<TaskSequence, TaskError> {
    let json = input.strip_prefix('\u{feff}').unwrap_or(input);
    let raw: TaskDocument<'_> = serde_json::from_str(json)?;
    let (id, platform, legacy) = match (raw.mission_id, raw.version, raw.task_id, raw.platform) {
        (Some(id), None, None, None) => (id, Platform::Aircraft, true),
        (None, Some(1), Some(id), Some(platform)) => (id, platform, false),
        (None, Some(version), _, _) if version != 1 => {
            return Err(format!("unsupported task sequence version {version}").into());
        }
        _ => return Err("expected version, task_id and platform, or legacy mission_id".into()),
    };
    if id.is_empty() || raw.steps.is_empty() {
        return Err("task identifier and steps must be nonempty".into());
    }

    let steps = raw
        .steps
        .iter()
        .enumerate()
        .map(|(index, value)| {
            let step: Step = serde_json::from_str(value.get())
                .map_err(|error| format!("step {}: {error}", index + 1))?;
            step.validate(platform, legacy)
                .map_err(|error| format!("step {} ({}): {error}", index + 1, step.action_name()))?;
            Ok::<Step, TaskError>(step)
        })
        .collect::<Result<Vec<_>, _>>()?;

    Ok(TaskSequence {
        id,
        platform,
        steps,
    })
}

pub fn load(path: impl AsRef<Path>) -> Result<TaskSequence, TaskError> {
    let path = path.as_ref();
    let data = fs::read_to_string(path).map_err(|error| format!("{}: {error}", path.display()))?;
    parse(&data)
}
