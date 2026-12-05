use async_std::{future::timeout, task::sleep};
use quadcopter_core::execution::{StepExecutor, TaskContext};
use quadcopter_core::{Step, TaskError};
use rclrs::{ActionClient, GoalStatusCode, Node};
use ros_env::messages::action::{
    DetectRegion, DetectRegion_Goal, DetectRegion_Result, GoToTarget, GoToTarget_Goal,
    GoToTarget_Result, Land, Land_Goal, Land_Result, Takeoff, Takeoff_Goal, Takeoff_Result,
    TrackVelocity, TrackVelocity_Goal, TrackVelocity_Result,
};
use rosidl_runtime_rs::Action;
use std::collections::HashSet;
use std::time::{Duration, Instant};

const MISSION_PRIORITY: u8 = 4;
const DISCOVERY_TIMEOUT: Duration = Duration::from_secs(5);
const DISCOVERY_INTERVAL: Duration = Duration::from_millis(50);

pub struct RosActions {
    takeoff: ActionClient<Takeoff>,
    go_to_target: ActionClient<GoToTarget>,
    track_velocity: ActionClient<TrackVelocity>,
    land: ActionClient<Land>,
    detect_region: ActionClient<DetectRegion>,
}

impl RosActions {
    pub fn new(node: &Node) -> Result<Self, TaskError> {
        Ok(Self {
            takeoff: node.create_action_client("takeoff")?,
            go_to_target: node.create_action_client("go_to_target")?,
            track_velocity: node.create_action_client("track_velocity")?,
            land: node.create_action_client("land")?,
            detect_region: node.create_action_client("detect_region")?,
        })
    }
}

impl StepExecutor for RosActions {
    async fn prepare(&self, context: &TaskContext) -> Result<(), TaskError> {
        let start = context.completed_steps();
        let mut required = HashSet::new();
        for (index, step) in context.task().steps.iter().enumerate().skip(start) {
            let action = step.action_name();
            let result = match *step {
                Step::Wait { duration_sec } => wait_duration(duration_sec).map(|_| ()),
                Step::DriveTo { .. }
                | Step::DriveVelocity { .. }
                | Step::CheckStand { .. }
                | Step::SetPosture { .. } => Err("no ground-platform adapter is installed".into()),
                _ if !required.insert(action) => continue,
                Step::Takeoff { .. } => wait_for_server(&self.takeoff).await,
                Step::GoToTarget { .. } => wait_for_server(&self.go_to_target).await,
                Step::TrackVelocity { .. } => wait_for_server(&self.track_velocity).await,
                Step::Land { .. } => wait_for_server(&self.land).await,
                Step::DetectRegion { .. } => wait_for_server(&self.detect_region).await,
            };
            result.map_err(|error| {
                format!("step '{}' ({action}): {error}", context.step_id(index))
            })?;
        }
        Ok(())
    }

    async fn execute(&self, context: &TaskContext) -> Result<(), TaskError> {
        let step = context.current_step().ok_or("missing current step")?;
        let task_id = context.step_id(context.completed_steps());
        let priority = MISSION_PRIORITY;
        println!("Sending step '{task_id}' ({})", step.action_name());
        match *step {
            Step::Takeoff {
                target_altitude,
                timeout_sec,
            } => {
                send_goal(
                    &self.takeoff,
                    Takeoff_Goal {
                        task_id,
                        priority,
                        target_altitude,
                        timeout_sec,
                    },
                )
                .await
            }
            Step::GoToTarget {
                x,
                y,
                z,
                yaw,
                timeout_sec,
                stable_time_sec,
            } => {
                send_goal(
                    &self.go_to_target,
                    GoToTarget_Goal {
                        task_id,
                        priority,
                        x,
                        y,
                        z,
                        yaw,
                        timeout_sec,
                        stable_time_sec,
                    },
                )
                .await
            }
            Step::TrackVelocity {
                vx,
                vy,
                vz,
                yaw_rate,
                duration_sec,
            } => {
                send_goal(
                    &self.track_velocity,
                    TrackVelocity_Goal {
                        task_id,
                        priority,
                        vx,
                        vy,
                        vz,
                        yaw_rate,
                        duration_sec,
                    },
                )
                .await
            }
            Step::Land { timeout_sec } => {
                send_goal(
                    &self.land,
                    Land_Goal {
                        task_id,
                        priority,
                        timeout_sec,
                    },
                )
                .await
            }
            Step::DetectRegion { region_id } => {
                send_goal(&self.detect_region, DetectRegion_Goal { region_id }).await
            }
            Step::Wait { duration_sec } => {
                sleep(wait_duration(duration_sec)?).await;
                Ok(())
            }
            _ => Err("no ground-platform adapter is installed".into()),
        }
    }
}

fn wait_duration(seconds: f32) -> Result<Duration, TaskError> {
    let duration = Duration::try_from_secs_f32(seconds)?;
    Instant::now()
        .checked_add(duration)
        .ok_or("wait duration exceeds the monotonic clock range")?;
    Ok(duration)
}

async fn wait_for_server<A: Action>(client: &ActionClient<A>) -> Result<(), TaskError> {
    timeout(DISCOVERY_TIMEOUT, async {
        while !client.server_is_available()? {
            sleep(DISCOVERY_INTERVAL).await;
        }
        Ok(())
    })
    .await
    .map_err(|_| "required ROS Action server is unavailable")?
}

async fn send_goal<A>(client: &ActionClient<A>, goal: A::Goal) -> Result<(), TaskError>
where
    A: Action,
    A::Result: StepResult,
{
    let mut request = client.try_request_goal(goal)?;
    let handle = (&mut *request).await?.ok_or("goal rejected")?;
    let mut result = handle.result;
    let (status, outcome) = (&mut *result).await?;
    if status != GoalStatusCode::Succeeded || !outcome.succeeded() {
        return Err(format!(
            "action status {status:?}, error code {}: {}",
            outcome.error_code(),
            outcome.message()
        )
        .into());
    }
    Ok(())
}

trait StepResult {
    fn succeeded(&self) -> bool;
    fn error_code(&self) -> u16;
    fn message(&self) -> &str;
}

macro_rules! flight_result {
    ($($result:ty),+ $(,)?) => {
        $(impl StepResult for $result {
            fn succeeded(&self) -> bool { self.success }
            fn error_code(&self) -> u16 { self.error_code }
            fn message(&self) -> &str { &self.message }
        })+
    };
}

flight_result!(
    Takeoff_Result,
    GoToTarget_Result,
    TrackVelocity_Result,
    Land_Result
);

impl StepResult for DetectRegion_Result {
    fn succeeded(&self) -> bool {
        self.error_code == Self::OK
    }

    fn error_code(&self) -> u16 {
        u16::from(self.error_code)
    }

    fn message(&self) -> &str {
        &self.message
    }
}

#[cfg(test)]
mod tests;
