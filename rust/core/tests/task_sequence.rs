use futures_lite::future::block_on;
use quadcopter_core::execution::{run, StepExecutor, TaskContext};
use quadcopter_core::{parse, Platform, TaskError};
use std::sync::Mutex;

#[test]
fn accepts_repository_examples() {
    let examples = [
        (
            include_str!("../../../tasks/example_flight.json"),
            Platform::Aircraft,
            3,
        ),
        (
            include_str!("../../../mission_runner/config/example.json"),
            Platform::Aircraft,
            3,
        ),
        (
            include_str!("../../../core/config/task_sequence/pwm_differential.json"),
            Platform::PwmDifferential,
            3,
        ),
        (
            include_str!("../../../core/config/task_sequence/quadruped.json"),
            Platform::Quadruped,
            6,
        ),
    ];
    for (json, platform, count) in examples {
        let task = parse(json).unwrap();
        assert_eq!(task.platform, platform);
        assert_eq!(task.steps.len(), count);
    }
}

#[test]
fn rejects_incompatible_fields_values_and_actions() {
    for (platform, step) in [
        (
            "aircraft",
            r#"{"action":"drive_to","frame_id":"map","x":1,"y":0,"timeout_sec":10}"#,
        ),
        ("aircraft", r#"{"action":"wait","duration_sec":-1e-46}"#),
        ("aircraft", r#"{"action":"detect_region","region_id":1.0}"#),
        ("aircraft", r#"{"action":"detect_region","region_id":0}"#),
        (
            "aircraft",
            r#"{"action":"wait","duration_sec":0,"extra":true}"#,
        ),
        (
            "aircraft",
            r#"{"action":"wait","duration_sec":0,"duration_sec":1}"#,
        ),
        (
            "aircraft",
            r#"{"action":"takeoff","target_altitude":3.4028235e38,"timeout_sec":1}"#,
        ),
        (
            "pwm_differential",
            r#"{"action":"drive_velocity","vx":0,"vy":1e-46,"yaw_rate":0,"duration_sec":1}"#,
        ),
        (
            "quadruped",
            r#"{"action":"set_posture","posture":"standing","settle_sec":null}"#,
        ),
    ] {
        let input =
            format!(r#"{{"version":1,"task_id":"test","platform":"{platform}","steps":[{step}]}}"#);
        assert!(parse(&input).is_err(), "accepted {input}");
    }
}

#[derive(Default)]
struct Recorder {
    calls: Mutex<Vec<String>>,
    fail_prepare: bool,
    fail_step: Option<usize>,
}

impl StepExecutor for Recorder {
    async fn prepare(&self, _: &TaskContext) -> Result<(), TaskError> {
        self.calls.lock().unwrap().push("prepare".to_owned());
        if self.fail_prepare {
            return Err("unavailable".into());
        }
        Ok(())
    }

    async fn execute(&self, context: &TaskContext) -> Result<(), TaskError> {
        let index = context.completed_steps();
        self.calls.lock().unwrap().push(context.step_id(index));
        if self.fail_step == Some(index) {
            return Err("goal rejected".into());
        }
        Ok(())
    }
}

#[test]
fn runner_preflights_and_only_advances_after_success() {
    let example = include_str!("../../../mission_runner/config/example.json");
    let mut context = TaskContext::new(parse(example).unwrap());
    let unavailable = Recorder {
        fail_prepare: true,
        ..Recorder::default()
    };
    assert!(block_on(run(&mut context, &unavailable)).is_err());
    assert_eq!(context.completed_steps(), 0);
    assert_eq!(*unavailable.calls.lock().unwrap(), ["prepare"]);

    let failed = Recorder {
        fail_step: Some(1),
        ..Recorder::default()
    };
    let error = block_on(run(&mut context, &failed)).unwrap_err();
    assert!(error.to_string().contains("example_linear/2"));
    assert_eq!(context.completed_steps(), 1);
    assert_eq!(
        *failed.calls.lock().unwrap(),
        ["prepare", "example_linear/1", "example_linear/2"]
    );

    let success = Recorder::default();
    block_on(run(&mut context, &success)).unwrap();
    assert_eq!(context.completed_steps(), 3);
    assert_eq!(
        *success.calls.lock().unwrap(),
        ["prepare", "example_linear/2", "example_linear/3"]
    );
}
