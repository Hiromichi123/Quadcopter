use super::*;
use quadcopter_core::{execution::run, parse};
use rclrs::{Context, CreateBasicExecutor, InitOptions, RequestedGoal, SpinOptions};
use std::sync::{Arc, Mutex};

#[test]
fn dispatches_in_order_and_stops_on_failed_result() {
    let ros = Context::new(
        [
            "mission_runner_test",
            "--ros-args",
            "-r",
            "__ns:=/mission_runner_rust_mock",
        ]
        .map(str::to_owned),
        InitOptions::new().with_domain_id(Some(148)),
    )
    .unwrap();
    let mut executor = ros.create_basic_executor();
    let node = executor.create_node("mock_actions").unwrap();
    let client_node = executor.create_node("runner").unwrap();
    let received = Arc::new(Mutex::new(Vec::new()));

    let takeoff_log = Arc::clone(&received);
    let _takeoff = node
        .create_action_server("takeoff", move |request: RequestedGoal<Takeoff>| {
            let log = Arc::clone(&takeoff_log);
            async move {
                let goal = request.goal();
                assert_eq!(goal.task_id, "mock/1");
                assert_eq!(goal.priority, 4);
                assert_eq!(goal.target_altitude, 2.0);
                assert_eq!(goal.timeout_sec, 10.0);
                log.lock().unwrap().push("takeoff");
                request.accept().execute().succeeded_with(Takeoff_Result {
                    success: true,
                    ..Takeoff_Result::default()
                })
            }
        })
        .unwrap();

    let vision_log = Arc::clone(&received);
    let _vision = node
        .create_action_server(
            "detect_region",
            move |request: RequestedGoal<DetectRegion>| {
                let log = Arc::clone(&vision_log);
                async move {
                    assert_eq!(request.goal().region_id, 20);
                    log.lock().unwrap().push("detect_region");
                    request
                        .accept()
                        .execute()
                        .succeeded_with(DetectRegion_Result {
                            error_code: DetectRegion_Result::NO_IMAGE,
                            message: "mock missing image".to_owned(),
                            ..DetectRegion_Result::default()
                        })
                }
            },
        )
        .unwrap();

    let land_log = Arc::clone(&received);
    let _land = node
        .create_action_server("land", move |request: RequestedGoal<Land>| {
            let log = Arc::clone(&land_log);
            async move {
                log.lock().unwrap().push("land");
                request
                    .accept()
                    .execute()
                    .succeeded_with(Land_Result::default())
            }
        })
        .unwrap();

    let backend = RosActions::new(&client_node).unwrap();
    let plan = parse(
        r#"{
        "version": 1, "task_id": "mock", "platform": "aircraft",
        "steps": [
            {"action": "takeoff", "target_altitude": 2, "timeout_sec": 10},
            {"action": "wait", "duration_sec": 0.01},
            {"action": "detect_region", "region_id": 20},
            {"action": "land", "timeout_sec": 15}
        ]
    }"#,
    )
    .unwrap();
    let (send, receive) = std::sync::mpsc::sync_channel(1);
    let finished = executor.commands().run(async move {
        let mut context = TaskContext::new(plan);
        let result = run(&mut context, &backend).await;
        send.send((context.completed_steps(), result)).unwrap();
    });
    let errors = executor.spin(
        SpinOptions::new()
            .until_promise_resolved(finished)
            .timeout(Duration::from_secs(12)),
    );
    assert!(errors.is_empty(), "{errors:?}");
    let (completed, result) = receive.try_recv().expect("mission did not finish");
    assert_eq!(completed, 2);
    let error = result.unwrap_err().to_string();
    assert!(
        error.contains("mock/3") && error.contains("mock missing image"),
        "{error}"
    );
    assert_eq!(*received.lock().unwrap(), ["takeoff", "detect_region"]);
}
