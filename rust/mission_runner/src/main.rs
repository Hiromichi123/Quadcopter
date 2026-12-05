mod ros_actions;

use quadcopter_core::execution::{run, TaskContext};
use quadcopter_core::{load, TaskError};
use rclrs::{Context, CreateBasicExecutor, InitOptions, SpinOptions};
use ros_actions::RosActions;
use std::path::PathBuf;

fn main() -> std::process::ExitCode {
    match run_from_args() {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("mission_runner_rs: {error}");
            std::process::ExitCode::FAILURE
        }
    }
}

fn run_from_args() -> Result<(), TaskError> {
    let mut args = std::env::args_os();
    let program = args.next().unwrap_or_default();
    let first = args
        .next()
        .ok_or("usage: mission_runner_rs [--validate] <task.json> [--ros-args ...]")?;
    if first == "--validate" {
        let path = args
            .next()
            .filter(|_| args.next().is_none())
            .ok_or("usage: mission_runner_rs --validate <task.json>")?;
        let task = load(PathBuf::from(path))?;
        println!(
            "{}: {:?}, {} step(s)",
            task.id,
            task.platform,
            task.steps.len()
        );
        return Ok(());
    }

    let task = load(PathBuf::from(first))?;
    let mut ros_args = vec![program.to_string_lossy().into_owned()];
    let extra = args
        .map(|arg| arg.into_string().map_err(|_| "ROS arguments must be UTF-8"))
        .collect::<Result<Vec<_>, _>>()?;
    if !extra.is_empty() && extra[0] != "--ros-args" {
        return Err("expected --ros-args after the task file".into());
    }
    ros_args.extend(extra);

    let ros = Context::new(ros_args, InitOptions::default())?;
    let mut executor = ros.create_basic_executor();
    let node = executor.create_node("mission_runner_rs")?;
    let backend = RosActions::new(&node)?;
    let (send, receive) = std::sync::mpsc::sync_channel(1);
    let finished = executor.commands().run(async move {
        let mut context = TaskContext::new(task);
        let result = run(&mut context, &backend)
            .await
            .map(|()| context.completed_steps());
        let _ = send.send(result);
    });

    let errors = executor.spin(SpinOptions::default().until_promise_resolved(finished));
    if let Some(error) = errors.into_iter().next() {
        return Err(error.into());
    }
    let completed = receive
        .try_recv()
        .map_err(|_| "ROS executor stopped before the mission finished")??;
    println!("Mission completed ({completed} steps)");
    Ok(())
}
