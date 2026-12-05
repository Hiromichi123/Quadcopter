use quadcopter_core::{load, TaskError};

fn main() -> Result<(), TaskError> {
    let mut args = std::env::args_os().skip(1);
    let path = args
        .next()
        .filter(|_| args.next().is_none())
        .ok_or("usage: quadcopter-core <task.json>")?;
    let task = load(path)?;
    println!(
        "{}: {:?}, {} step(s)",
        task.id,
        task.platform,
        task.steps.len()
    );
    Ok(())
}
