use crate::{Step, TaskError, TaskSequence};
use std::future::Future;

/// One validated sequence and its execution cursor. The runner advances the
/// cursor only after the backend reports success for the current step.
pub struct TaskContext {
    task: TaskSequence,
    index: usize,
}

impl TaskContext {
    pub fn new(task: TaskSequence) -> Self {
        Self { task, index: 0 }
    }

    pub fn task(&self) -> &TaskSequence {
        &self.task
    }

    pub fn completed_steps(&self) -> usize {
        self.index
    }

    pub fn current_step(&self) -> Option<&Step> {
        self.task.steps.get(self.index)
    }

    pub fn step_id(&self, index: usize) -> String {
        format!("{}/{}", self.task.id, index + 1)
    }
}

pub trait StepExecutor {
    /// Verify that all remaining steps can be run before dispatching any step.
    fn prepare(&self, context: &TaskContext) -> impl Future<Output = Result<(), TaskError>> + Send;

    /// Perform the current step and await its final result.
    fn execute(&self, context: &TaskContext) -> impl Future<Output = Result<(), TaskError>> + Send;
}

pub async fn run(context: &mut TaskContext, backend: &impl StepExecutor) -> Result<(), TaskError> {
    backend.prepare(context).await?;
    while context.current_step().is_some() {
        backend
            .execute(context)
            .await
            .map_err(|error| format!("step '{}': {error}", context.step_id(context.index)))?;
        context.index += 1;
    }
    Ok(())
}
