use crate::controller::Controller;
use axum::{
    Json, Router,
    extract::{DefaultBodyLimit, State, rejection::JsonRejection},
    http::StatusCode,
    routing::{get, post},
};
use serde::Deserialize;
use serde_json::{Value, json};
use std::{
    sync::Arc,
    time::{Duration, Instant},
};

const COMMAND_LIFETIME: Duration = Duration::from_millis(500);
type Response = (StatusCode, Json<Value>);

pub fn router(controller: Arc<Controller>) -> Router {
    Router::new()
        .route("/api/v1/health", get(health))
        .route("/api/v1/drive", post(drive))
        .route("/api/v1/stop", post(stop))
        .layer(DefaultBodyLimit::max(1024))
        .with_state(controller)
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Drive {
    left: f32,
    right: f32,
    arm: f32,
    gripper: f32,
}

async fn drive(
    State(robot): State<Arc<Controller>>,
    body: Result<Json<Drive>, JsonRejection>,
) -> Response {
    let Json(command) = match body {
        Ok(command) => command,
        Err(e) => return (e.status(), Json(json!({"error":e.body_text()}))),
    };
    let values = [command.left, command.right, command.arm, command.gripper];
    if !values.iter().all(|n| (-1.0..=1.0).contains(n)) {
        return (
            StatusCode::UNPROCESSABLE_ENTITY,
            Json(json!({"error":"each axis must be between -1 and 1"})),
        );
    }
    submit(
        robot,
        Some((
            values,
            tokio::time::Instant::now().into_std() + COMMAND_LIFETIME,
        )),
    )
    .await
}

async fn stop(State(robot): State<Arc<Controller>>) -> Response {
    submit(robot, None).await
}

async fn submit(robot: Arc<Controller>, demand: Option<([f32; 4], Instant)>) -> Response {
    // Finish both paired updates even if the HTTP requester disconnects.
    match tokio::spawn(async move { robot.command(demand).await }).await {
        Ok(Ok(true)) => (StatusCode::ACCEPTED, Json(json!({"status":"accepted"}))),
        Ok(Ok(false)) => (
            StatusCode::CONFLICT,
            Json(json!({"error":"command expired"})),
        ),
        Ok(Err(e)) => unavailable(e),
        Err(e) => unavailable(e),
    }
}

fn unavailable(e: impl std::fmt::Display) -> Response {
    (
        StatusCode::SERVICE_UNAVAILABLE,
        Json(json!({"error":e.to_string()})),
    )
}

async fn health(State(robot): State<Arc<Controller>>) -> Response {
    match robot.check().await {
        Ok(()) => (StatusCode::OK, Json(json!({"status":"ready"}))),
        Err(e) => unavailable(e),
    }
}
