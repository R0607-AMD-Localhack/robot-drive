use super::*;
use axum::{
    body::Body,
    http::{Request, StatusCode},
};
use robot_control::{Motor, MotorDriver, MotorError};
use std::{
    collections::HashMap,
    sync::{Arc, Mutex},
    time::Duration,
};
use tower::ServiceExt;

#[derive(Default, Clone)]
struct Recorder(Arc<Mutex<HashMap<Motor, i32>>>);

impl MotorDriver for Recorder {
    fn set_motor_speed(&self, port: Motor, pwm: u16, forward: bool) -> Result<(), MotorError> {
        let signed = if forward {
            i32::from(pwm)
        } else {
            -i32::from(pwm)
        };
        self.0.lock().unwrap().insert(port, signed);
        Ok(())
    }
    fn stop_motor(&self, port: Motor) -> Result<(), MotorError> {
        self.0.lock().unwrap().insert(port, 0);
        Ok(())
    }
}

async fn post(app: &axum::Router, path: &str, body: &str) -> StatusCode {
    app.clone()
        .oneshot(
            Request::post(path)
                .header("content-type", "application/json")
                .body(Body::from(body.to_owned()))
                .unwrap(),
        )
        .await
        .unwrap()
        .status()
}

const MOVE: &str = r#"{"left":0.1,"right":-0.2,"arm":-0.3,"gripper":0.4}"#;

async fn wait_for(recorder: &Recorder, expected: [i32; 4]) {
    use Motor::*;
    tokio::time::timeout(Duration::from_secs(2), async {
        loop {
            let outputs = recorder.0.lock().unwrap().clone();
            if [Motor4, Motor1, Motor2, Motor3]
                .into_iter()
                .zip(expected)
                .all(|(port, value)| outputs.get(&port) == Some(&value))
            {
                break;
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .unwrap();
}

#[tokio::test(start_paused = true)]
async fn complete_command_drives_expected_ports_and_expires() {
    let recorder = Recorder::default();
    let robot = Controller::new(Box::new(recorder.clone()), [1.0; 4])
        .await
        .unwrap();
    let app = router(robot.clone());
    assert_eq!(
        post(&app, "/api/v1/drive", MOVE).await,
        StatusCode::ACCEPTED
    );
    wait_for(&recorder, [410, -819, -1229, 1638]).await;
    wait_for(&recorder, [0; 4]).await;
    robot.shutdown().await.unwrap();
}

#[tokio::test(start_paused = true)]
async fn rejects_invalid_commands_and_stops_all_axes() {
    let recorder = Recorder::default();
    let robot = Controller::new(Box::new(recorder.clone()), [1.0; 4])
        .await
        .unwrap();
    let app = router(robot.clone());
    assert_eq!(
        post(&app, "/api/v1/drive", MOVE).await,
        StatusCode::ACCEPTED
    );
    for invalid in [
        MOVE.replace("0.4", "1.1"),
        MOVE.replace(",\"arm\":-0.3", ""),
        MOVE.replace("left", "typo"),
        "{".into(),
    ] {
        assert!(
            post(&app, "/api/v1/drive", &invalid)
                .await
                .is_client_error()
        );
    }
    wait_for(&recorder, [410, -819, -1229, 1638]).await;
    assert_eq!(post(&app, "/api/v1/stop", "").await, StatusCode::ACCEPTED);
    // The explicit stop must take effect before the 500 ms lease expires.
    tokio::time::timeout(Duration::from_millis(100), wait_for(&recorder, [0; 4]))
        .await
        .unwrap();
    robot.shutdown().await.unwrap();
    assert_eq!(
        post(&app, "/api/v1/drive", MOVE).await,
        StatusCode::SERVICE_UNAVAILABLE
    );
}

struct FailingArm(Recorder);

impl MotorDriver for FailingArm {
    fn set_motor_speed(&self, port: Motor, pwm: u16, forward: bool) -> Result<(), MotorError> {
        if port == Motor::Motor2 {
            return Err(MotorError::Pwm("simulated arm write failure".into()));
        }
        self.0.set_motor_speed(port, pwm, forward)
    }

    fn stop_motor(&self, port: Motor) -> Result<(), MotorError> {
        self.0.stop_motor(port)
    }
}

async fn health(app: &axum::Router) -> StatusCode {
    app.clone()
        .oneshot(Request::get("/api/v1/health").body(Body::empty()).unwrap())
        .await
        .unwrap()
        .status()
}

#[tokio::test(start_paused = true)]
async fn board_fault_stops_outputs_and_closes_command_admission() {
    let recorder = Recorder::default();
    let robot = Controller::new(Box::new(FailingArm(recorder.clone())), [1.0; 4])
        .await
        .unwrap();
    let app = router(robot.clone());
    assert_eq!(health(&app).await, StatusCode::OK);
    assert_eq!(
        post(&app, "/api/v1/drive", MOVE).await,
        StatusCode::ACCEPTED
    );
    tokio::time::timeout(Duration::from_secs(2), async {
        while health(&app).await == StatusCode::OK {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .unwrap();
    assert_eq!(health(&app).await, StatusCode::SERVICE_UNAVAILABLE);
    assert_eq!(
        post(&app, "/api/v1/drive", MOVE).await,
        StatusCode::SERVICE_UNAVAILABLE
    );
    wait_for(&recorder, [0; 4]).await;
    assert!(
        robot
            .shutdown()
            .await
            .unwrap_err()
            .to_string()
            .contains("simulated arm write failure")
    );
}

#[tokio::test(start_paused = true)]
async fn camera_routes_return_only_fresh_frames_from_the_requested_sensor() {
    use crate::camera::{Cameras, Side};
    use axum::{
        body::{Bytes, to_bytes},
        http::header,
    };

    let cameras = Cameras::default();
    let app = cameras.clone().routes();
    let get = |side: &str| {
        app.clone().oneshot(
            Request::get(format!("/api/v1/camera/{side}"))
                .body(Body::empty())
                .unwrap(),
        )
    };
    assert_eq!(
        get("left").await.unwrap().status(),
        StatusCode::SERVICE_UNAVAILABLE
    );
    assert_eq!(get("rear").await.unwrap().status(), StatusCode::NOT_FOUND);

    cameras.publish(Side::Left, Bytes::from_static(b"first"));
    cameras.publish(Side::Left, Bytes::from_static(b"latest"));
    tokio::time::advance(Duration::from_millis(750)).await;
    cameras.publish(Side::Right, Bytes::from_static(b"right"));
    let left = get("left").await.unwrap();
    assert_eq!(left.status(), StatusCode::OK);
    assert_eq!(left.headers()[header::CONTENT_TYPE], "image/jpeg");
    assert_eq!(left.headers()[header::CACHE_CONTROL], "no-store");
    assert_eq!(left.headers()["x-frame-age-ms"], "750");
    assert_eq!(to_bytes(left.into_body(), 32).await.unwrap(), "latest");
    tokio::time::advance(Duration::from_millis(1500)).await;
    assert_eq!(
        get("left").await.unwrap().status(),
        StatusCode::SERVICE_UNAVAILABLE
    );
    let right = get("right").await.unwrap();
    assert_eq!(right.status(), StatusCode::OK);
    assert_eq!(to_bytes(right.into_body(), 32).await.unwrap(), "right");
}
