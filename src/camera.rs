use axum::{
    Json, Router,
    body::Bytes,
    extract::State,
    http::{StatusCode, header},
    response::{IntoResponse, Response},
    routing::get,
};
use serde_json::json;
use std::time::Duration;
use tokio::{sync::watch, time::Instant};

#[cfg(feature = "cameras")]
pub mod capture;

#[derive(Clone, Copy, Debug)]
pub enum Side {
    Left,
    Right,
}

struct Frame {
    received: Instant,
    jpeg: Bytes,
}

#[derive(Clone)]
pub struct Cameras {
    frames: [watch::Sender<Option<Frame>>; 2],
}

impl Default for Cameras {
    fn default() -> Self {
        Self {
            frames: std::array::from_fn(|_| watch::channel(None).0),
        }
    }
}

impl Cameras {
    pub fn routes(self) -> Router {
        Router::new()
            .route(
                "/api/v1/camera/left",
                get(|State(c): State<Cameras>| async move { c.snapshot(Side::Left) }),
            )
            .route(
                "/api/v1/camera/right",
                get(|State(c): State<Cameras>| async move { c.snapshot(Side::Right) }),
            )
            .with_state(self)
    }

    #[cfg(any(feature = "cameras", test))]
    pub(crate) fn publish(&self, side: Side, jpeg: Bytes) {
        self.frames[side as usize].send_replace(Some(Frame {
            received: Instant::now(),
            jpeg,
        }));
    }

    fn snapshot(&self, side: Side) -> Response {
        let latest = self.frames[side as usize].borrow();
        if let Some(frame) = latest.as_ref() {
            let age = frame.received.elapsed();
            if age < Duration::from_secs(2) {
                return (
                    [
                        (header::CONTENT_TYPE, "image/jpeg".to_owned()),
                        (header::CACHE_CONTROL, "no-store".to_owned()),
                        (
                            header::HeaderName::from_static("x-frame-age-ms"),
                            age.as_millis().to_string(),
                        ),
                    ],
                    frame.jpeg.clone(),
                )
                    .into_response();
            }
        }
        (
            StatusCode::SERVICE_UNAVAILABLE,
            [
                (header::CACHE_CONTROL, "no-store"),
                (header::RETRY_AFTER, "1"),
            ],
            Json(json!({"error":"no recent frame available"})),
        )
            .into_response()
    }
}
