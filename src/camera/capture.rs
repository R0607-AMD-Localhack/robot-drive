use super::{Cameras, Side};
use axum::body::Bytes;
use gstreamer::{self as gst, prelude::*};
use gstreamer_app::AppSink;
use std::{
    io,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant},
};
use tokio::task::JoinHandle;

#[derive(Clone, Copy, clap::ValueEnum)]
pub enum Source {
    Csi,
    Test,
}

impl Source {
    fn pipeline(self, side: Side) -> String {
        let input = match self {
            Self::Csi => format!(
                "nvarguscamerasrc sensor-id={} ! video/x-raw(memory:NVMM),width=1280,height=720,format=NV12,framerate=30/1 ! nvvidconv",
                side as usize
            ),
            Self::Test => {
                let pattern = match side {
                    Side::Left => "ball",
                    Side::Right => "smpte",
                };
                format!("videotestsrc is-live=true pattern={pattern}")
            }
        };
        format!(
            "{input} ! video/x-raw,format=I420,width=640,height=360 ! videorate drop-only=true \
             ! video/x-raw,framerate=2/1 ! jpegenc quality=85 ! appsink name=frames drop=true max-buffers=1 sync=false"
        )
    }
}

pub struct Capture {
    stopping: Arc<AtomicBool>,
    workers: Vec<JoinHandle<()>>,
}

impl Capture {
    pub fn start(cameras: Cameras, source: Source) -> Self {
        let stopping = Arc::new(AtomicBool::new(false));
        let workers = [Side::Left, Side::Right]
            .into_iter()
            .map(|side| {
                let cameras = cameras.clone();
                let stopping = stopping.clone();
                tokio::task::spawn_blocking(move || {
                    while !stopping.load(Ordering::Acquire) {
                        if let Err(error) = run_camera(&cameras, source, side, &stopping) {
                            cameras.frames[side as usize].send_replace(None);
                            eprintln!("{side:?} camera: {error}; retrying in one second");
                            std::thread::sleep(Duration::from_secs(1));
                        }
                    }
                })
            })
            .collect();
        Self { stopping, workers }
    }

    pub async fn shutdown(self) {
        self.stopping.store(true, Ordering::Release);
        for worker in self.workers {
            if let Err(error) = worker.await {
                eprintln!("camera worker failed: {error}");
            }
        }
    }
}

fn run_camera(
    cameras: &Cameras,
    source: Source,
    side: Side,
    stopping: &AtomicBool,
) -> io::Result<()> {
    gst::init().map_err(io::Error::other)?;
    let pipeline = gst::parse::launch(&source.pipeline(side))
        .map_err(io::Error::other)?
        .downcast::<gst::Pipeline>()
        .map_err(|_| io::Error::other("expected a capture pipeline"))?;
    let sink = pipeline
        .by_name("frames")
        .and_then(|e| e.downcast::<AppSink>().ok())
        .ok_or_else(|| io::Error::other("missing JPEG appsink"))?;
    let bus = pipeline
        .bus()
        .ok_or_else(|| io::Error::other("missing capture bus"))?;
    let result = (|| {
        pipeline
            .set_state(gst::State::Playing)
            .map_err(io::Error::other)?;
        let mut last_sample = Instant::now();
        while !stopping.load(Ordering::Acquire) {
            if let Some(message) =
                bus.pop_filtered(&[gst::MessageType::Error, gst::MessageType::Eos])
            {
                return Err(io::Error::other(match message.view() {
                    gst::MessageView::Error(e) => e.error().to_string(),
                    _ => "camera stream ended".to_owned(),
                }));
            }
            if let Some(sample) = sink.try_pull_sample(gst::ClockTime::from_mseconds(250)) {
                let buffer = sample
                    .buffer()
                    .ok_or_else(|| io::Error::other("empty camera sample"))?;
                let data = buffer.map_readable().map_err(io::Error::other)?;
                cameras.publish(side, Bytes::copy_from_slice(&data));
                last_sample = Instant::now();
            } else if last_sample.elapsed() >= Duration::from_secs(5) {
                return Err(io::Error::other("no frames received for five seconds"));
            }
        }
        Ok(())
    })();
    let cleanup = pipeline
        .set_state(gst::State::Null)
        .map_err(io::Error::other);
    result.and(cleanup.map(|_| ()))
}
