mod api;
mod camera;
mod controller;
#[cfg(test)]
mod tests;

use api::router;
use clap::Parser;
use controller::Controller;
use robot_control::{Motor, MotorDriver, MotorError};
use std::{io, net::SocketAddr};
use tokio::{
    net::TcpListener,
    signal::unix::{SignalKind, signal},
};

#[derive(Parser)]
#[command(version, about = "Local REST control for a four-motor tracked robot")]
struct Options {
    #[arg(long, default_value = "127.0.0.1:8000")]
    bind: SocketAddr,
    /// Capture JPEGs from the Jetson CSI pair or GStreamer test patterns.
    #[cfg(feature = "cameras")]
    #[arg(long, value_enum, default_value = "csi")]
    camera_source: camera::capture::Source,
    /// Run the ramp controllers with a no-op motor board.
    #[arg(long)]
    simulate: bool,
    #[arg(long, default_value = "/dev/i2c-1")]
    i2c_bus: String,
    /// Seven-bit board address, in decimal or 0x-prefixed hex.
    #[arg(long, default_value="0x60", value_parser=parse_address)]
    i2c_address: u8,
    /// Signed power factors in left,right,arm,gripper order.
    #[arg(long, default_value="1,1,1,1", allow_hyphen_values=true, value_parser=parse_factors)]
    factors: Factors,
}

#[derive(Clone)]
struct Factors([f32; 4]);

fn parse_address(input: &str) -> Result<u8, String> {
    let address = match input.strip_prefix("0x") {
        Some(hex) => u8::from_str_radix(hex, 16),
        None => input.parse(),
    }
    .map_err(|e| e.to_string())?;
    if address > 0x7f {
        return Err("expected a seven-bit address".into());
    }
    Ok(address)
}

fn parse_factors(input: &str) -> Result<Factors, String> {
    let values = input
        .split(',')
        .map(str::parse::<f32>)
        .collect::<Result<Vec<_>, _>>()
        .map_err(|e| e.to_string())?;
    if !values.iter().all(|v| v.is_finite()) {
        return Err("factors must be finite".into());
    }
    values
        .try_into()
        .map(Factors)
        .map_err(|_| "expected four comma-separated factors".into())
}

struct SimulatedBoard;
impl MotorDriver for SimulatedBoard {
    fn set_motor_speed(&self, _: Motor, _: u16, _: bool) -> Result<(), MotorError> {
        Ok(())
    }
    fn stop_motor(&self, _: Motor) -> Result<(), MotorError> {
        Ok(())
    }
}

fn board(options: &Options) -> io::Result<Box<dyn MotorDriver>> {
    if options.simulate {
        return Ok(Box::new(SimulatedBoard));
    }
    #[cfg(feature = "pca9685")]
    {
        let board = robot_control::Pca9685MotorBoard::new(&options.i2c_bus, options.i2c_address)
            .map_err(io::Error::other)?;
        Ok(Box::new(board))
    }
    #[cfg(not(feature = "pca9685"))]
    Err(io::Error::other(
        "build with --features pca9685 for hardware, or pass --simulate",
    ))
}

#[tokio::main]
async fn main() -> io::Result<()> {
    let options = Options::parse();
    let mut interrupt = signal(SignalKind::interrupt())?;
    let mut terminate = signal(SignalKind::terminate())?;
    let listener = TcpListener::bind(options.bind).await?;
    let address = listener.local_addr()?;
    let robot = Controller::new(board(&options)?, options.factors.0).await?;
    eprintln!("Listening on {address} (simulation: {})", options.simulate);
    let cameras = camera::Cameras::default();
    #[cfg(feature = "cameras")]
    let capture = camera::capture::Capture::start(cameras.clone(), options.camera_source);
    let server = axum::serve(listener, router(robot.clone()).merge(cameras.routes()));
    let result = tokio::select! {
        result = server.into_future() => result,
        _ = interrupt.recv() => Ok(()),
        _ = terminate.recv() => Ok(()),
    };
    let cleanup = robot.shutdown().await;
    #[cfg(feature = "cameras")]
    capture.shutdown().await;
    result.and(cleanup)
}
