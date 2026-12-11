// PairDriver is adapted from robot-control 0.1.11's web_server_4m example.
// Copyright (c) 2026 Michael Schaefer, MIT (see LICENSE).
use robot_control::{Motor, MotorDriver, MotorError, Robot, RobotConfig, RobotPhase, RobotStatus};
use std::io;
use std::sync::{Arc, Mutex as StdMutex};
use std::time::Instant;
use tokio::sync::Mutex;

struct BoardState {
    driver: Box<dyn MotorDriver>,
    fault: Option<String>,
}

type SharedBoard = Arc<StdMutex<BoardState>>;

// Each Robot's cleanup owns exactly its two ports. The shared lock serializes
// physical I/O; a failed operation blocks subsequent drive writes on BOTH pairs.
struct PairDriver {
    board: SharedBoard,
    ports: [Motor; 2],
}

impl PairDriver {
    fn operate(&self, motor: Motor, speed: Option<(u16, bool)>) -> Result<(), MotorError> {
        if !self.ports.contains(&motor) {
            return Err(MotorError::Pwm(
                "motor is outside this controller's pair".into(),
            ));
        }
        let mut board = self.board.lock().unwrap_or_else(|poisoned| {
            let mut board = poisoned.into_inner();
            board
                .fault
                .get_or_insert_with(|| "shared board operation panicked".into());
            board
        });
        if speed.is_some() {
            if let Some(fault) = &board.fault {
                return Err(MotorError::Pwm(format!("shared board fault: {fault}")));
            }
        }
        let result = match speed {
            Some((pwm, forward)) => board.driver.set_motor_speed(motor, pwm, forward),
            None => board.driver.stop_motor(motor),
        };
        if let Err(error) = &result {
            board.fault.get_or_insert_with(|| error.to_string());
        }
        result
    }
}

impl MotorDriver for PairDriver {
    fn set_motor_speed(&self, motor: Motor, speed: u16, forward: bool) -> Result<(), MotorError> {
        self.operate(motor, Some((speed, forward)))
    }

    fn stop_motor(&self, motor: Motor) -> Result<(), MotorError> {
        self.operate(motor, None)
    }

    fn stop_all(&self) -> Result<(), MotorError> {
        let failures: Vec<_> = self
            .ports
            .iter()
            .filter_map(|&motor| {
                self.stop_motor(motor)
                    .err()
                    .map(|error| format!("{motor:?}: {error}"))
            })
            .collect();
        if failures.is_empty() {
            Ok(())
        } else {
            Err(MotorError::Pwm(failures.join("; ")))
        }
    }
}

pub struct Controller {
    tracks: Arc<Robot>,
    arm: Arc<Robot>,
    // Serialize whole four-axis commands and shutdown across HTTP clients.
    admission: Mutex<()>,
    board: SharedBoard,
}

impl Controller {
    pub async fn new(driver: Box<dyn MotorDriver>, factors: [f32; 4]) -> io::Result<Arc<Self>> {
        driver.stop_all().map_err(io::Error::other)?;
        if !factors.iter().all(|factor| factor.is_finite()) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "motor factors must be finite",
            ));
        }
        let board = Arc::new(StdMutex::new(BoardState {
            driver,
            fault: None,
        }));
        let pair = |ports: [Motor; 2], left_motor_factor, right_motor_factor| {
            let driver = PairDriver {
                board: board.clone(),
                ports,
            };
            Robot::new(
                Arc::new(Mutex::new(driver)),
                RobotConfig {
                    left_motor: ports[0],
                    right_motor: ports[1],
                    left_motor_factor,
                    right_motor_factor,
                    ..RobotConfig::default()
                },
            )
            .map_err(io::Error::other)
        };
        let tracks = pair([Motor::Motor4, Motor::Motor1], factors[0], factors[1])?;
        let arm = match pair([Motor::Motor2, Motor::Motor3], factors[2], factors[3]) {
            Ok(arm) => arm,
            Err(error) => {
                tracks.shutdown().await;
                return Err(error);
            }
        };
        Ok(Arc::new(Self {
            tracks,
            arm,
            admission: Mutex::new(()),
            board,
        }))
    }

    pub async fn check(&self) -> io::Result<()> {
        let (tracks, arm) = tokio::join!(self.tracks.status(), self.arm.status());
        Self::check_pair(tracks)?;
        Self::check_pair(arm)?;
        let board = self
            .board
            .lock()
            .map_err(|_| io::Error::other("board lock poisoned"))?;
        match &board.fault {
            Some(fault) => Err(io::Error::other(fault.clone())),
            None => Ok(()),
        }
    }

    fn check_pair(status: RobotStatus) -> io::Result<()> {
        if status.phase == RobotPhase::Running {
            Ok(())
        } else {
            Err(io::Error::other(
                status
                    .fault
                    .or(status.cleanup_error)
                    .unwrap_or_else(|| format!("controller is {:?}", status.phase)),
            ))
        }
    }

    pub async fn command(&self, demand: Option<([f32; 4], Instant)>) -> io::Result<bool> {
        let _guard = self.admission.lock().await;
        self.check().await?;
        if let Some(([left, right, arm, gripper], deadline)) = demand {
            let (a, b) = tokio::join!(
                self.tracks.drive_until(left, right, deadline),
                self.arm.drive_until(arm, gripper, deadline)
            );
            match (a, b) {
                (Ok(true), Ok(true)) => return Ok(true),
                (Err(e), _) | (_, Err(e)) => {
                    self.finish().await?;
                    return Err(io::Error::other(e));
                }
                _ => {} // A partial/late command must clear both pairs.
            }
        }
        let (a, b) = tokio::join!(self.tracks.stop(), self.arm.stop());
        if let Err(e) = a.and(b) {
            self.finish().await?;
            return Err(io::Error::other(e));
        }
        Ok(demand.is_none())
    }

    async fn finish(&self) -> io::Result<()> {
        tokio::join!(self.tracks.shutdown(), self.arm.shutdown());
        let (a, b) = tokio::join!(self.tracks.status(), self.arm.status());
        let errors: Vec<_> = [a.fault, a.cleanup_error, b.fault, b.cleanup_error]
            .into_iter()
            .flatten()
            .collect();
        if errors.is_empty() {
            Ok(())
        } else {
            Err(io::Error::other(errors.join("; ")))
        }
    }

    pub async fn shutdown(&self) -> io::Result<()> {
        let _guard = self.admission.lock().await;
        self.finish().await
    }
}
