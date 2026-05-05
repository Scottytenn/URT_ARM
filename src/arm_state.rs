use crate::math::{InvJacobian, Jacobian};

#[derive(Debug)]
pub struct ArmState<const N: usize> {
    pub velocity_setpoint: f64,
    //pub velocity_kp: f64,
    pub input_vel: [f64; N],
    pub motor_out: [MotorOutput; N],
    pub enabled: [bool; N],
    pub timed_out: [bool; N],
    pub pids: [Pid; N],
    pub(crate) goto_preset_positions: Option<[PresetPosition; N]>,
    pub(crate) buttons_lhs: u32,
    pub(crate) buttons_rhs: u32,
    pub(crate) jacobian: Option<Jacobian<N>>,
    pub(crate) inv_jacobian: Option<InvJacobian<N>>,
    pub(crate) speed: ArmSpeed,
    pub(crate) control_mode: ArmControlMode,
    pub(crate) calibration: CalibrationState,
}

const REQUIRED_CALIBRATION: bool = false;

impl<const N: usize> ArmState<N> {
    //FIXME: have a more legible representation of the button map
    pub fn buttons(&self) -> u64 {
        (self.buttons_lhs as u64) | ((self.buttons_rhs as u64) << 32)
    }
}

impl<const N: usize> Default for ArmState<N> {
    fn default() -> Self {
        //FIXME: once calibration is working, remove this
        //and have it always start at RequireCalibration
        let calibration = if REQUIRED_CALIBRATION {
            CalibrationState::RequireCalibration
        } else {
            CalibrationState::Calibrated
        };

        Self {
            velocity_setpoint: 0.,
            input_vel: [0.; N],
            motor_out: [Default::default(); N],
            enabled: [false; N],
            timed_out: [false; N],
            buttons_lhs: 0,
            buttons_rhs: 0,
            jacobian: None,
            inv_jacobian: None,
            pids: [Default::default(); N],
            calibration,
            control_mode: ArmControlMode::Idle,
            speed: ArmSpeed::Slow,
            goto_preset_positions: None,
        }
    }
}

#[derive(Default, Clone, Copy, Debug)]
pub struct MotorOutput {
    rot: f64,
    rot_vel: f64,
    torque: f64,
}

impl From<MotorOutput> for shared_output::arm::MotorResponse {
    fn from(motor: MotorOutput) -> shared_output::arm::MotorResponse {
        let mut out = shared_output::arm::MotorResponse::new();
        out.position_bits = (motor.rot as f32).to_bits();
        out.velocity_bits = (motor.rot_vel as f32).to_bits();
        out.current_bits = (motor.torque as f32).to_bits();
        out
    }
}

impl From<amber_aios::CVP> for MotorOutput {
    fn from(cvp: amber_aios::CVP) -> MotorOutput {
        MotorOutput {
            rot: cvp.position,
            rot_vel: cvp.velocity,
            torque: cvp.current,
        }
    }
}

use std::time::Instant;

#[derive(Clone, Copy, Debug)]
pub struct Pid {
    pub p: f64,
    pub i: f64,
    pub d: f64,
    last_input: f64,
    last_output: f64,
    last_time_output: Instant,
}

impl Pid {
    pub fn with_parameters(p: f64, i: f64, d: f64) -> Self {
        Self {
            p,
            i,
            d,
            ..Default::default()
        }
    }

    pub fn update_input(&mut self, input: f64) {
        self.last_input = input;
    }

    pub fn process_output(&mut self, output: f64) -> f64 {
        //FIXME: do some filtering and control stuff with the value received.
        let _dt = self.last_time_output.elapsed().as_secs();

        self.last_output = output;
        self.last_time_output = Instant::now();

        output
    }
}

impl Default for Pid {
    fn default() -> Self {
        Self {
            p: 1.,
            i: 1.,
            d: 1.,
            last_input: 0.,
            last_output: 0.,
            last_time_output: Instant::now(),
        }
    }
}

impl MotorOutput {
    pub fn rotation(&self) -> f64 {
        self.rot
    }

    pub fn rotational_velocity(&self) -> f64 {
        self.rot_vel
    }

    pub fn torque(&self) -> f64 {
        self.torque
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ArmControlMode {
    Calibration,
    Joint,
    Task,
    Idle,
}

#[derive(Debug)]
pub enum CalibrationState {
    RequireCalibration,
    Calibrating,
    Calibrated,
}

impl CalibrationState {
    pub fn calibrated(&self) -> bool {
        matches!(self, Self::Calibrated)
    }
}

#[derive(Debug)]
pub enum ArmSpeed {
    Fast,
    Slow,
}

impl ArmSpeed {
    pub fn as_scalar(&self) -> f64 {
        //FIXME: change these scalars to actually make sense
        match self {
            Self::Fast => 1.,
            Self::Slow => 0.01,
        }
    }
}

#[derive(Debug)]
pub(crate) struct PresetPosition {
    pub(crate) position: f64,
}

impl PresetPosition {
    pub(crate) fn new(position: f64) -> Self {
        Self { position }
    }
}
