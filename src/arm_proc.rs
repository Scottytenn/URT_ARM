use crate::arm_ref::ArmMotorRef;
use std::os::fd::{AsRawFd, RawFd};

// this is the thing that we use as a process ctx in io_uring
// as we cant hold an actual reference to the motor throughout the lifetime of the io_uring
pub struct ArmMotor {
    idx: usize,
    fd: RawFd,
}

impl AsRawFd for ArmMotor {
    fn as_raw_fd(&self) -> RawFd {
        self.fd
    }
}

impl ArmMotor {
    pub fn from_arm_motor_ref<'a, const R: usize, const W: usize>(
        motor_ref: ArmMotorRef<'a, R, W>,
    ) -> Option<Self> {
        use crate::motor_backend::MotorBackend;
        match motor_ref.r {
            MotorBackend::Fourier { motor, .. } => Some(Self {
                idx: motor_ref.idx(),
                fd: motor.as_raw_fd(),
            }),
            MotorBackend::ZeroErr(_) => None,
        }
    }

    pub fn idx(&self) -> usize {
        self.idx
    }
}
