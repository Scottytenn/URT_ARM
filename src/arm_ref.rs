use crate::motor_backend::MotorBackend;

pub struct ArmMotorRef<'a, const R: usize, const W: usize> {
    pub(crate) r: &'a MotorBackend<R, W>,
    idx: usize,
}

impl<'a, const R: usize, const W: usize> ArmMotorRef<'a, R, W> {
    pub(crate) fn new(r: &'a MotorBackend<R, W>, idx: usize) -> Self {
        Self { r, idx }
    }

    pub fn idx(&self) -> usize {
        self.idx
    }
}
