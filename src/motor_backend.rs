use amber_aios::AiosMotor;

pub enum MotorBackend<const R: usize, const W: usize> {
    Fourier {
        motor: AiosMotor<R, W>,
        require_json: bool,
    },
    /// the actual current state of the motor is represented in the ecat state machine
    ZeroErr(usize),
}
