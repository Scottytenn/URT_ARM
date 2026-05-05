use crate::arm_config::ArmConfig;
use crate::arm_ref::ArmMotorRef;
use crate::arm_state::ArmControlMode;
use crate::arm_state::CalibrationState;
use crate::arm_state::{ArmState, PresetPosition};
use crate::DynErr;
use io_uring::IoUring;
use udev_iouring_device_ctx::io_uring;

use crate::motor_backend::MotorBackend;

pub struct Arm<const N: usize, const R: usize, const W: usize> {
    motors: [MotorBackend<R, W>; N],
    state: ArmState<N>,
    config: ArmConfig<N>,
}

impl<const N: usize, const R: usize, const W: usize> Arm<N, R, W> {
    pub(crate) fn new(motors: [MotorBackend<R, W>; N], config: ArmConfig<N>) -> Self {
        let state = Default::default();

        Self {
            motors,
            config,
            state,
        }
    }

    pub fn request_motor_cvp(&mut self, idx: usize, ring: &mut IoUring) -> Result<(), DynErr> {
        let motor = unsafe { self.motors.get_unchecked_mut(idx) };

        let cvp_json = amber_aios::cmds::cvp::<1>();
        let cvp = amber_aios::cmds::binary::get_cvp();

        let send_recv = match motor {
            MotorBackend::Fourier {
                motor,
                require_json: true,
            } => crate::msg::setup_send_recv(
                motor,
                &cvp_json,
                &self.config.recv_timeout,
                &self.config.send_timeout,
                0,
            ),
            MotorBackend::Fourier {
                motor,
                require_json: false,
            } => crate::msg::setup_send_recv(
                motor,
                &cvp,
                &self.config.recv_timeout,
                &self.config.send_timeout,
                0,
            ),
            MotorBackend::ZeroErr(_) => return Ok(()),
        };

        send_recv.queue(&mut ring.submission())?;
        ring.submit()?;

        Ok(())
    }

    pub fn clear_preset_positions(&mut self) {
        self.state.goto_preset_positions = None;
    }

    /// NOTE: these are set as angles.
    pub fn goto_positions(&mut self, angles: [f64; N]) {
        let mapped =
            std::array::from_fn(|id| PresetPosition::new(angles[id] / self.config.enc_to_real[id]));
        self.state.goto_preset_positions = Some(mapped);
    }

    pub fn preset_motor_position(
        &mut self,
        idx: usize,
        ring: &mut IoUring,
    ) -> Result<bool, Box<dyn std::error::Error>> {
        if !self.reached_preset_pose() {
            if let Some(preset) = &self.state.goto_preset_positions {
                let position = preset[idx].position;

                const MAX_VEL: f64 = 20.;
                const MIN_VEL: f64 = 10.;

                //const MAX_VELOCIY

                let dist = self.state.motor_out[idx].rotation().abs() - position.abs();

                const SCALE: f64 = 4.;
                let v = (dist / SCALE).clamp(MIN_VEL, MAX_VEL);

                let vel = if self.state.motor_out[idx].rotation() < position {
                    v
                } else {
                    -v
                };
                self.set_motor_velocity(idx, vel, ring)?;

                return Ok(true);
            }
        }
        Ok(false)
    }

    /// NOTE: clears preset position
    pub fn reached_preset_pose(&mut self) -> bool {
        if let Some(preset) = &self.state.goto_preset_positions {
            let motor_out = self.state.motor_out;

            for i in 0..N {
                if (preset[i].position - motor_out[i].rotation()).abs()
                    > self.config.operational_tolerance
                {
                    return false;
                }
            }

            self.clear_preset_positions();
            return true;
        }
        false
    }

    pub fn set_motor_velocity(
        &mut self,
        idx: usize,
        velocity: f64,
        ring: &mut IoUring,
    ) -> Result<(), DynErr> {
        let motor = unsafe { self.motors.get_unchecked_mut(idx) };

        let min_vel = self.config.min_operating_velocities[idx];

        let tolerance = self.config.operational_tolerance;

        let velocity = if velocity.abs() < tolerance {
            0.
        } else if velocity.abs() < min_vel.abs() {
            let a = velocity.signum() * min_vel;
            a
        } else {
            velocity
        };

        let velocity = velocity / self.config.enc_to_real[idx];
        const FEED_FORWARD_CURRENT: f64 = 0.;
        let ff = FEED_FORWARD_CURRENT;

        let set_vel_json = amber_aios::cmds::set_velocity::<1>(velocity, ff);
        let set_vel = amber_aios::cmds::binary::set_input_velocity(velocity as _, ff as _);

        let send_recv = match motor {
            MotorBackend::Fourier {
                motor,
                require_json: true,
            } => crate::msg::setup_send_recv(
                motor,
                &set_vel_json,
                &self.config.recv_timeout,
                &self.config.send_timeout,
                0,
            ),
            MotorBackend::Fourier {
                motor,
                require_json: false,
            } => crate::msg::setup_send_recv(
                motor,
                &set_vel,
                &self.config.recv_timeout,
                &self.config.send_timeout,
                0,
            ),
            MotorBackend::ZeroErr(_) => return Ok(()),
        };

        send_recv.queue(&mut ring.submission())?;
        ring.submit()?;

        Ok(())
    }

    pub fn parse_cvp(
        &self,
        idx: usize,
        bytes: &[u8],
    ) -> Result<Option<amber_aios::CVP>, amber_aios::Err> {
        use amber_aios::cmds::Command;

        let amber_aios::CVP {
            position,
            velocity,
            current,
        } = match &self.motors[idx] {
            MotorBackend::Fourier {
                require_json: true, ..
            } => amber_aios::cmds::GetCVP::parse_return(bytes)?.data,
            MotorBackend::Fourier {
                require_json: false,
                ..
            } => {
                use amber_aios::cmds::binary::BinaryCommand;
                amber_aios::cmds::binary::BinGetCVP::parse_return(bytes)?.into()
            }
            MotorBackend::ZeroErr(_) => {
                return Ok(None);
            }
        };

        let mapping = self.config.enc_to_real[idx];

        let position = position * mapping;
        let velocity = velocity * mapping;

        Ok(Some(amber_aios::CVP {
            position,
            velocity,
            current,
        }))
    }

    pub fn snapshot(&self, ee_vel: i32) -> shared_output::arm::Arm {
        let mut out = shared_output::arm::Arm::new();

        out.motor_1 = protobuf::MessageField(
            self.state
                .motor_out
                .get(0)
                .map(|out| Box::new((*out).into())),
        );

        out.motor_2 = protobuf::MessageField(
            self.state
                .motor_out
                .get(1)
                .map(|out| Box::new((*out).into())),
        );

        out.motor_3 = protobuf::MessageField(
            self.state
                .motor_out
                .get(2)
                .map(|out| Box::new((*out).into())),
        );

        out.motor_4 = protobuf::MessageField(
            self.state
                .motor_out
                .get(3)
                .map(|out| Box::new((*out).into())),
        );

        out.motor_5 = protobuf::MessageField(
            self.state
                .motor_out
                .get(4)
                .map(|out| Box::new((*out).into())),
        );
        out.ee_vel = ee_vel;

        out
    }

    pub fn config(&self) -> &ArmConfig<N> {
        &self.config
    }

    pub fn motors<'a>(&'a self) -> impl Iterator<Item = ArmMotorRef<'a, R, W>> + 'a {
        self.into_iter()
    }

    pub fn motor(&self, idx: usize) -> Option<&MotorBackend<R, W>> {
        self.motors.get(idx)
    }

    pub unsafe fn motor_unchecked(&self, idx: usize) -> &MotorBackend<R, W> {
        self.motors.get_unchecked(idx)
    }

    pub unsafe fn motor_unchecked_mut(&mut self, idx: usize) -> &mut MotorBackend<R, W> {
        self.motors.get_unchecked_mut(idx)
    }

    pub unsafe fn send_cmds<'a, T, C: amber_aios::cmds::SerializableCommand<'a>>(
        &mut self,
        vals: &[T; N],
        mut f: impl FnMut(&T) -> C,
        ring: &mut IoUring,
    ) -> Result<(), DynErr> {
        for i in 0..N {
            let val = vals.get_unchecked(i);
            let cmd = f(val);
            self.send_cmd_to_motor(&cmd, i, ring)?;
        }
        Ok(())
    }

    pub fn get_cvps(&mut self, ring: &mut IoUring) -> Result<(), DynErr> {
        unsafe { self.send_cmds_empty(|| amber_aios::cmds::binary::get_cvp(), ring) }
    }

    pub fn set_velocities(
        &mut self,
        velocities: &[f64; N],
        ring: &mut IoUring,
    ) -> Result<(), DynErr> {
        unsafe {
            self.send_cmds(
                velocities,
                |vel| amber_aios::cmds::binary::set_input_velocity(*vel as _, 0.),
                ring,
            )
        }
    }

    pub fn set_torques(&mut self, torques: &[f64; N], ring: &mut IoUring) -> Result<(), DynErr> {
        unsafe {
            self.send_cmds(
                torques,
                |torque| amber_aios::cmds::binary::set_input_torque(*torque as _),
                ring,
            )
        }
    }

    pub unsafe fn send_cmds_empty<'a, C: amber_aios::cmds::SerializableCommand<'a>>(
        &mut self,
        mut f: impl FnMut() -> C,
        ring: &mut IoUring,
    ) -> Result<(), DynErr> {
        self.send_cmds(&[(); N], |_| f(), ring)
    }

    pub unsafe fn send_cmd_to_motor<'a, C: amber_aios::cmds::SerializableCommand<'a>>(
        &mut self,
        cmd: &C,
        idx: usize,
        ring: &mut IoUring,
    ) -> Result<(), DynErr> {
        let MotorBackend::Fourier { motor, .. } = (unsafe { self.motors.get_unchecked_mut(idx) })
        else {
            return Ok(());
        };

        let send_recv = crate::msg::setup_send_recv(
            motor,
            cmd,
            &self.config.recv_timeout,
            &self.config.send_timeout,
            0,
        );

        send_recv.queue(&mut ring.submission())?;
        ring.submit()?;

        Ok(())
    }

    pub fn set_axis_states(
        &mut self,
        state: amber_aios::AxisState,
        ring: &mut IoUring,
    ) -> Result<(), DynErr> {
        unsafe { self.send_cmds_empty(|| amber_aios::cmds::set_requested_state::<1>(state), ring) }
    }

    pub fn check_enable(&mut self, ring: &mut IoUring) -> Result<(), DynErr> {
        unsafe { self.send_cmds_empty(|| amber_aios::cmds::get_requested_state::<1>(), ring) }
    }

    pub fn enable(&mut self, ring: &mut IoUring) -> Result<(), DynErr> {
        self.set_axis_states(amber_aios::AxisState::Enable, ring)
    }

    pub fn disable(&mut self, ring: &mut IoUring) -> Result<(), DynErr> {
        self.set_axis_states(amber_aios::AxisState::Idle, ring)
    }

    pub fn shutdown(&mut self, ring: &mut IoUring) -> Result<(), DynErr> {
        self.set_velocities(&[0.; N], ring)?;
        self.disable(ring)?;
        Ok(())
    }

    pub fn encoders_ready(&mut self, ring: &mut IoUring) -> Result<(), DynErr> {
        unsafe { self.send_cmds_empty(|| amber_aios::cmds::encoder_is_ready::<1>(), ring) }
    }
    //NOTE: when sending data back over could wait until we get CVP for each motor then return that
    //whole thing to graph it

    pub fn state_mut(&mut self) -> &mut ArmState<N> {
        &mut self.state
    }

    pub fn state(&self) -> &ArmState<N> {
        &self.state
    }

    pub fn jacobian(&self, joint_angles: &[f64; N]) -> crate::math::Jacobian<N> {
        crate::math::Jacobian::from_joint_angles(joint_angles, &self.config)
    }

    pub fn calibrate(&mut self) {
        self.state.calibration = CalibrationState::Calibrated;
        todo!()
    }

    pub fn set_control_mode(&mut self, control_mode: ArmControlMode) {
        self.state.control_mode = control_mode;
    }
}

impl<const N: usize, const R: usize, const W: usize> Drop for Arm<N, R, W> {
    fn drop(&mut self) {
        for motor in &mut self.motors {
            match motor {
                MotorBackend::Fourier { motor, .. } => {
                    let _ = motor.disable::<1>();
                }
                MotorBackend::ZeroErr(_) => (),
            }
        }
    }
}

use nalgebra::base::allocator::Allocator as NAlloc;
use nalgebra::{Const, DefaultAllocator, DimMin, DimSub, ToTypenum};

impl<const N: usize, const R: usize, const W: usize> Arm<N, R, W>
where
    Const<N>: ToTypenum,
    Const<6>: DimMin<Const<N>>,
    <Const<6> as DimMin<Const<N>>>::Output: DimSub<Const<1>>,

    DefaultAllocator: NAlloc<f64, <<Const<6> as DimMin<Const<N>>>::Output as DimSub<Const<1>>>::Output>
        + NAlloc<f64, <Const<6> as DimMin<Const<N>>>::Output, Const<N>>
        + NAlloc<f64, Const<6>, <Const<6> as DimMin<Const<N>>>::Output>
        + NAlloc<f64, <Const<6> as DimMin<Const<N>>>::Output>,
{
    pub fn inv_jacobian(&self, joint_angles: &[f64; N]) -> crate::math::InvJacobian<N> {
        let j = self.jacobian(joint_angles);
        j.inv(self.config.epsilon)
    }

    pub fn ik(&mut self, to_velocities: [f64; 6]) -> [f64; N] {
        let (fk, ik) = match (
            self.state.jacobian.as_ref(),
            self.state.inv_jacobian.as_ref(),
        ) {
            (Some(fk), Some(ik)) => (fk, ik),
            (Some(fk), None) => {
                let ik = fk.inv(self.config.epsilon);
                self.state.inv_jacobian = Some(ik);
                (fk, self.state.inv_jacobian.as_ref().unwrap())
            }
            _ => {
                //FIXME: we can get the joint angles after storing the CVP from when we're
                //interfacing with the arm,
                //but we just dont store that here atm.
                //then we can get fk and ik from that ..
                todo!()
            }
        };

        let end_effector_pose = fk.end_effector_pose();

        let [x, y, z, r, s, t] = to_velocities;
        let pose = nalgebra::SVector::<f64, 6>::new(x, y, z, r, s, t);

        let delta_x = pose - end_effector_pose;

        let x_vel = delta_x * self.state.speed.as_scalar();

        let q = ik.mtx() * x_vel;

        q.into()
    }
}
