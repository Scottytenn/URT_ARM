use crate::motor_backend::MotorBackend;
use amber_aios::AiosMotor;
use io_uring::types::Timespec;
use std::net::Ipv4Addr;
use udev_iouring_device_ctx::io_uring;

#[derive(Default)]
enum DiscoverMethod<const N: usize> {
    Static([StaticLocation; N]),
    #[default]
    Discover,
}

pub enum StaticLocation {
    /// (addr, require_json)
    Ip(Ipv4Addr, bool),
    Ethercat(usize),
}

use crate::arm_config::ArmConfig;

#[derive(Default)]
pub struct ArmBuilder<const N: usize, const R: usize, const W: usize> {
    discover_method: DiscoverMethod<N>,
    config: Option<ArmConfig<N>>,
}

use crate::arm::Arm;
use crate::DynErr;

impl<const N: usize, const R: usize, const W: usize> ArmBuilder<N, R, W> {
    pub fn with_static(ips: [StaticLocation; N]) -> ArmBuilder<N, R, W> {
        ArmBuilder {
            discover_method: DiscoverMethod::Static(ips),
            ..Default::default()
        }
    }

    pub fn with_discovery() -> Self {
        Default::default()
    }

    pub fn with_enc_to_real(mut self, mapping: [f64; N]) -> Self {
        if let Some(cfg) = self.config.as_mut() {
            cfg.enc_to_real = mapping;
        } else {
            let mut config = ArmConfig::default();
            config.enc_to_real = mapping;
            self.config = Some(config);
        }
        self
    }

    pub fn with_additional_delay(mut self, timespec: Timespec) -> Self {
        if let Some(cfg) = self.config.as_mut() {
            cfg.additional_delay = Some(timespec);
        } else {
            let mut config = ArmConfig::default();
            config.additional_delay = Some(timespec);
            self.config = Some(config);
        }
        self
    }

    pub fn with_operational_tolerance(mut self, tolerance: f64) -> Self {
        if let Some(cfg) = self.config.as_mut() {
            cfg.operational_tolerance = tolerance;
        } else {
            let mut config = ArmConfig::default();
            config.operational_tolerance = tolerance;
            self.config = Some(config);
        }
        self
    }

    pub fn with_min_operating_velocities(mut self, velocities: [f64; N]) -> Self {
        if let Some(cfg) = self.config.as_mut() {
            cfg.min_operating_velocities = velocities;
        } else {
            let mut config = ArmConfig::default();
            config.min_operating_velocities = velocities;
            self.config = Some(config);
        }
        self
    }

    pub fn with_min_operating_velocity(self, velocity: f64) -> Self {
        let vels = [velocity; N];
        self.with_min_operating_velocities(vels)
    }

    pub fn build(self) -> Result<crate::arm::Arm<N, R, W>, DynErr> {
        let motors = match self.discover_method {
            DiscoverMethod::Static(locations) => {
                let motors = locations
                    .into_iter()
                    .map(|l| match l {
                        StaticLocation::Ip(ip, require_json) => Ok(MotorBackend::Fourier {
                            motor: AiosMotor::from_addr(ip)?,
                            require_json,
                        }),
                        StaticLocation::Ethercat(idx) => Ok(MotorBackend::ZeroErr(idx)),
                    })
                    .collect::<Result<Vec<_>, amber_aios::Err>>()?;
                //SAFETY: we know that the sizes will be the same if we dont err
                unsafe { motors.try_into().unwrap_unchecked() }
            }
            DiscoverMethod::Discover => {
                todo!()
                //TODO: use network_discovery here
            }
        };

        let config = self.config.unwrap_or_default();

        Ok(Arm::new(motors, config))
    }
}
