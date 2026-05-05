use arm::arm_control::{arm_control::Side as ArmSide, ArmControl};
use protobuf::Message;

type DynErr = Box<dyn std::error::Error>;
use amber_aios::cmds::SerializableCommand;
use arm::arm_builder::ArmBuilder;
use arm::arm_proc::ArmMotor;
use std::net::Ipv4Addr;
use udev_iouring_device_ctx::{io_uring, CtxBuilder, Event, IoEvent};

enum Device {
    Socket(Sock),
    Motor(ArmMotor),
}

use std::os::fd::{AsRawFd, RawFd};

impl AsRawFd for Device {
    fn as_raw_fd(&self) -> RawFd {
        match self {
            Self::Socket(sock) => sock.socket.as_raw_fd(),
            Self::Motor(m) => m.as_raw_fd(),
        }
    }
}

struct Sock {
    socket: std::net::UdpSocket,
    buf: io_uring::types::BufRing,
}

impl Sock {
    fn new(
        socket: std::net::UdpSocket,
        idx: &mut u16,
        ring: &mut io_uring::IoUring,
    ) -> Result<Self, DynErr> {
        use io_uring::types::Fd;

        let mut buf = io_uring::types::BufRing::new(1024, 1024, *idx)
            .map_err(|e| std::io::Error::from_raw_os_error(e))?;

        buf.init();
        ring.submitter().register_buffer_ring(&buf)?;
        buf.init_buffers();

        let fd = socket.as_raw_fd();

        let read_multi = io_uring::opcode::RecvMulti::new(Fd(fd), buf.bgid())
            .build()
            .user_data(fd as _);

        unsafe {
            ring.submission().push(&read_multi)?;
        }

        ring.submitter().submit()?;

        *idx += 1;

        Ok(Self { socket, buf })
    }
}

//this controls the arm motors by updating the input velocity whenever we get a ping back from the
//motor right after we enable all of the statically assigned ip addresses
//
//for control, this only has 3 options: move forward at a certain velocity, move backward at a
//certain velocity, and dont move (for each of the motors). This also does not look at any of the
//button inputs from the controller which could be used to change control state , control space etc
//
// this only controls 2 motors (as that was the amt that was working when writing this), but can easily be scaled to more
//
// NOTE: this also requires the simple base-station-control example to be running in order to work.
fn main() -> Result<(), DynErr> {
    let mut ctx = CtxBuilder::new(16)?.build()?;
    let mut arm = ArmBuilder::<2, 1024, 1024>::with_static_ips([
        Ipv4Addr::new(192, 168, 1, 30),
        Ipv4Addr::new(192, 168, 1, 31),
    ])
    .build()?;

    for motor in arm.motors() {
        ctx.add_process(Device::Motor(ArmMotor::from_arm_motor_ref(motor)))?;
    }

    let base_ip = Ipv4Addr::new(127, 0, 0, 2);
    const ARM_PORT: u16 = 8080;

    let socket = std::net::UdpSocket::bind((base_ip, ARM_PORT))?;

    let sock = ctx.with_io_ctx(|ring| {
        arm.enable(ring)?;
        Ok::<_, DynErr>(Sock::new(socket, &mut 0, ring)?)
    })?;

    ctx.add_process(Device::Socket(sock))?;

    loop {
        if let Some(ev) = ctx.step() {
            match ev {
                Event::Io(IoEvent { dev, result, .. }) => match result {
                    Ok(res) => match dev {
                        Device::Motor(dev) => {
                            let len = res.result as usize;

                            let idx = dev.idx();

                            let res: amber_aios::CVP = unsafe {
                                let bytes = &arm.motor_unchecked(idx).read_buf()[..len];
                                amber_aios::cmds::binary::BinGetCVP::parse_return(bytes)
                                    .unwrap()
                                    .into()
                            };
                            println!("{res:?}");

                            let output = &mut arm.state_mut().motor_out[idx];
                            *output = res.into();

                            let motor_vel = res.velocity;
                            let pid = &mut arm.state_mut().pids[idx];

                            // FIXME: do something with this pid velocity.
                            let pid_velocity = pid.process_output(motor_vel);

                            let vel = arm.state().input_vel[idx];

                            let cmd = amber_aios::cmds::binary::set_input_velocity(vel as f32, 0.);

                            ctx.with_io_ctx(|ring| unsafe {
                                arm.send_cmd_to_motor(&cmd, idx, ring)
                            })?;
                        }
                        Device::Socket(Sock { buf, .. }) => {
                            unsafe { buf.advance(1) };
                            let len = res.result as usize;

                            if let Some(id) = buf.buffer_id_from_cqe_flags(res.flags) {
                                let buf = unsafe { buf.read_buffer(id) };
                                let read_buf = &buf[..len];

                                if let Ok(ctrl) = ArmControl::parse_from_bytes(read_buf) {
                                    let side = match ctrl.side.enum_value() {
                                        Ok(e) => e,
                                        _ => continue,
                                    };

                                    let input = &mut arm.state_mut().input_vel;

                                    const SCALE: f64 = 1.;

                                    let val = if ctrl.joy_y > 3500 {
                                        SCALE
                                    } else if ctrl.joy_y < -3500 {
                                        -SCALE
                                    } else {
                                        0.
                                    };

                                    match side {
                                        ArmSide::LEFT => {
                                            input[0] = val;
                                            arm.state_mut().pids[0].update_input(val);
                                            //pids[0].update_input(val);
                                        }
                                        ArmSide::RIGHT => {
                                            input[1] = val;
                                            arm.state_mut().pids[1].update_input(val);
                                        }
                                    }
                                }
                            }
                        }
                    },
                    Err(e) if matches!(-e, libc::ECANCELED) => (),
                    Err(e) if matches!(-e, libc::ETIME) => {
                        match dev {
                            Device::Motor(dev) => {
                                //for some reason, motor 31 likes to send like 5-50 CVPs
                                //then gives up and times out
                                println!("process timed out, reattempting");
                                let idx = dev.idx();

                                let cmd = amber_aios::cmds::binary::get_cvp();

                                ctx.with_io_ctx(|ring| unsafe {
                                    arm.send_cmd_to_motor(&cmd, idx, ring)
                                })?;
                            }
                            _ => (),
                        }
                    }
                    Err(e) => panic!("err: {e}"),
                },
                _ => (),
            }
        }
    }
}
