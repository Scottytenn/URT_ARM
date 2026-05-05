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
    let mut arm = ArmBuilder::<5, 1024, 1024>::with_static_ips([
        Ipv4Addr::new(192, 168, 1, 30),
        Ipv4Addr::new(192, 168, 1, 31),
        Ipv4Addr::new(192, 168, 1, 32),
        Ipv4Addr::new(192, 168, 1, 33),
        Ipv4Addr::new(192, 168, 1, 35),
    ])
    .with_enc_to_real([
        360. / 80.9,
        360. / 80.9,
        360. / 101.,
        360. / 80.9,
        360. / 402000.,
    ])
    .with_required_json([false, false, false, false, true])
    .build()?;

    for motor in arm.motors() {
        ctx.add_process(Device::Motor(ArmMotor::from_arm_motor_ref(motor)))?;
    }

    const BASESTATION_IP: Ipv4Addr = Ipv4Addr::new(127, 0, 0, 2);
    //const BASESTATION_IP: Ipv4Addr = Ipv4Addr::new(192, 168, 1, 50);
    const ARM_PORT: u16 = 8080;

    let socket = std::net::UdpSocket::bind((BASESTATION_IP, ARM_PORT))?;

    //socket.connect((BASESTATION_IP, ARM_PORT));

    let socket_fd = socket.as_raw_fd();

    let sock = ctx.with_io_ctx(|ring| {
        arm.check_enable(ring)?;
        Ok::<_, DynErr>(Sock::new(socket, &mut 0, ring)?)
    })?;

    let enable_cmd = amber_aios::cmds::set_requested_state::<1>(amber_aios::AxisState::Enable);

    ctx.add_process(Device::Socket(sock))?;

    let mut write_buf = [0; 1024];

    loop {
        if let Some(ev) = ctx.step() {
            match ev {
                Event::Io(IoEvent {
                    dev,
                    result,
                    userdata,
                    ..
                }) => match result {
                    Ok(res) => match dev {
                        Device::Motor(dev) => {
                            let user = userdata >> 32;

                            if (user & 1) > 0 {
                                continue;
                            }
                            let len = res.result as usize;

                            let idx = dev.idx();

                            let res: amber_aios::CVP = unsafe {
                                let bytes = &arm.motor_unchecked(idx).read_buf()[..len];

                                if !arm.state().enabled[idx] {
                                    if let Ok(amber_aios::RequestedState { current_state: 8 }) =
                                        amber_aios::cmds::GetRequestedState::parse_return(bytes)
                                    {
                                        let enable = &mut arm.state_mut().enabled[idx];
                                        *enable = true;

                                        let vel = arm.state().input_vel[idx];
                                        ctx.with_io_ctx(|ring| {
                                            arm.set_motor_velocity(idx, vel, ring)
                                        })?;
                                    } else {
                                        //retry to enable the motor
                                        ctx.with_io_ctx(|ring| unsafe {
                                            arm.send_cmd_to_motor(&enable_cmd, idx, ring)
                                        })?;
                                    }
                                    continue;
                                }

                                match arm.parse_cvp(idx, bytes) {
                                    Ok(parsed) => parsed,
                                    Err(e) => {
                                        let idx = dev.idx();

                                        let vel = arm.state().input_vel[idx];
                                        ctx.with_io_ctx(|ring| {
                                            arm.set_motor_velocity(idx, vel, ring)
                                        })?;
                                        continue;
                                    }
                                }
                            };
                            println!("{res:?}");

                            let out = &mut arm.state_mut().motor_out[idx];
                            *out = res.into();

                            let vel = arm.state().input_vel[idx];
                            ctx.with_io_ctx(|ring| arm.set_motor_velocity(idx, vel, ring))?;

                            let snap = arm.snapshot(0);

                            if let Ok(bytes) = serialize(snap, &mut write_buf) {
                                let w = io_uring::opcode::Write::new(
                                    io_uring::types::Fd(socket_fd),
                                    bytes.as_ptr(),
                                    bytes.len() as _,
                                )
                                .build();
                                unsafe {
                                    ctx.submission_queue().push(&w).unwrap();
                                    ctx.submit()?;
                                }
                            }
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

                                    const SCALE: f64 = 15.;

                                    const THRESH: i32 = 2000;

                                    let y_val = if ctrl.joy_y > THRESH {
                                        SCALE
                                    } else if ctrl.joy_y < -THRESH {
                                        -SCALE
                                    } else {
                                        0.
                                    };

                                    let x_val = if ctrl.joy_x > THRESH {
                                        SCALE
                                    } else if ctrl.joy_x < -THRESH {
                                        -SCALE
                                    } else {
                                        0.
                                    };

                                    let z_val = if ctrl.joy_z > 200 {
                                        SCALE
                                    } else if ctrl.joy_z < 55 {
                                        -SCALE
                                    } else {
                                        0.
                                    };

                                    match side {
                                        ArmSide::LEFT => {
                                            //input[2] = y_val;
                                            input[0] = x_val;
                                        }
                                        ArmSide::RIGHT => {
                                            input[1] = y_val;
                                            //input[3] = x_val;
                                            //input[4] = z_val;
                                        }
                                    }
                                }
                            }
                        }
                    },
                    Err(e) if matches!(-e, libc::ECANCELED) => (),
                    Err(e) if matches!(-e, libc::ETIME) => match dev {
                        Device::Motor(dev) => {
                            let user = userdata >> 32;

                            if (user & 1) > 0 {
                                println!("timed out on writer");
                                continue;
                            }
                            let idx = dev.idx();
                            println!("process timed out on motor {idx}, reattempting");

                            let enabled = &mut arm.state_mut().enabled[idx];
                            *enabled = false;

                            let vel = arm.state().input_vel[idx];
                            ctx.with_io_ctx(|ring| arm.set_motor_velocity(idx, vel, ring))?;
                        }
                        _ => (),
                    },
                    Err(e) => panic!("err: {e}"),
                },
                _ => (),
            }
        }
    }
}

fn serialize<'a, const N: usize, U>(
    val: U,
    buf: &'a mut [u8; N],
) -> Result<&'a [u8], protobuf::Error>
where
    U: protobuf::Message,
{
    let msg: U = val.into();

    let mut writer = sized_writer::SizedWriter::new(buf);
    msg.write_to_writer(&mut writer)?;
    let out = writer.finish_sized();
    Ok(out)
}
