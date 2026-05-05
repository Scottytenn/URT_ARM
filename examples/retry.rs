type DynErr = Box<dyn std::error::Error>;
use amber_aios::cmds::SerializableCommand;
use arm::arm_builder::ArmBuilder;
use arm::arm_proc::ArmMotor;
use std::net::Ipv4Addr;
use udev_iouring_device_ctx::{io_uring::types::Timespec, CtxBuilder, Event, IoEvent};

// this just polls the arms CVP as quick as it possibly can
fn main() -> Result<(), DynErr> {
    let mut ctx = CtxBuilder::new(16)?
        .match_subsystems([""].iter())?
        .build()?;
    let mut arm = ArmBuilder::<1, 1024, 1024>::with_static_ips([
        Ipv4Addr::new(192, 168, 1, 30),
        /*
        Ipv4Addr::new(192, 168, 1, 31),
        Ipv4Addr::new(192, 168, 1, 32),
        Ipv4Addr::new(192, 168, 1, 33),
        */
        //Ipv4Addr::new(192, 168, 1, 34),
        //Ipv4Addr::new(192, 168, 1, 35),
    ])
    .build()?;

    for motor in arm.motors() {
        ctx.add_process(ArmMotor::from_arm_motor_ref(motor))?;
    }

    ctx.with_io_ctx(|ring| arm.check_enable(ring))?;

    let enable_cmd = amber_aios::cmds::set_requested_state::<1>(amber_aios::AxisState::Enable);

    loop {
        if let Some(ev) = ctx.step() {
            match ev {
                Event::Io(IoEvent {
                    dev,
                    result,
                    userdata,
                    ..
                }) => match result {
                    Ok(res) => {
                        let len = res.result as usize;
                        let user = userdata >> 32;

                        if (user & 1) > 0 {
                            continue;
                        }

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
                                    let cmd = amber_aios::cmds::binary::set_input_velocity(
                                        vel as f32, 0.,
                                    );

                                    ctx.with_io_ctx(|ring| unsafe {
                                        arm.send_cmd_to_motor(&cmd, idx, ring)
                                    })?;
                                } else {
                                    //retry to enable the motor
                                    ctx.with_io_ctx(|ring| unsafe {
                                        arm.send_cmd_to_motor(&enable_cmd, idx, ring)
                                    })?;
                                }
                                continue;
                            }

                            match amber_aios::cmds::binary::BinGetCVP::parse_return(bytes) {
                                Ok(parsed) => parsed.into(),
                                Err(e) => {
                                    let idx = dev.idx();
                                    let cmd = amber_aios::cmds::binary::get_cvp();
                                    ctx.with_io_ctx(|ring| unsafe {
                                        arm.send_cmd_to_motor(&cmd, idx, ring)
                                    })?;
                                    continue;
                                }
                            }
                        };

                        let cmd = amber_aios::cmds::binary::get_cvp();

                        ctx.with_io_ctx(|ring| unsafe { arm.send_cmd_to_motor(&cmd, idx, ring) })?;
                        println!("{idx}: {res:?}");
                        //println!("input from {idx}");
                    }
                    Err(e) if matches!(-e, libc::ECANCELED) => (),
                    Err(e) if matches!(-e, libc::ETIME) => {
                        let user = userdata >> 32;

                        if (user & 1) > 0 {
                            println!("timed out on writer");
                            continue;
                        }

                        //for some reason, motor 31 likes to send like 5-50 CVPs
                        //then gives up and times out
                        let idx = dev.idx();
                        println!("process timed out on motor {idx:?}, reattempting");

                        let cmd = amber_aios::cmds::binary::get_cvp();

                        ctx.with_io_ctx(|ring| unsafe { arm.send_cmd_to_motor(&cmd, idx, ring) })?;
                    }
                    Err(e) => panic!("err: {e}"),
                },
                //Event::Device(DeviceEvent::Added(added)) => {
                Event::Device(d) => {
                    println!("dev: {d:?}");
                }
            }
        }
    }
}
