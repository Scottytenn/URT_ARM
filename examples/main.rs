use amber_aios::cmds::SerializableCommand;
use amber_aios::cmds::get_controller_config;
use arm::arm_control::{arm_control::Side as ArmSide, ArmControl};
use protobuf::Message;

use std::time::Instant;

use shared_input::drive_cmd::{DriveControl, drive_control::DriveMode};
use shared_output::drive::{DriveMode as OutDriveMode, PivotSteer};
use protobuf::{EnumOrUnknown, Enum};
use std::net::{Ipv4Addr, UdpSocket};
use std::sync::Arc;

const BASE_PORT: u16 = 8094;
const BASE_ADDR: Ipv4Addr = Ipv4Addr::new(192, 168, 1, 49);

const MAX_POS: i32 = 2<<18;

const j3_idx: usize = 4;
const j4_idx: usize = 5;

const FR_IDX: usize = 0;
const BR_IDX: usize = 1;
const BL_IDX: usize = 2;
const FL_IDX: usize = 3;

const FR_OFFSET: i32 = 258;
const FL_OFFSET: i32 = 246;
const BL_OFFSET: i32 = 40;
const BR_OFFSET: i32 = 219;

fn pos_to_angle(pos: i32) -> i32 {
    ((pos%MAX_POS) as f32/MAX_POS as f32 *360.) as _
}

#[derive(Debug, Clone)]
enum DriveGlobalState {
    Drive {angle: i32},
    Crab {angle: i32},
    Turn,
    Sideways,
    SharpTurn {angle: i32},
}

impl Default for DriveGlobalState {
    fn default () -> Self {
        DriveGlobalState::Drive{angle: 0}
    }
}

enum Control {
    TaskSpace,
    JointSpace,
}

#[derive(Default)]
struct Ramping {
    time_gap: i32,
    cur_time_delta: i32,
}

impl Ramping {
    fn new() -> Self {
        Self {
            time_gap: 70,
            cur_time_delta: 0,
        }
    }
}

impl DriveGlobalState {
    fn update(&mut self, ctrl: &DriveControl) {
        let pos_x = ctrl.ctrl_x;
        let pos_y = ctrl.ctrl_y * -1;
        let mut angle: i32 = (pos_y as f32/pos_x as f32).atan().to_degrees() as i32;
        if ctrl.throttle > 0 {
            if ctrl.ctrl_x > 0 {
                angle = 90 - angle;
            } else {
                angle = -90 - angle;
            }
        } else {
            if ctrl.ctrl_x > 0 {
                angle = 90 - angle;
            } else {
                angle = -90 - angle;
            }
        }

        let THRESHOLD_JOYCON: i32 = 2000;
        let MAX_JOYCON: i32 = 32768;
        let SCALE: f32 = if pos_x.abs() < THRESHOLD_JOYCON {
            0.0
        } else {
            (pos_x.pow(2) as f32 + pos_y.pow(2) as f32).sqrt()/ MAX_JOYCON as f32
        };
        angle = (angle as f32 * SCALE) as i32;
        const THRESHOLD: i32 = 90;
        if angle > THRESHOLD { angle = THRESHOLD; }
        if angle < -THRESHOLD { angle = -THRESHOLD; }

        let input_mode: DriveMode = DriveMode::from(ctrl.drive_mode.unwrap());
        *self = match input_mode {
            DriveMode::Drive => DriveGlobalState::Drive{angle: angle},
            DriveMode::Crab => DriveGlobalState::Crab{angle: angle},
            DriveMode::Sideways => DriveGlobalState::Sideways,
            DriveMode::Turn => DriveGlobalState::Turn,
            //DriveMode::SharpTurn => DriveGlobalState::SharpTurn{angle: angle},
            _ => DriveGlobalState::Drive{angle: angle},
        };
        //println!("mode: {:?}", self);
    }
    fn get_current_mode(&mut self) -> i32 {
        match self {
            DriveGlobalState::Drive{angle: _} => OutDriveMode::Drive.value(),
            DriveGlobalState::Crab{angle: _} => OutDriveMode::Crab.value(),
            DriveGlobalState::Sideways => OutDriveMode::Sideways.value(),
            DriveGlobalState::Turn => OutDriveMode::Turn.value(),
            //DriveGlobalState::SharpTurn{angle: _} => OutDriveMode::SharpTurn.value(),
            _ => panic!("Unknown global state mode"),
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

use arm::{ArmBuilder, ArmMotor, StaticLocation};
use udev_iouring_device_ctx::{io_uring, io_uring_buf_ring, u_dev, CtxBuilder};

type DynErr = Box<dyn std::error::Error>;

mod dh_arm_model;
mod dh;
mod inverse_kinematics_solvers;
mod joint;
mod task_space_pid_controller;

use dh_arm_model::DHArmModel;
use dh::{DHRow, DHTable};
use joint::{Joint, JointType};
use task_space_pid_controller::TaskSpacePidController;
use crate::inverse_kinematics_solvers::UrtIkSolver;

use nalgebra::SVector;

const NUM_FRAMES: usize = 7;
const NUM_JOINTS: usize = 6;

use ecat::ethercrab;

const MAX_PDU_DATA: usize = ethercrab::PduStorage::element_size(1100);
const MAX_FRAMES: usize = 64;

static PDU_STORAGE: ethercrab::PduStorage<MAX_FRAMES, MAX_PDU_DATA> = ethercrab::PduStorage::new();

const ARM_CLOCK_UDATA: u64 = 0x1000;
const AUTO_TX_CLOCK_UDATA: u64 = 0x1001;

use rustdds::{
  io_uring::{
    dds::DDSCache,
    discovery::{Discovery2, UdpListeners},
    participant::Participant,
    rtps::MessageReceiver,
  },
  QosPolicies, TopicCache, TypeDesc, GUID,
};

use ros2_client::{
  io_uring::{Context, Node},
  ros2, NodeName, NodeOptions,
};

use serde::{Deserialize, Serialize};

#[derive(Default, Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Vector3 {
  pub x: f64,
  pub y: f64,
  pub z: f64,
}

#[derive(Default, Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Twist {
  pub linear: Vector3,
  pub angular: Vector3,
}

fn main() -> Result<(), DynErr> {
    println!("starting!");
    let mut last_time = Instant::now();
    let mut dt = 0.0;

    let mut global_state: DriveGlobalState = Default::default();

    let base_socket = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0))?;
    base_socket.connect((BASE_ADDR, BASE_PORT))?;
    base_socket.set_nonblocking(true)?;

    let table = DHTable::<NUM_FRAMES, NUM_JOINTS>::new([
        // Insert DH rows with joint_index
        DHRow::new(0.0, 0.0, 17.0, 0.0, false, Some(0)),   // joint 1
        DHRow::new(0.0, -90.0, 0.0, -90.0, false, Some(1)), // joint 2
        DHRow::new(25.0, 0.0, 0.0, 90.0, false, Some(2)),  // joint 3
        DHRow::new(0.0, 90.0, 38.0, 0.0, false, Some(3)),  // joint 4
        DHRow::new(0.0, -90.0, 0.0, 0.0, false, Some(4)),  // joint 5
        DHRow::new(0.0, 90.0, 15.0, 0.0, false, Some(5)),  // joint 6
        // Add end-effector fixed frame (no joint)
        DHRow::new(0.0, 0.0, 10.0, 0.0, true, None)
    ]);

    // Create joints
    // Create joints
    let joints = [
        Joint::new(JointType::Revolute, None, None), // joint 1
        Joint::new(JointType::Revolute, None, None), // joint 2
        Joint::new(JointType::Revolute, None, None), // joint 3
        Joint::new(JointType::Revolute, None, None), // joint 4
        Joint::new(JointType::Revolute, None, None), // joint 5
        Joint::new(JointType::Revolute, None, None), // joint 6
    ];

    let urt_ik_link_parameters = vec![
        9.0,  // l1
        34.0, // l2
        0.0,  // l3
        32.0, // l4
        15.0, // l5
    ];

    // Create Arm with default damping
    let mut dh_arm = DHArmModel::<NUM_FRAMES, NUM_JOINTS, UrtIkSolver>::new(
        table,
        joints,
        None, // Use default damping
        UrtIkSolver,
        urt_ik_link_parameters,
    );

    let mut controller = TaskSpacePidController::new(
        SVector::<f64, 6>::from([0.0, 0.0, 1.0, 0.0, 0.0, 0.0]), // kp
        SVector::<f64, 6>::from([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]), // ki
        SVector::<f64, 6>::from([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]), // kd
    );

    dh_arm.set_joint_positions(&[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);

    //setup_process_priority().unwrap();

    let udev = u_dev::Udev::new().unwrap();

    let mut idx = 1;

    let mut ctx = CtxBuilder::new(16, &udev).unwrap().build(&mut idx).unwrap();

    let mut arm = ArmBuilder::<_, 1024, 1024>::with_static([
        StaticLocation::Ip(Ipv4Addr::new(192, 168, 1, 30), true),
        StaticLocation::Ip(Ipv4Addr::new(192, 168, 1, 31), true),
        StaticLocation::Ethercat(0),
        StaticLocation::Ethercat(1),
        StaticLocation::Ip(Ipv4Addr::new(192, 168, 1, 32), true),
        StaticLocation::Ip(Ipv4Addr::new(192, 168, 1, 35), true),
    ])
    .with_enc_to_real([
        360. / 80.9,
        360. / 80.9,
        360. / 524288.,
        360. / 524288.,
        360. / 80.9,
        360. / 402000.,
    ])
    .build().unwrap();

    for motor in arm
        .motors()
        .filter_map(|motor| ArmMotor::from_arm_motor_ref(motor))
    {
        ctx.add_process(Device::Motor(motor)).unwrap();
    }

    use ecat::{PdoConfig, PdoMapping, PdoObject};
    let pdo_config = ecat::PdoConfig::new(
        // inputs
        [PdoMapping::new(
            0x1A00,
            const {
                &[
                    // status word
                    PdoObject::new::<u16>(0x6041, 0),
                    // actual position
                    PdoObject::new::<u32>(0x6064, 0),
                    // actual velocity
                    PdoObject::new::<u32>(0x606C, 0),
                    // actual torque
                    PdoObject::new::<u16>(0x6077, 0),
                ]
            },
        )],
        [
            // outputs
            PdoMapping::new(
                0x1600,
                const {
                    &[
                        // control word
                        PdoObject::new::<u16>(0x6040, 0),
                        // target velocity
                        PdoObject::new::<u32>(0x60FF, 0),
                        // op mode
                        PdoObject::new::<u8>(0x6060, 0),
                        // padding
                        PdoObject::new::<u8>(0, 0),
                    ]
                },
            ),
        ],
    );

    let mut ecat = ctx.with_io_ctx(|ring| {
        let (_tx, mut rx, pdu_loop) = PDU_STORAGE.try_split().expect("cannot split pdu");

        use ethercrab::MainDevice;

        let sock = ethercrab::std::RawSocketDesc::new("enp89s0").unwrap();

        let fd = sock.as_raw_fd();

        let mut ecat = Ecat::<_, _, 16, _, _, User>::new(
            MainDevice::new(
                pdu_loop,
                ethercrab::Timeouts::default(),
                ethercrab::MainDeviceConfig {
                    dc_static_sync_iterations: 1000,
                    ..Default::default()
                },
            ),
            sock,
            &pdo_config,
            io_uring::types::Timespec::new().sec(1),
            usize::MAX,
            rx,
            &mut idx,
            ring,
            move |id| encode_ecat_udata(id, fd, ecat::io::WRITE_MASK),
            move |id| encode_ecat_udata(id, fd, ecat::io::TIMEOUT_MASK),
        ).unwrap();

        ecat.start(ring).unwrap();
        Ok::<_, DynErr>(ecat)
    }).unwrap();

    const ARM_PORT: u16 = 8090;
    const DRIVE_PORT: u16 = 8091;

    let arm_socket = std::net::UdpSocket::bind((Ipv4Addr::UNSPECIFIED, ARM_PORT)).unwrap();
    let arm_socket_fd = arm_socket.as_raw_fd();

    let drive_socket = std::net::UdpSocket::bind((Ipv4Addr::UNSPECIFIED, DRIVE_PORT)).unwrap();
    let drive_socket_fd = drive_socket.as_raw_fd();

    let (arm_sock, drive_sock) = ctx.with_io_ctx(|ring| {
        arm.check_enable(ring).unwrap();
        let arm_sock = Sock::new(arm_socket, SockKind::Arm, &mut idx, ring).unwrap();
        let drive_sock = Sock::new(drive_socket, SockKind::Drivetrain, &mut idx, ring).unwrap();

        Ok::<_, DynErr>((arm_sock, drive_sock))
    }).unwrap();

    let enable_cmd = amber_aios::cmds::set_requested_state::<1>(amber_aios::AxisState::Enable);

    ctx.add_process(Device::Socket(arm_sock)).unwrap();
    ctx.add_process(Device::Socket(drive_sock)).unwrap();
    ecat.register_to_ctx(&mut ctx);


    let duration = io_uring::types::Timespec::new().nsec(10000000);
    let calc_clock = io_uring::opcode::Timeout::new(&duration).flags(io_uring::types::TimeoutFlags::MULTISHOT).build().user_data(ARM_CLOCK_UDATA);

    ctx.with_io_ctx(|ring| {
        unsafe {
            ring.submission().push(&calc_clock).unwrap()
        }
        ring.submit();
        Ok::<_, DynErr>(())
    });
    ctx.add_process(Device::ArmClock);

    let enable_cmd = amber_aios::cmds::set_requested_state::<1>(amber_aios::AxisState::Enable);
    let mut write_buf = [0; 1024];

    let mut ts_vel = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];

    let mut output_positions = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];

    let mut output_velocity = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];

    let mut switch = Control::JointSpace;
    
    let mut sag_pos = 0.0;
    
    let mut sag_temp = 0;

    let mut last_x_val = 0.;
    let mut last_y_val = 0.;
    let mut last_z_val = 0.;
    
    let mut m2_move = 0;
    
    let mut ini_m2 = true;


    let mut last_arm_input = std::time::Instant::now();
    let mut last_drive_input = std::time::Instant::now();
    let TIMEOUT_MS = 1000;

    macro_rules! update_ecat {
        ($ecat:expr, $idx:expr, $val:expr) => {
            if let Some(joint) = $ecat.motor_mut($idx) {
                if let UserState::Test(_, state) = &mut joint.state {
                    state.vel = $val;
                }
            }
        }
    }

    const AUTO_TX_TOPIC: &str = "";
    const AUTO_RX_TOPIC: &str = "cmd_vel";
    const AUTO_NAME: &str = "/";
    const DDS_DOMAIN_ID: u16 = 0;

    const UDATA: u8 = 0;
    let (mut ros_ctx, auto_rx) = ctx.with_io_ctx(|ring| {

        let mut ros_ctx = Context::new(UDATA).unwrap().register(ring).unwrap();

        //TODO: 
        // - change topics to whatever is being used on nav2 

        let node_name = format!("urt_{}", std::process::id());

        let mut node = Node::new(
            NodeName::new("/urt_auto", &node_name).unwrap(),
            NodeOptions::new(),
          )
          .unwrap();
        let mut node = ros_ctx.add_node(node, ring, UDATA).unwrap();

          let reliable_qos = ros2::QosPolicyBuilder::new()
            .history(ros2::policy::History::KeepLast { depth: 10 })
            .reliability(ros2::policy::Reliability::Reliable {
              max_blocking_time: ros2::Duration::from_millis(100),
            })
            //.durability(policy::Durability::TransientLocal)
            .build();

            /*
          let mut tx_topic = node.create_topic(
            &ros2::Name::new("/", AUTO_TX_TOPIC).unwrap(),
            ros2_client::MessageTypeName::new("geometry_msgs", "Twist"),
            &reliable_qos,
          );

            let tx_pub = tx_topic.create_publisher::<Twist>(None, ring, UDATA).unwrap();
            */

            let mut rx_topic = node.create_topic(
            &ros2::Name::new(AUTO_NAME, AUTO_RX_TOPIC).unwrap(),
            ros2_client::MessageTypeName::new("geometry_msgs", "Twist"),
            &ros2_client::DEFAULT_SUBSCRIPTION_QOS,
          );

          let rx_sub = rx_topic.create_subscription::<Twist>(Some(reliable_qos), ring, UDATA).unwrap();

          ros_ctx.initialize(ring);

          /*
          let timespec = io_uring::types::Timespec::new().sec(1)/*.nsec(200000)*/;
          let timeout = io_uring::opcode::Timeout::new(&timespec)
            .flags(io_uring::types::TimeoutFlags::MULTISHOT)
            .build()
            .user_data(u64::MAX);

          unsafe {
            ring.submission().push(&timeout).unwrap();
          }
          */
          ring.submit().unwrap();
          Ok::<_, DynErr>((ros_ctx, rx_sub))
    }).unwrap();

    use rustdds::io_uring::encoding::{self, user_data};

    // builtin ros/dds timers

    let enc_1: u64 = encoding::UserData::new(DDS_DOMAIN_ID, user_data::Variant::Timer(user_data::Timer::Builtin(user_data::BuiltinTimerVariant::CacheCleaning)), UDATA).into();

    let enc_2: u64 = encoding::UserData::new(DDS_DOMAIN_ID, user_data::Variant::Timer(user_data::Timer::Builtin(user_data::BuiltinTimerVariant::AckNack)), UDATA).into();

    let enc_3: u64 = encoding::UserData::new(DDS_DOMAIN_ID, user_data::Variant::Timer(user_data::Timer::Builtin(user_data::BuiltinTimerVariant::ParticipantCleaning)), UDATA).into();


    let enc_4: u64 = encoding::UserData::new(DDS_DOMAIN_ID, user_data::Variant::Timer(user_data::Timer::Builtin(user_data::BuiltinTimerVariant::TopicCleaning)), UDATA).into();

    let enc_5: u64 = encoding::UserData::new(DDS_DOMAIN_ID, user_data::Variant::Timer(user_data::Timer::Builtin(user_data::BuiltinTimerVariant::SpdpPublish)), UDATA).into();

    let enc_6: u64 = encoding::UserData::new(DDS_DOMAIN_ID, user_data::Variant::Timer(user_data::Timer::Builtin(user_data::BuiltinTimerVariant::ParticipantMessages)), UDATA).into();

    ctx.add_process(Device::Auto(enc_1 as _));
    ctx.add_process(Device::Auto(enc_2 as _));
    ctx.add_process(Device::Auto(enc_3 as _));
    ctx.add_process(Device::Auto(enc_4 as _));
    ctx.add_process(Device::Auto(enc_5 as _));
    ctx.add_process(Device::Auto(enc_6 as _));

    // builtin ros2/dds udp endpoints

    let enc_1: u64 = encoding::UserData::new(DDS_DOMAIN_ID, user_data::Variant::DataRecv(user_data::UdpDataRecv::MulticastDiscovery), UDATA).into();
    let enc_2: u64 = encoding::UserData::new(DDS_DOMAIN_ID, user_data::Variant::DataRecv(user_data::UdpDataRecv::UnicastDiscovery), UDATA).into();
    let enc_3: u64 = encoding::UserData::new(DDS_DOMAIN_ID, user_data::Variant::DataRecv(user_data::UdpDataRecv::MulticastUserTraffic), UDATA).into();
    let enc_4: u64 = encoding::UserData::new(DDS_DOMAIN_ID, user_data::Variant::DataRecv(user_data::UdpDataRecv::UnicastUserTraffic), UDATA).into();

    ctx.add_process(Device::Auto(enc_1 as _));
    ctx.add_process(Device::Auto(enc_2 as _));
    ctx.add_process(Device::Auto(enc_3 as _));
    ctx.add_process(Device::Auto(enc_4 as _));

    let mut added_guids = std::collections::HashSet::new();

    let mut mock_input_buf = [0; 64];
    let mock_controller_input = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).unwrap();


    loop {
        if last_arm_input.elapsed() > std::time::Duration::from_millis(TIMEOUT_MS) {
            arm.state_mut().input_vel = [0.,0.,0.,0.,0.,0.];

            for idx in 4..6 {
                update_ecat!(ecat, idx, 0);
            }
        }

        if last_drive_input.elapsed() > std::time::Duration::from_millis(TIMEOUT_MS) {
            for idx in 0..4 {
                update_ecat!(ecat, idx, 0);
            }
        }

        let Some(ev) = ctx.step() else {
            ctx.with_io_ctx(|ring| ring.submit_and_wait(1)).unwrap();
            continue;
        };

        //println!("received ev");
        //println!("{ev:?}");

        use udev_iouring_device_ctx::{Event, IoEvent};

        match ev {
            Event::Io(IoEvent {
                dev,
                result,
                userdata,
                raw_entry,
                ..
            }) => {
                if matches!(dev, Device::ECat(_)) {
                    ctx.with_io_ctx(|ring| ecat.update(&raw_entry, ring));
                } else if matches!(dev, Device::Auto(_)) {
                    let mut processes = vec![];
                    ctx.with_io_ctx(|ring| {
                        ros_ctx.handle_event(raw_entry, ring, UDATA, 
                            |event, _| {
                                use ros2_client::NodeEvent;
                                use rustdds::DomainParticipantStatusEvent;

                                if let NodeEvent::DDS(dds) = event {
                                    match dds {
                                        DomainParticipantStatusEvent::RemoteReaderMatched {
                                            local_writer,
                                            ..
                                        } => {
                                            if !added_guids.insert(local_writer) {
                                                return;
                                            }

                                            use rustdds::io_uring::encoding::{self, user_data};

                                            let enc_1: u64 = encoding::UserData::new(DDS_DOMAIN_ID, user_data::Variant::Timer(user_data::Timer::Write(local_writer.entity_id, user_data::WriteTimerVariant::Heartbeat)), UDATA).into();
                                            let enc_2: u64 = encoding::UserData::new(DDS_DOMAIN_ID, user_data::Variant::Timer(user_data::Timer::Write(local_writer.entity_id, user_data::WriteTimerVariant::CacheCleaning)), UDATA).into();
                                            let enc_3: u64 = encoding::UserData::new(DDS_DOMAIN_ID, user_data::Variant::Timer(user_data::Timer::Write(local_writer.entity_id, user_data::WriteTimerVariant::SendRepairData)), UDATA).into();
                                            let enc_4: u64 = encoding::UserData::new(DDS_DOMAIN_ID, user_data::Variant::Timer(user_data::Timer::Write(local_writer.entity_id, user_data::WriteTimerVariant::SendRepairFrags)), UDATA).into();

                                            processes.push(Device::Auto(enc_1 as _));
                                            processes.push(Device::Auto(enc_2 as _));
                                            processes.push(Device::Auto(enc_3 as _));
                                            processes.push(Device::Auto(enc_4 as _));
                                        }
                                        DomainParticipantStatusEvent::RemoteWriterMatched {
                                            local_reader,
                                            ..
                                        } => {
                                            if !added_guids.insert(local_reader) {
                                                return;
                                            }
                                            use rustdds::io_uring::encoding::{self, user_data};

                                            let enc_1: u64 = encoding::UserData::new(DDS_DOMAIN_ID, user_data::Variant::Timer(user_data::Timer::Read(local_reader.entity_id, user_data::ReadTimerVariant::RequestedDeadline)), UDATA).into();

                                            processes.push(Device::Auto(enc_1 as _));
                                        }
                                        _ => (),
                                    }
                                }
                            },
                            |topic, cache, _| {
                                if let Ok(Some((twist, _))) = auto_rx.read(cache) {
                                    let throttle = twist.linear.x.abs();
                                    let angle = {
                                        let rad = twist.linear.x / twist.angular.z;
                                        (1./rad)
                                    };

                                    let mapped_x_ctrl = (angle.cos() * 32767.) as i32;
                                    let mapped_y_ctrl = (- angle.sin() * 32767.) as i32;

                                    const MAX_RPS: f64 = 100. / 60.;
                                    const WHEEL_CIRCUMFRENCE: f64 = 1.;
                                    const MAX_SPEED: f64 = MAX_RPS * WHEEL_CIRCUMFRENCE;

                                    let mapped_throttle = ((throttle.clamp(0., MAX_SPEED) / MAX_SPEED) * 2048.) as i32;

                                    let mut input = shared_input::drive_cmd::DriveControl::default();

                                    input.throttle = mapped_throttle;
                                    input.ctrl_x = mapped_x_ctrl;
                                    input.ctrl_y = mapped_y_ctrl;
                                    input.drive_mode = DriveMode::Drive.into();


                                    if let Ok(bytes) = serialize(input, &mut mock_input_buf) {
                                        mock_controller_input.send_to(bytes, "192.168.1.50:8081");
                                    }
                                }
                            },
                        );
                        Ok::<_, DynErr>(())
                    });

                    for proc in processes {
                        ctx.add_process(proc);
                    }
                } else if matches!(dev, Device::AutoTx) {
                    todo!()
                } else if matches!(dev, Device::ArmClock) {
                    //println!("clock");

                    // stuff from motor
                    {
                        {
                            if let Some(j3) = ecat.motor_mut(j3_idx) {
                                if let UserState::Test(_, state) = &mut j3.state {
                                    let cvp = amber_aios::CVP {
                                        position: -135.0+360. / 524288.*state.output_position as f64,
                                        velocity: 360. / 524288.*state.output_vel as f64,
                                        current: 0.,
                                    };
                                    arm.state_mut().motor_out[2] = cvp.into();
                                }
                            }

                            if let Some(j4) = ecat.motor_mut(j4_idx) {
                                if let UserState::Test(_, state) = &mut j4.state {
                                    let cvp = amber_aios::CVP {
                                        position: -35.0+360. / 524288.*state.output_position as f64,
                                        velocity: 360. / 524288.*state.output_vel as f64,
                                        current: 0.,
                                    };
                                    arm.state_mut().motor_out[3] = cvp.into();
                                }
                            }
                        }


                        output_positions =
                        arm.state().motor_out.map(|motor| motor.rotation());
                        output_positions[0] = -output_positions[0];
                        //output_positions[1] = -output_positions[1];
                        //output_positions[4] = -output_positions[4];
                        output_positions[5] = -output_positions[5];
                        
                        if ini_m2 {
                            sag_pos = output_positions[1];
                            ini_m2 = false;
                        }

                        //println!("state is {:?}", arm.state_mut().input_vel);
                        //println!("output positions {0:?}", output_positions);

                        output_velocity =
                        arm.state().motor_out.map(|motor| motor.rotational_velocity());
                        output_velocity[0] = -output_velocity[0];
                        //output_velocity[1] = -output_velocity[1];
                        //output_velocity[4] = -output_velocity[4];
                        output_velocity[5] = -output_velocity[5];
                        
                        //println!("output velocity {0:?}", output_velocity[1]);
                        

                        let snap = arm.snapshot(0);

                        /*
                        if let Ok(bytes) = serialize(snap, &mut write_buf) {
                           let w = io_uring::opcode::Write::new(
                                io_uring::types::Fd(arm_socket_fd),
                                bytes.as_ptr(),
                                bytes.len() as _,
                            )
                            .build();
                            unsafe {
                                ctx.submission_queue().push(&w).unwrap();
                                ctx.submit().unwrap();
                            }
                        }
                        */
                    }

                    // stuff from input
                    {
                        let input = &mut arm.state_mut().input_vel;

                        let mut temp = controller.compute(&mut dh_arm, &ts_vel, &output_positions, &output_velocity, std::time::Duration::from_millis(10).as_secs_f64());

                        match switch {
                            Control::TaskSpace => {
                                const LIMIT:f64 = 10.;
                                for number_ref in temp.iter_mut() {
                                    // Dereference the mutable reference to access the value
                                    if *number_ref > LIMIT  {
                                        *number_ref = LIMIT;
                                    } else if *number_ref < -LIMIT  {
                                        *number_ref = -LIMIT;
                                    }
                                }
                                temp[0] = -temp[0];
                                //temp[1] = -temp[1];
                                //temp[4] = -temp[4];
                                temp[5] = -temp[5];
                                
                                let mut des = temp[1];
                                temp[1] = des + (des-output_velocity[1]);
                                //println!("output velocity {0:?}", output_velocity[1]);
                                //println!("calc_vel {0:?}", des);
                                //println!("sent_vel {0:?}", temp[1]);
                                
                                *input = temp;
                                
                            }
                            Control::JointSpace => {
                                //println!("output velocity {:?}",output_velocity[1]);
                                  
                            },
                        }

                         if last_y_val == 0.0 {
                            
                            m2_move = 0;
                            if sag_temp == 0 {
                                sag_temp = 1;
                                 //println!("{}",sag_temp);
                                sag_pos = output_positions[1];
                            }
                        
                            if sag_temp == 1{
                                if output_positions[1] > (sag_pos){
                                    //let mut sped = -5.0*((output_positions[1]-sag_pos));
                                    //if sped.abs() < 30.0 {
                                    //    input[1] = sped;
                                    //} else {
                                    //    input[1] = 0.;
                                    //}
                                    input[1] = -5.0*((output_positions[1]-sag_pos));
                                    //-2.0*((output_positions[1]-sag_pos));
                                    //println!("Sagprev1:{:?};Vel:{:?}",((output_positions[1]-sag_pos)),output_velocity[1]);
                                    
                                } else if output_positions[1] < (sag_pos){
                                    input[1] = -5.0*((output_positions[1]-sag_pos));
                                    //let mut sped = -5.0*((output_positions[1]-sag_pos));
                                    //if sped.abs() > 30.0 {
                                    //} else {
                                    //    input[1] = sped;
                                    //}
                                    
                                    //println!("Sagprev2:{:?};Vel:{:?}",((output_positions[1]-sag_pos)),output_velocity[1]);
                                    
                                }
                            }
                        }
                        
                        match switch {
                            Control::JointSpace => {
                                if last_y_val != 0.0 && m2_move == 1 {
                                    sag_temp = 0;
                                     //println!("{}",sag_temp);
                                }
                            }
                            Control::TaskSpace => {
                                if last_y_val != 0.0 || last_x_val != 0.0 || last_z_val != 0.0 {
                                    sag_temp = 0;
                                     //println!("{}",sag_temp);
                                }
                            }
                        }
                        
                    }
                }else {
                    match result {
                        Ok(res) => match dev {
                            Device::Motor(dev) => {
                                //println!("received from motor");
                                let user = userdata >> 32;

                                if (user & 1) > 0 {
                                    continue;
                                }
                                let len = res.result as usize;

                                let idx = dev.idx();

                                let res: amber_aios::CVP = unsafe {
                                    use arm::MotorBackend;
                                    let bytes = match &arm.motor_unchecked(idx) {
                                        MotorBackend::Fourier{motor, ..} => &motor.read_buf()[..len],
                                        _ => unreachable!(),
                                    };

                                    if !arm.state().enabled[idx] {
                                        if let Ok(amber_aios::RequestedState {current_state: 8}) = amber_aios::cmds::GetRequestedState::parse_return(bytes) {
                                            let enable = &mut arm.state_mut().enabled[idx];
                                            *enable = true;

                                            let vel = arm.state().input_vel[idx];
                                            ctx.with_io_ctx(|ring| arm.set_motor_velocity(idx, vel, ring)).unwrap();
                                        } else {
                                            //retry to enable the motor
                                            ctx.with_io_ctx(|ring| unsafe {
                                                arm.send_cmd_to_motor(&enable_cmd, idx, ring)
                                            }).unwrap();
                                        }
                                        continue;
                                    }

                                    match arm.parse_cvp(idx, bytes) {
                                        Ok(parsed) => parsed.unwrap(),
                                        Err(e) => {
                                            let idx = dev.idx();

                                            let vel = arm.state().input_vel[idx];
                                            ctx.with_io_ctx(|ring| arm.set_motor_velocity(idx, vel, ring)).unwrap();
                                            continue;
                                        }
                                    }
                                };
                                //println!("{}", dev.idx());
                                //println!("{} {res:.unwrap()}", dev.idx());

                                let out = &mut arm.state_mut().motor_out[idx];
                                *out = res.into();

                                let vel = arm.state().input_vel[idx];
                                ctx.with_io_ctx(|ring| arm.set_motor_velocity(idx, vel, ring)).unwrap();
                            }
                            Device::Socket(Sock { buf, kind,.. }) => {
                                unsafe { buf.advance(1) };
                                let len = res.result as usize;

                                let Some(id) = buf.buffer_id_from_cqe(&raw_entry).unwrap() else {
                                    continue;
                                };

                                let read_buf = id.buffer();

                                match kind {
                                    SockKind::Arm => {
                                        if let Ok(ctrl) = ArmControl::parse_from_bytes(read_buf) {

                                            last_arm_input = std::time::Instant::now();

                                            //println!("ctrl from arm is {ctrl:?}");
                                            let side = match ctrl.side.enum_value() {
                                                Ok(e) => e,
                                                _ => continue,
                                            };

                                            let input = &mut arm.state_mut().input_vel;

                                            const SCALE: f64 = 15.;
                                            
                                            const LIMIT:f64 = 10.;

                                            const THRESH: i32 = 3500;

                                            let y_val = if ctrl.joy_y > THRESH {
                                                SCALE
                                            } else if ctrl.joy_y < -THRESH {
                                                -SCALE
                                            } else {
                                                0.0
                                            };

                                            let x_val = if ctrl.joy_x > THRESH {
                                                SCALE
                                            } else if ctrl.joy_x < -THRESH {
                                                -SCALE
                                            } else {
                                                0.0
                                            };

                                            let z_val = if ctrl.joy_z > 200 {
                                                SCALE
                                            } else if ctrl.joy_z < 55 {
                                                -SCALE
                                            } else {
                                                0.0
                                            };
                                            //println!("x {}",ctrl.button_map);
                                            

                                            if ctrl.button_map == 1 {
                                                switch = Control::JointSpace;
                                            }

                                            if ctrl.button_map == 1024 {
                                                switch = Control::TaskSpace;
                                                controller.resetRef(&mut dh_arm, &output_positions);
                                            }
                                            
                                            //if x_val == 0.0 || y_val == 0.0 || z_val == 0.0 {
                                            //    if output_velocity[1].abs() > 1.0 {
                                            //        //println!("state reached1");
                                            //        input[1] = -0.0*output_velocity[1];
                                            //    } 
                                            //}
                                            
                                            last_x_val = x_val;
                                            last_y_val = y_val;
                                            last_z_val = z_val;
                                            
                                            match switch {
                                                Control::JointSpace => {
                                                    match side {
                                                        ArmSide::LEFT => {
                                                            input[2] = y_val;
                                                            input[0] = x_val;
                                                            input[5] = z_val;
                                                        }
                                                        ArmSide::RIGHT => {
                                                            if y_val != 0.0 {
                                                                input[1] = y_val+1.2*(y_val-output_velocity[1]);
                                                            }
                                                            
                                                            //input[1] = y_val * 1.5;
                                                            input[3] = x_val;
                                                            input[4] = z_val;// * 80.9 / 360.;
                                                            m2_move = 1;
                                                        }
                                                    }
                                                }
                                                Control::TaskSpace => {
                                                    m2_move = 0;
                                                    match side {
                                                        ArmSide::LEFT => { // Orientation
                                                            //inpuinput[1]t[2] = y_val;
                                                            ts_vel[3] = x_val*1.0;
                                                            ts_vel[4] = y_val*1.0;
                                                            ts_vel[5] = z_val*1.0;
                                                        }
                                                        ArmSide::RIGHT => { //Linear
                                                            ts_vel[0] = y_val/5.0;
                                                            ts_vel[1] = x_val/5.0;
                                                            ts_vel[2] = z_val/5.0;
                                                            //input[3] = x_val;
                                                            //input[4] = z_val;
                                                        }
                                                    }
                                                }
                                            }

                                            if let Some(j3) = ecat.motor_mut(j3_idx) {
                                                if let UserState::Test(_, state) = &mut j3.state {
                                                    state.vel = (input[2]*3.0) as _;
                                                    //println!("set joint 3 to {}", state.vel);
                                                } else {
                                                    //println!("j3 not in test");
                                                }
                                            } else {
                                                //println!("j3 is none");
                                            }

                                            if let Some(j4) = ecat.motor_mut(j4_idx) {
                                                if let UserState::Test(_, state) = &mut j4.state {
                                                    state.vel = (input[3]*3.0) as _;
                                                    //println!("set joint 4 to {}", state.vel);
                                                } else {
                                                    //println!("j4 not in test");
                                                }
                                            } else {
                                                //println!("j4 is none");
                                            }
                                        }
                                    }
                                    SockKind::Drivetrain => {
                                        if let Ok(ctrl) = shared_input::drive_cmd::DriveControl::parse_from_bytes(read_buf) {
                                            //println!("cmd from drive is {ctrl:?}");
                                            global_state.update(&ctrl);

                                            last_drive_input = std::time::Instant::now();

                                            if let Some(pivot) = ecat.motor_mut(FR_IDX) {
                                                if let UserState::Test(_, state) = &mut pivot.state {
                                                    state.update_state(&global_state, FR_IDX);
                                                    let msg = state.create_msg(FR_IDX as i32, global_state.get_current_mode());
                                                    let mut buf: [u8; 128] = [0; 128];
                                                    if let Ok(bytes) = serialize(msg, &mut buf) {
                                                        if !bytes.is_empty() {
                                                            let _ = base_socket.send_to(bytes, (BASE_ADDR, BASE_PORT));
                                                        }
                                                    }
                                               } else {
                                                    //println!("pivot not in test");
                                                }
                                            } else {
                                                //println!("pivot 0 is none");
                                            }
                                            if let Some(pivot) = ecat.motor_mut(BR_IDX) {
                                                if let UserState::Test(_, state) = &mut pivot.state {
                                                    state.update_state(&global_state, BR_IDX);
                                                    let msg = state.create_msg(BR_IDX as i32, global_state.get_current_mode());
                                                    let mut buf: [u8; 128] = [0; 128];
                                                    if let Ok(bytes) = serialize(msg, &mut buf) {
                                                        if !bytes.is_empty() {
                                                            let _ = base_socket.send_to(bytes, (BASE_ADDR, BASE_PORT));
                                                        }
                                                    }
                                               } else {
                                                    //println!("pivot not in test");
                                                }
                                            } else {
                                                //println!("pivot 1 is none");
                                            }
                                            if let Some(pivot) = ecat.motor_mut(BL_IDX) {
                                                if let UserState::Test(_, state) = &mut pivot.state {
                                                    state.update_state(&global_state, BL_IDX);
                                                    let msg = state.create_msg(BL_IDX as _, global_state.get_current_mode());
                                                    let mut buf: [u8; 128] = [0; 128];
                                                    if let Ok(bytes) = serialize(msg, &mut buf) {
                                                        if !bytes.is_empty() {
                                                            let _ = base_socket.send_to(bytes, (BASE_ADDR, BASE_PORT));
                                                        }
                                                    }
                                               } else {
                                                    //println!("pivot not in test");
                                                }
                                            } else {
                                                //println!("pivot 2 is none");
                                            }
                                            if let Some(pivot) = ecat.motor_mut(FL_IDX) {
                                                if let UserState::Test(_, state) = &mut pivot.state {
                                                    state.update_state(&global_state, FL_IDX);
                                                    let msg = state.create_msg(FL_IDX as _, global_state.get_current_mode());
                                                    let mut buf: [u8; 128] = [0; 128];
                                                    if let Ok(bytes) = serialize(msg, &mut buf) {
                                                        if !bytes.is_empty() {
                                                            let _ = base_socket.send_to(bytes, (BASE_ADDR, BASE_PORT));
                                                        }
                                                    }
                                               } else {
                                                    //println!("pivot not in test");
                                                }
                                            } else {
                                                //println!("pivot 3 is none");
                                            }
                                        }

                                    }
                                }
                            }
                            Device::ECat(_) | Device::ArmClock | Device::Auto(_) | Device::AutoTx => unreachable!(),
                        }
                        Err(e) if matches!(-e, libc::ECANCELED) => {
                        }
                        Err(e) /*if matches!(-e, libc::ETIME)*/ => {
                            match dev {
                                Device::Motor(dev) => {
                                    //println!("err from motor");
                                    let user = userdata >> 32;

                                    if (user & 1) > 0 {
                                        //println!("timed out on writer");
                                        continue;
                                    }
                                    let idx = dev.idx();
                                    //println!("process timed out on motor {idx}, reattempting");

                                    let enabled = &mut arm.state_mut().enabled[idx];
                                    *enabled = false;


                                    let vel = arm.state().input_vel[idx];
                                    ctx.with_io_ctx(|ring| arm.set_motor_velocity(idx, vel, ring)).unwrap();
                                }
                                _ => (),
                            }
                        }
                        Err(e) => panic!("err: {e:?}"),
                    }
                }
            }
            _ => (),
        }
    }
    Ok(())
}

enum Device {
    Socket(Sock),
    Motor(ArmMotor),
    ECat(i32),
    ArmClock,
    Auto(i32),
    AutoTx,
}

use std::os::fd::{AsRawFd, RawFd};

impl AsRawFd for Device {
    fn as_raw_fd(&self) -> RawFd {
        match self {
            Self::Socket(sock) => sock.socket.as_raw_fd(),
            Self::Motor(m) => m.as_raw_fd(),
            Self::ECat(fd) => *fd,
            Self::ArmClock => ARM_CLOCK_UDATA as _,
            Self::Auto(fd) => *fd,
            Self::AutoTx => AUTO_TX_CLOCK_UDATA as _,
        }
    }
}

use io_uring_buf_ring::{buf_ring_state, BufRing};

enum SockKind {
    Drivetrain,
    Arm,
}

struct Sock {
    socket: std::net::UdpSocket,
    buf: BufRing<buf_ring_state::Init>,
    kind: SockKind,
}

impl Sock {
    fn new(
        socket: std::net::UdpSocket,
        kind: SockKind,
        idx: &mut u16,
        ring: &mut io_uring::IoUring,
    ) -> Result<Self, DynErr> {
        use io_uring::types::Fd;

        let buf = BufRing::new(128, 4096, 0)?;

        let mut res = buf.register(&ring.submitter());

        while let Err((e, mut buf)) = res {
            if let std::io::ErrorKind::AlreadyExists = e.kind() {
                *idx += 1;
                buf.set_bgid(*idx);
                res = buf.register(&ring.submitter());
            } else {
                return Err(e.into());
            }
        }
        let buf = unsafe { res.unwrap_unchecked() }.init();

        let fd = socket.as_raw_fd();

        let read_multi = io_uring::opcode::RecvMulti::new(Fd(fd), buf.bgid())
            .build()
            .user_data(fd as _);

        unsafe {
            ring.submission().push(&read_multi)?;
        }

        ring.submitter().submit()?;

        *idx += 1;

        Ok(Self { socket, kind, buf })
    }
}

fn setup_process_priority() -> Result<(), Box<dyn std::error::Error>> {
    use thread_priority::*;
    let this = std::thread::current();
    this.set_priority_and_policy(
        ThreadSchedulePolicy::Realtime(RealtimeThreadSchedulePolicy::Fifo),
        ThreadPriority::Crossplatform(ThreadPriorityValue::try_from(49).unwrap()),
    )?;

    for core_id in core_affinity::get_core_ids().unwrap() {
        if core_affinity::set_for_current(core_id) {
            break;
        }
    }

    Ok(())
}

use std::collections::BTreeMap;

struct Ecat<'s, 'p, const I: usize, const O: usize, const E: usize, F1, F2, U> {
    maindevice: ethercrab::MainDevice<'s>,
    entries: BTreeMap<u64, ecat::TxBuf<'s>>,
    buf: BufRing<buf_ring_state::Init>,
    timeout: io_uring::types::Timespec,
    pdo_config: &'p ecat::PdoConfig<'p, I, O>,
    pdi_offset: ethercrab::PdiOffset,
    map_writes: F1,
    map_timeouts: F2,
    state: ecat::InitState<'s, E, I, O, U>,
    retry_count: usize,
    sock: ethercrab::std::RawSocketDesc,
    rx: ethercrab::PduRx<'s>,
}

impl<'s, 'p, const I: usize, const E: usize, const O: usize, F1, F2, U>
    Ecat<'s, 'p, I, O, E, F1, F2, U>
{
    fn new(
        maindevice: ethercrab::MainDevice<'s>,
        mut sock: ethercrab::std::RawSocketDesc,
        pdo_config: &'p ecat::PdoConfig<'p, I, O>,
        timeout: io_uring::types::Timespec,
        retry_count: usize,
        rx: ethercrab::PduRx<'s>,
        idx: &mut u16,
        ring: &mut io_uring::IoUring,
        map_writes: F1,
        map_timeouts: F2,
    ) -> Result<Self, DynErr> {
        use ethercrab::MainDevice;
        let mtu = sock.interface_mtu()?;

        let mtu = mtu + 18;
        const ENTRIES: usize = 256;

        let mut tx_bufs = std::collections::BTreeMap::new();

        let mut rx_bufs = io_uring_buf_ring::BufRing::new(ENTRIES as _, mtu as _, *idx)?
            .register(&ring.submitter())
            .map_err(|(err, _)| err)?
            .init();

        use std::os::fd::AsRawFd;
        //println!("sock fd: {:?}", sock.as_raw_fd());
        let rx_multi_entry =
            io_uring::opcode::RecvMulti::new(io_uring::types::Fd(sock.as_raw_fd()), rx_bufs.bgid())
                .build()
                .user_data(sock.as_raw_fd() as _);

        while unsafe { ring.submission().push(&rx_multi_entry).is_err() } {
            ring.submit().expect("could not submit ops");
        }
        ring.submit().expect("could not submit ops");

        let pdi_offset = ethercrab::PdiOffset::default();

        let state = ecat::InitState::<E, I, O, U>::new();

        Ok(Self {
            maindevice,
            entries: tx_bufs,
            buf: rx_bufs,
            timeout,
            pdo_config,
            pdi_offset,
            map_writes,
            map_timeouts,
            state,
            retry_count,
            sock,
            rx,
        })
    }
}

fn encode_ecat_udata(tx_id: u64, fd: RawFd, flags: u64) -> u64 {
    // fd is 32 bits, tx_id is 24 bits, gives 8 bits of data left for flags
    let output = (fd as u64) | (tx_id << 32) | flags;
    output
}

fn decode_ecat_udata(udata: u64) -> (u64, u64) {
    let flag_mask = u64::from(u8::MAX) << (32 + 24);
    let key_mask = !(u64::from(u32::MAX) | flag_mask);
    let key = udata & key_mask;
    let flags = udata & flag_mask;
    (key >> 32, flags)
}

impl<
        's,
        'p,
        const I: usize,
        const E: usize,
        const O: usize,
        F1: Fn(u64) -> u64,
        F2: Fn(u64) -> u64,
        U: ecat::user::UserDevice,
    > Ecat<'s, 'p, I, O, E, F1, F2, U>
{
    fn start(&mut self, ring: &mut io_uring::IoUring) -> Result<(), DynErr> {
        self.state.start(
            &self.maindevice,
            self.retry_count,
            &self.timeout,
            &mut self.entries,
            &self.sock,
            ring,
            &self.map_writes,
            &self.map_timeouts,
        )?;
        Ok(())
    }
}

impl<
        's,
        'p,
        const I: usize,
        const E: usize,
        const O: usize,
        F1: Fn(u64) -> u64,
        F2: Fn(u64) -> u64,
    > Ecat<'s, 'p, I, O, E, F1, F2, User>
where
    'p: 's,
{
    fn register_to_ctx(&self, ctx: &mut udev_iouring_device_ctx::Ctx<Device>) {
        ctx.add_process(Device::ECat(self.sock.as_raw_fd()));
    }

    fn update(
        &mut self,
        entry: &io_uring::cqueue::Entry,
        ring: &mut io_uring::IoUring,
    ) -> Result<(), DynErr> {
        let (key, flags) = decode_ecat_udata(entry.user_data());
        let key = key & 0xFFFFFF;

        let timeout_clear = (flags & ecat::io::TIMEOUT_CLEAR_MASK) == ecat::io::TIMEOUT_CLEAR_MASK;
        let write = (flags & ecat::io::WRITE_MASK) == ecat::io::WRITE_MASK;
        let timeout = (flags & ecat::io::TIMEOUT_MASK) == ecat::io::TIMEOUT_MASK;

        if timeout_clear {
            let res = self
                .entries
                .remove(&key)
                .expect("could not get received entry");
            if let Some((header, pdu)) = res.received {
                let Self {
                    state,
                    maindevice,
                    retry_count,
                    timeout,
                    entries,
                    sock,
                    pdi_offset,
                    map_writes,
                    map_timeouts,
                    ..
                } = self;

                let _ = state.update(
                    pdu,
                    header,
                    maindevice,
                    *retry_count,
                    timeout,
                    entries,
                    sock,
                    ring,
                    res.configured_addr,
                    res.identifier,
                    pdi_offset,
                    |_maindev, subdev| (User::new(subdev), self.pdo_config),
                    |maindev, dev, received, entries, ring, index, identifier, output_buf| {
                        let flow = dev
                            .update(
                                received,
                                maindev,
                                *retry_count,
                                timeout,
                                entries,
                                sock,
                                ring,
                                index,
                                identifier,
                                output_buf,
                                &*map_writes,
                                &*map_timeouts,
                            )
                            .unwrap();

                        Ok(flow)
                    },
                    &*map_writes,
                    &*map_timeouts,
                );
            } else {
                println!("actually timed out");
            }
            return Ok(());
        } else if write {
            // ...
            return Ok(());
        } else if timeout {
            if !matches!(-entry.result(), libc::ECANCELED) {
                let Some(entry) = self.entries.get_mut(&key) else {
                    println!("could not find entry :(");
                    return Ok(());
                };

                println!("timeout");

                if entry.retries_remaining == 0 {
                    let timeout_clear = io_uring::opcode::TimeoutRemove::new(encode_ecat_udata(
                        key,
                        self.sock.as_raw_fd(),
                        ecat::io::TIMEOUT_MASK,
                    ))
                    .build()
                    .user_data(encode_ecat_udata(
                        key,
                        self.sock.as_raw_fd(),
                        ecat::io::TIMEOUT_CLEAR_MASK,
                    ));

                    while unsafe { ring.submission().push(&timeout_clear).is_err() } {
                        ring.submit().expect("could not submit ops");
                    }
                    ring.submit().unwrap();
                } else {
                    while unsafe { ring.submission().push(entry.entry()).is_err() } {
                        ring.submit().expect("could not submit ops");
                    }
                    ring.submit().unwrap();
                    entry.retries_remaining -= 1;
                }
            }

            return Ok(());
        }

        use ecat::TxIndex;
        let Ok(Some(id)) = self.buf.buffer_id_from_cqe(entry) else {
            return Ok(());
        };

        let buf = id.buffer();

        let Some(recv_frame) = self.rx.receive_frame_io_uring(buf).unwrap() else {
            return Ok(());
        };

        let frame: ethercrab::received_frame::ReceivedFrame = recv_frame.into();

        for (idx, res) in frame.into_pdu_iter_with_headers().enumerate() {
            let Ok((pdu, header)) = res else {
                continue;
            };
            let rx_idx = (idx, header).idx();

            if let Some(entry) = self.entries.get_mut(&rx_idx) {
                entry.received = Some((header, pdu));

                let timeout_clear = io_uring::opcode::TimeoutRemove::new(encode_ecat_udata(
                    rx_idx,
                    self.sock.as_raw_fd(),
                    ecat::io::TIMEOUT_MASK,
                ))
                .build()
                .user_data(encode_ecat_udata(
                    rx_idx,
                    self.sock.as_raw_fd(),
                    ecat::io::TIMEOUT_CLEAR_MASK,
                ));

                while unsafe { ring.submission().push(&timeout_clear).is_err() } {
                    ring.submit().expect("could not submit ops");
                }

                ring.submit().unwrap();
            }
        }
        Ok(())
    }

    fn motor_mut(&mut self, ecat_idx: usize) -> Option<&mut User> {
        use ecat::InitState;
        match &mut self.state {
            InitState::Op(d, _) => d.subdev_mut(ecat_idx),
            _ => None,
        }
    }
}

struct User {
    device: ethercrab::SubDevice,
    state: UserState,
}

impl ecat::user::UserDevice for User {
    fn subdevice(&self) -> &ethercrab::SubDevice {
        &self.device
    }

    fn subdevice_mut(&mut self) -> &mut ethercrab::SubDevice {
        &mut self.device
    }

    fn into_subdevice(self) -> ethercrab::SubDevice {
        self.device
    }
}

impl User {
    fn new(device: ethercrab::SubDevice) -> Self {
        Self {
            device,
            state: Default::default(),
        }
    }

    fn update(
        &mut self,
        received: Option<ecat::DeviceResponse<'_, '_>>,
        maindevice: &ethercrab::MainDevice,
        retry_count: usize,
        timeout_duration: &io_uring::types::Timespec,
        tx_entries: &mut BTreeMap<u64, ecat::TxBuf>,
        sock: &ethercrab::std::RawSocketDesc,
        ring: &mut io_uring::IoUring,
        idx: u16,
        identifier: Option<u8>,
        output_buf: &mut [u8],
        write_entry: impl Fn(u64) -> u64,
        timeout_entry: impl Fn(u64) -> u64,
    ) -> Result<Option<ecat::user::ControlFlow>, DynErr> {
        self.state.update(
            received,
            maindevice,
            retry_count,
            timeout_duration,
            tx_entries,
            sock,
            ring,
            &mut self.device,
            idx,
            identifier,
            output_buf,
            write_entry,
            timeout_entry,
        )
    }
}

#[derive(Default)]
enum UserState {
    #[default]
    Idle,
    Test(u32, MotorState),
}

#[derive(Default)]
struct MotorState {
    vel: i32,
    angle: i32,
    output_vel: i32,
    output_position: i32,
    turning: bool,
    ramping: Ramping,
}

fn index_to_offset(idx: usize) -> i32 {
    match idx {
        FR_IDX => FR_OFFSET,
        FL_IDX => FL_OFFSET,
        BL_IDX => BL_OFFSET,
        BR_IDX => BR_OFFSET,
        _ => 0,
    }
}
   
impl MotorState {
    fn new(idx: usize) -> Self {
        Self {
            vel: 0,
            angle: index_to_offset(idx),
            output_vel: 0,
            output_position: 0,
            turning: idx == FR_IDX || idx == FL_IDX,
            ramping: Ramping::new(),
        }
    }
}

impl MotorState {
    fn update_state(&mut self, global_state: &DriveGlobalState, idx: usize) {
        //println!("UPDATING MOTOR STATE current angle {}", self.angle);
        match global_state {
            DriveGlobalState::Drive {angle: global_angle} => {
                if self.turning {self.get_angle_offset(*global_angle, idx);}
                else {self.get_angle_offset(0, idx);}
                //println!("!!! out angle {}", self.angle);
            }
            DriveGlobalState::Crab{angle: global_angle} => {
                self.get_angle_offset(*global_angle, idx);
                //println!("!!!! crab glob {}", self.angle);
            }
            //DriveGlobalState::Turn => {
            //    if self.turning {self.get_angle_offset(90, idx);}
            //    else {self.get_angle_offset(-90, idx);}
            //    println!("!!!! turn angle {}", self.angle);
            //}
            DriveGlobalState::Turn => {
                if idx == FR_IDX as usize { self.get_angle_offset(-59, idx); }
                else if idx == BR_IDX as usize {self.get_angle_offset(59, idx); }
                else if idx == BL_IDX as usize {self.get_angle_offset(-59, idx); }
                else if idx == FL_IDX as usize {self.get_angle_offset(59, idx); }
            }
            DriveGlobalState::Sideways => {
                self.get_angle_offset(90, idx);
            }
            DriveGlobalState::SharpTurn {angle: global_angle} => {
                if self.turning {self.get_angle_offset(*global_angle, idx);}
                else {self.get_angle_offset(-(*global_angle), idx);}
            }
        };
    }
    fn get_angle_offset(&mut self, angle: i32, idx: usize) {
        match idx {
            FR_IDX => self.angle = angle + FR_OFFSET,
            FL_IDX => self.angle = angle + FL_OFFSET,
            BL_IDX => self.angle = angle + BL_OFFSET,
            BR_IDX => self.angle = angle + BR_OFFSET,
            _ => panic!(),
        }
    }
    fn create_msg(&mut self, idx: i32, global_int: i32) -> PivotSteer {
        let mut msg = PivotSteer::new();
        msg.idx = idx;
        msg.vel = self.vel;
        msg.angle = pos_to_angle(self.output_position) - index_to_offset(idx as usize);
        msg.drive_mode = EnumOrUnknown::from_i32(global_int);
        return msg
    }
}



#[derive(Copy, Clone, ethercrab_wire::EtherCrabWireRead)]
#[wire(bytes = 12)]
struct RecvObj {
    #[wire(bytes = 2)]
    status: u16,
    #[wire(bytes = 4)]
    position: i32,
    #[wire(bytes = 4)]
    velocity: i32,
    #[wire(bytes = 2)]
    torque: i16,
}

impl RecvObj {
    const ERR_MASK: u16 = 0x08;
}

#[derive(Copy, Clone, Debug, ethercrab_wire::EtherCrabWireWrite)]
#[wire(bytes = 8)]
struct WriteObj {
    #[wire(bytes = 2)]
    control: u16,
    #[wire(bytes = 4)]
    target_velocity: i32,
    #[wire(bytes = 1)]
    opmode: u8,
    #[wire(bytes = 1)]
    padding: u8,
}

impl WriteObj {
    fn new(control: u16, target_velocity: i32, opmode: u8) -> Self {
        Self {
            control,
            target_velocity,
            opmode,
            padding: 0,
        }
    }
}

impl core::fmt::Debug for RecvObj {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let cvp = CVP {
            position: self.position,
            velocity: self.velocity,
            torque: self.torque,
        };

        write!(f, "(0x{:02x}, {cvp:?})", self.status)
    }
}

impl UserState {
    #[allow(clippy::too_many_arguments)]
    fn update(
        &mut self,
        received: Option<ecat::DeviceResponse<'_, '_>>,
        maindevice: &ethercrab::MainDevice,
        retry_count: usize,
        timeout_duration: &io_uring::types::Timespec,
        tx_entries: &mut BTreeMap<u64, ecat::TxBuf>,
        sock: &ethercrab::std::RawSocketDesc,
        ring: &mut io_uring::IoUring,
        subdev: &mut ethercrab::SubDevice,
        idx: u16,
        identifier: Option<u8>,
        output_buf: &mut [u8],
        write_entry: impl Fn(u64) -> u64,
        timeout_entry: impl Fn(u64) -> u64,
    ) -> Result<Option<ecat::user::ControlFlow>, DynErr> {
        match self {
            Self::Idle => {
                //println!("attempting to start rx/tx");
                use ethercrab::EtherCrabWireWrite;
                let write_obj = WriteObj::new(0x0080, 0, 9);
                write_obj.pack_to_slice(output_buf).unwrap();

                //println!("send: {output_buf:?}");

                *self = Self::Test(0, MotorState::new(idx.into()));
                Ok(None)
            }
            Self::Test(step, state) => {
                let Some(ecat::DeviceResponse::Pdi(recv_bytes)) = received else {
                    return Ok(None);
                };

                if *step < 10000 {
                    *step += 1;
                }

                use ethercrab::EtherCrabWireRead;
                let recv = RecvObj::unpack_from_slice(recv_bytes).unwrap();
                let status = recv.status;

                state.output_vel = recv.velocity;
                state.output_position = recv.position;

                const MAX_VEL: i32 = 30;
                const VEL_MUL: i32 = 500;
                const ANGLE_DIFF: i32 = 4;

                //println!("{recv:?} {idx}");
                if idx == FR_IDX as u16 || idx == BR_IDX as u16|| idx == BL_IDX as u16 || idx == FL_IDX as u16 {
                    // this includes the offset
                    let desired_angle = state.angle;
                    let curr_angle = pos_to_angle(state.output_position);
                    let mut delta = desired_angle - curr_angle;
                    while (delta < -180) {
                        delta += 360;
                    }
                    while (delta > 180) {
                        delta -= 360;
                    }

                    state.vel = delta.signum() * MAX_VEL;
                    //if (delta.abs() < ANGLE_DIFF) {
                    //    state.vel = delta*10;
                    //}

                    //if delta.abs() <= ANGLE_DIFF && state.vel.abs() > 0 {
                    //    state.vel = state.vel - 1 * delta.signum();
                    //}

                    //if (state.ramping.cur_time_delta == state.ramping.time_gap) {
                    //    state.ramping.cur_time_delta = 0;
                    //    if delta.abs() <= ANGLE_DIFF && state.vel.abs() > 0 {
                    //        //state.vel = state.vel - 1 * delta.signum();
                    //        if state.vel >= 25 {
                    //            state.vel = state.vel - 1 * delta.signum();
                    //        } else if state.vel <= 25 && delta >= 0 {
                    //            state.vel = 25 * delta.signum();
                    //        } else if delta == 0 {
                    //            state.vel = 0;
                    //        }
                    //    } else if state.vel.abs() < MAX_VEL || state.vel.signum() != delta.signum() {
                    //        state.vel = state.vel + 1 * delta.signum();
                    //    }
                    //} else {
                    //    state.ramping.cur_time_delta += 1;
                    //}

                    //if state.vel == MAX_VEL {
                    //    println!("At max vel");
                    //}

                    const BREAK_ANGLE: i32 = 100;
                    let idx_offset = index_to_offset(idx as usize);
                    let mut displacement = curr_angle - idx_offset;
                    while displacement < -180 {
                        displacement += 360;
                    }
                    while displacement > 180 {
                        displacement -= 360;
                    }

                    //state.vel  = -30;

                    if displacement > BREAK_ANGLE && state.vel > 0 || displacement < -BREAK_ANGLE && state.vel < 0 {
                        state.vel = 0;
                    }
                    //if curr_angle - index_to_offset(idx as usize) > BREAK_ANGLE && state.vel > 0 {
                    //    state.vel = 0;
                    //    println!("stopping {}", curr_angle-index_to_offset(idx as usize));
                    //} else if curr_angle - index_to_offset(idx as usize) < -BREAK_ANGLE && state.vel < 0 {
                    //    state.vel = 0;
                    //    println!("stopping {}", curr_angle-index_to_offset(idx as usize));
                    //}
                    
                //println!("pos is {} curr is {} desired is {} cur vel is {} set vel is {} eqn vel is {} idx is {} delta is {}", state.output_position, curr_angle, desired_angle, state.output_vel, state.vel, state.vel * 500 , idx, delta);
                }

                if *step > 1500 && recv.status & RecvObj::ERR_MASK == RecvObj::ERR_MASK {
                    return Ok(Some(ecat::user::ControlFlow::Restart));
                } else if *step > 3500 && status != 0x1637 {
                    //*step = 0;
                    return Ok(Some(ecat::user::ControlFlow::Restart));
                }

                let step = *step;
                // ctrl tries to control the state of the motor - e.g. disengaging break
                let (ctrl, mut velocity) = if step < 500 {
                    (0x0080, 0)
                } else if step < 1500 {
                    (0x0006, 0)
                } else if step < 2500 {
                    (0x0007, 0)
                } else if step < 7500 {
                    (0x000F, 0)
                } else {
                    (0x000F, state.vel * 500)
                    //(0x000F, 15000) // clockwise
                    //(0x000F, -15000) // anticlockwise
                };

                use ethercrab::EtherCrabWireWrite;
                // 9 means velocity cmd
                let write_obj = WriteObj::new(ctrl, velocity, 9);
                write_obj.pack_to_slice(output_buf).unwrap();
                Ok(None)
            }
        }
    }
}

#[derive(Debug)]
pub struct CVP {
    pub position: i32,
    pub velocity: i32,
    pub torque: i16,
}
