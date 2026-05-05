use io_uring::types::Timespec;
use udev_iouring_device_ctx::io_uring;

// since rust (as of 13/07/24 doesnt support Copy for ranges atm, we gotta make our own
#[derive(Default, Clone, Copy, PartialEq, Eq)]
pub struct RangeInclusive<T> {
    pub start: T,
    pub end: T,
}

impl<T> RangeInclusive<T> {
    pub fn new(start: T, end: T) -> Self {
        Self { start, end }
    }

    pub fn contains(&self, item: &T) -> bool
    where
        T: std::cmp::PartialOrd,
    {
        *item >= self.start && *item <= self.end
    }
}

//FIXME: we should move all of the array stuff into one struct then pack all of the bit flags
//(LocalAxis, AxisKind, Direction, etc) to reduce space
pub struct ArmConfig<const N: usize> {
    pub axis_threshold: f64,
    pub task_axis_gain: f64,
    pub joint_axis_gain: f64,
    pub motor_threshold: f64,
    pub displacement: f64, //used in ik with pos
    pub epsilon: f64,      //min value that isnt considered 0
    pub linkage_lengths: [f64; N],
    pub gear_reductions: [f64; N],
    pub min_operating_velocities: [f64; N],
    pub encoder_offsets: [f64; N],
    pub enc_to_real: [f64; N],
    pub ts_axis_directions: [f64; N],
    pub qm_axis_directions: [f64; N],
    pub axis_kinds: [AxisKind; N],
    pub local_axis: [LocalAxis; N],
    pub local_direction: [Direction; N],
    pub joint_limits: [RangeInclusive<f64>; N],
    pub position_limits: [RangeInclusive<f64>; 6],
    pub send_timeout: Timespec,
    pub recv_timeout: Timespec,
    pub additional_delay: Option<Timespec>,
    pub operational_tolerance: f64,
}

impl<const N: usize> ArmConfig<N> {
    pub fn new(
        axis_threshold: f64,
        task_axis_gain: f64,
        joint_axis_gain: f64,
        motor_threshold: f64,
        displacement: f64,
        epsilon: f64,
        linkage_lengths: [f64; N],
        gear_reductions: [f64; N],
        min_operating_velocities: [f64; N],
        encoder_offsets: [f64; N],
        ts_axis_directions: [f64; N],
        qm_axis_directions: [f64; N],
        axis_kinds: [AxisKind; N],
        local_axis: [LocalAxis; N],
        local_direction: [Direction; N],
        joint_limits: [RangeInclusive<f64>; N],
        position_limits: [RangeInclusive<f64>; 6],
        send_timeout: Timespec,
        recv_timeout: Timespec,
        additional_delay: Option<Timespec>,
        enc_to_real: [f64; N],
        operational_tolerance: f64,
    ) -> Self {
        Self {
            enc_to_real,
            axis_threshold,
            task_axis_gain,
            joint_axis_gain,
            motor_threshold,
            displacement,
            epsilon,
            linkage_lengths,
            gear_reductions,
            min_operating_velocities,
            encoder_offsets,
            ts_axis_directions,
            qm_axis_directions,
            axis_kinds,
            local_axis,
            local_direction,
            joint_limits,
            position_limits,
            send_timeout,
            recv_timeout,
            additional_delay,
            operational_tolerance,
        }
    }

    pub fn linkage_length(&self, i: usize) -> f64 {
        *self.linkage_lengths.get(i).unwrap()
    }

    pub fn axis_kind(&self, i: usize) -> AxisKind {
        *self.axis_kinds.get(i).unwrap()
    }

    pub fn local_axis(&self, i: usize) -> LocalAxis {
        *self.local_axis.get(i).unwrap()
    }

    pub fn local_direction(&self, i: usize) -> Direction {
        *self.local_direction.get(i).unwrap()
    }

    pub fn input_to_output(&self, velocities: [f64; N]) -> [f64; N] {
        let mut i = 0;
        velocities.map(|vel| {
            let out = 2. * core::f64::consts::PI * vel / self.gear_reductions[i];
            i += 1;
            out
        })
    }

    pub fn output_to_input(&self, velocities: [f64; N]) -> [f64; N] {
        let mut i = 0;
        velocities.map(|vel| {
            let out = 0.5 * self.gear_reductions[i] * vel / core::f64::consts::PI;
            i += 1;
            out
        })
    }
}

const DEFAULT_TIMEOUT: Timespec = Timespec::new().nsec(100000000);

impl<const N: usize> Default for ArmConfig<N> {
    fn default() -> Self {
        let linkage_lengths = [0.; N];
        let gear_reductions = [0.; N];
        let encoder_offsets = [0.; N];
        let ts_axis_directions = [0.; N];
        let qm_axis_directions = [0.; N];
        let min_operating_velocities = [0.; N];
        let axis_kinds = [AxisKind::Revolute; N];
        let local_axis = [LocalAxis::X; N];
        let local_direction = [Direction::Pos; N];
        let joint_limits = [RangeInclusive::new(0., 0.); N];
        let enc_to_real = [1.; N];
        let operational_tolerance = 0.05;

        Self {
            axis_threshold: Default::default(),
            task_axis_gain: Default::default(),
            joint_axis_gain: Default::default(),
            motor_threshold: Default::default(),
            displacement: Default::default(),
            epsilon: Default::default(),
            enc_to_real,
            linkage_lengths,
            gear_reductions,
            min_operating_velocities,
            encoder_offsets,
            ts_axis_directions,
            qm_axis_directions,
            axis_kinds,
            local_axis,
            local_direction,
            joint_limits,
            position_limits: Default::default(),
            send_timeout: DEFAULT_TIMEOUT,
            recv_timeout: DEFAULT_TIMEOUT,
            additional_delay: None,
            operational_tolerance,
        }
    }
}

#[derive(Clone, Copy)]
pub enum AxisKind {
    //anything that can rotate
    Revolute,
    //smth like an actuator
    Prismatic,
}

/// NOTE: this is *LOCAL* axis rotation compared to the previous link , not absolute
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LocalAxis {
    X,
    Y,
    Z,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    Pos,
    Neg,
}

impl Direction {
    pub(crate) fn as_bits(self) -> u8 {
        match self {
            Self::Pos => 0,
            Self::Neg => 1,
        }
    }

    pub fn correct_axis(self, v: f64) -> f64 {
        //direction either returns a 1 if its negative or 0 if its positive
        //that value is then shifted to the floating points sign bit
        //and then apply xor to effectively negate the length
        //(we save a multiplication, and dont need to store an entire f64, and instead 1 bit)
        let bits = v.to_bits() ^ ((self.as_bits() as u64) << 63);
        f64::from_bits(bits)
    }
}
