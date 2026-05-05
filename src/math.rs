use crate::arm_config::{ArmConfig, AxisKind, LocalAxis};
use dual_quaternion::DualQuaternion;
use nalgebra::base::allocator::Allocator as NAlloc;
use nalgebra::SMatrix as Mtx;
use nalgebra::SVector as SVec;
use nalgebra::{Const, DefaultAllocator, DimMin, DimSub, ToTypenum};

#[derive(Clone, Copy, Debug)]
pub struct Jacobian<const N: usize> {
    inner: Mtx<f64, 6, N>,
}

#[derive(Clone, Copy, Debug)]
pub struct InvJacobian<const N: usize> {
    inner: Mtx<f64, N, 6>,
}

impl<const N: usize> InvJacobian<N> {
    pub fn mtx(&self) -> &Mtx<f64, N, 6> {
        &self.inner
    }
}

impl<const N: usize> Jacobian<N> {
    pub fn from_joint_angles(angles: &[f64; N], config: &ArmConfig<N>) -> Self {
        let mut inner = Mtx::<f64, 6, N>::identity();

        if N == 0 {
            return Self { inner };
        }

        let mut quat = quat_from_val(config, &angles, 0);
        inner.set_column(0, &quat_to_vec6(quat, config, 0));

        for i in 1..N {
            let q = quat_from_val(config, &angles, i);
            quat = dual_quaternion::mul(quat, q);
            inner.set_column(i, &quat_to_vec6(quat, config, 0))
        }

        Self { inner }
    }

    pub fn end_effector_pose(&self) -> SVec<f64, 6> {
        self.inner.column(N).into()
    }
}

fn quat_from_val<const N: usize>(
    config: &ArmConfig<N>,
    angles: &[f64; N],
    idx: usize,
) -> DualQuaternion<f64> {
    match config.axis_kind(idx) {
        AxisKind::Revolute => {
            let translation = revolute::local_translation(config, idx);
            let rot = revolute::local_rotation(config, angles, idx);
            dual_quaternion::from_rotation_and_translation(rot, translation)
        }
        AxisKind::Prismatic => {
            let rot = quaternion::id();
            let translation = prismatic::local_translation(config, idx);

            dual_quaternion::from_rotation_and_translation(rot, translation)
        }
    }
}

pub(crate) mod prismatic {
    pub use super::*;
    pub fn local_translation<const N: usize>(config: &ArmConfig<N>, idx: usize) -> [f64; 3] {
        let len = config.linkage_length(idx);
        let axis = config.local_axis(idx);

        match axis {
            LocalAxis::X => [len, 0., 0.],
            LocalAxis::Y => [0., len, 0.],
            LocalAxis::Z => [0., 0., len],
        }
    }
}

pub(crate) mod revolute {
    pub use super::*;
    pub fn local_translation<const N: usize>(config: &ArmConfig<N>, idx: usize) -> [f64; 3] {
        let length = *config.linkage_lengths.get(idx).unwrap();
        let axis = config.local_axis(idx);
        // since were not dealing with dynamic local positions rather than statics,
        // the movement vector local to the previous frame can be used when calculating the angle quat.

        match axis {
            LocalAxis::X => [length, 0., 0.],
            LocalAxis::Y => [0., length, 0.],
            LocalAxis::Z => [0., 0., length],
        }
    }

    pub fn local_rotation<const N: usize>(
        config: &ArmConfig<N>,
        angles: &[f64; N],
        idx: usize,
    ) -> quaternion::Quaternion<f64> {
        let angle = angles[idx];
        let dir = config.local_direction(idx);
        let axis = config.local_axis(idx);

        let angle = dir.correct_axis(angle);

        let rotm = match axis {
            LocalAxis::X => rotations::x(angle),
            LocalAxis::Y => rotations::y(angle),
            LocalAxis::Z => rotations::z(angle),
        };

        //FIXME: hardcode the quaternions here instead of going between rotation matricies and rot quats
        rotm_to_quat(rotm, config)
    }

    pub mod rotations {
        pub fn x(angle: f64) -> [[f64; 3]; 3] {
            let c = angle.cos();
            let s = angle.sin();
            [[1., 0., 0.], [0., c, -s], [0., s, c]]
        }

        pub fn y(angle: f64) -> [[f64; 3]; 3] {
            let s = angle.sin();
            let c = angle.cos();

            [[c, 0., s], [0., 1., 0.], [-s, 0., c]]
        }

        pub fn z(angle: f64) -> [[f64; 3]; 3] {
            let s = angle.sin();
            let c = angle.cos();
            [[c, -s, 0.], [s, c, 0.], [0., 0., 1.]]
        }
    }

    fn normalize_rotm(mtx: &[[f64; 3]; 3], idx: usize) -> f64 {
        let (o1, o2) = match idx {
            0 => (1, 2),
            1 => (0, 2),
            2 => (0, 1),
            // all of the indices are hard coded and will never be > 2
            _ => unsafe { core::hint::unreachable_unchecked() },
        };

        mtx[idx][idx] - mtx[o1][o1] - mtx[o2][o2]
    }

    fn rotm_to_quat<const N: usize>(
        mtx: [[f64; 3]; 3],
        config: &ArmConfig<N>,
    ) -> quaternion::Quaternion<f64> {
        //implementation taken straight from matlab: https://github.com/robotology-legacy/mex-wholebodymodel/blob/master/mex-wholebodymodel/matlab/utilities/%2BWBM/%2Butilities/rotm2quat.m (note that matlab indexes by 1)

        let epsilon = config.epsilon;

        let trace = mtx[0][0] + mtx[1][1] + mtx[2][2];

        let calc_sinv = |v: f64| 0.25 * v.recip();
        let add_recip = |i: usize, j: usize| mtx[i][j] + mtx[j][i];
        let sub_recip = |i: usize, j: usize| mtx[i][j] - mtx[j][i];
        let scalar = |s: f64| 0.5 * (s + 1.).sqrt();

        if trace > epsilon {
            let w = scalar(trace);
            let s_inv = calc_sinv(w);

            let x = s_inv * sub_recip(2, 1);
            let y = s_inv * sub_recip(0, 2);
            let z = s_inv * sub_recip(1, 0);

            (w, [x, y, z])
        } else if trace < -epsilon {
            // getting the largest scalar along the trace to then normalize the rest of the vector components
            if mtx[0][0] > mtx[1][1] && mtx[0][0] > mtx[2][2] {
                let x = scalar(normalize_rotm(&mtx, 0));
                let s_inv = calc_sinv(x);

                let w = s_inv * add_recip(2, 1);

                let y = s_inv * add_recip(1, 0);
                let z = s_inv * add_recip(2, 0);

                (w, [x, y, z])
            } else if mtx[1][1] > mtx[2][2] {
                let y = scalar(normalize_rotm(&mtx, 1));
                let s_inv = calc_sinv(y);

                let w = s_inv * sub_recip(0, 2);

                let x = s_inv * add_recip(1, 0);
                let z = s_inv * add_recip(2, 1);

                (w, [x, y, z])
            } else {
                let z = scalar(normalize_rotm(&mtx, 2));
                let s_inv = calc_sinv(z);

                let w = s_inv * sub_recip(1, 0);

                let x = s_inv * add_recip(2, 0);
                let y = s_inv * add_recip(2, 1);
                (w, [x, y, z])
            }
        } else {
            quaternion::id()
        }
    }
}

fn quat_to_vec6<const N: usize>(
    quat: dual_quaternion::DualQuaternion<f64>,
    config: &ArmConfig<N>,
    idx: usize,
) -> SVec<f64, 6> {
    let tvec = dual_quaternion::get_translation(quat);

    let quat = dual_quaternion::get_rotation(quat);

    // NOTE: we have also already normalized our orientation during fk
    // so we dont need to do it here again.
    let rvec = match config.local_axis(idx) {
        LocalAxis::X => quat_rot::x(quat),
        LocalAxis::Y => quat_rot::y(quat),
        LocalAxis::Z => quat_rot::z(quat),
    };
    let [x, y, z] = tvec;
    let [t, o, p] = rvec;

    SVec::<f64, 6>::new(x, y, z, t, o, p)
}

pub(crate) mod quat_rot {
    pub fn x(quat: quaternion::Quaternion<f64>) -> [f64; 3] {
        let w = quat.0;
        let [x, y, z] = quat.1;

        // first column of the rotation mtx
        // translated from quat
        let r0_0 = 2. * (w * w + x * x) - 1.;
        let r1_0 = 2. * (x * x + w * z);
        let r2_0 = 2. * (x * z - w * y);

        [r0_0, r1_0, r2_0]
    }

    pub fn y(quat: quaternion::Quaternion<f64>) -> [f64; 3] {
        let w = quat.0;
        let [x, y, z] = quat.1;

        // second column of the rotation mtx
        // translated from quat
        let r0_1 = 2. * (x * y - w * z);
        let r1_1 = 2. * (w * w + y * y) - 1.;
        let r2_1 = 2. * (y * z + w * x);

        [r0_1, r1_1, r2_1]
    }

    pub fn z(quat: quaternion::Quaternion<f64>) -> [f64; 3] {
        let w = quat.0;
        let [x, y, z] = quat.1;

        // third column of the rotation mtx
        // translated from quat
        let r0_2 = 2. * (x * z + w * y);
        let r1_2 = 2. * (y * z - w * x);
        let r2_2 = 2. * (w * w + z * z) - 1.;

        [r0_2, r1_2, r2_2]
    }
}

impl<const N: usize> Jacobian<N> {
    pub fn inv(self, epsilon: f64) -> InvJacobian<N>
    where
        Const<N>: ToTypenum,
        Const<6>: DimMin<Const<N>>,
        <Const<6> as DimMin<Const<N>>>::Output: DimSub<Const<1>>,

        DefaultAllocator: NAlloc<f64, <<Const<6> as DimMin<Const<N>>>::Output as DimSub<Const<1>>>::Output>
            + NAlloc<f64, <Const<6> as DimMin<Const<N>>>::Output, Const<N>>
            + NAlloc<f64, Const<6>, <Const<6> as DimMin<Const<N>>>::Output>
            + NAlloc<f64, <Const<6> as DimMin<Const<N>>>::Output>,
    {
        let inner = self.inner;
        // SAFETY: only errors if the epsilon is less than 0
        // which good thing for us should never happen
        let inner = unsafe { inner.pseudo_inverse(epsilon).unwrap_unchecked() };

        InvJacobian { inner }
    }
}
