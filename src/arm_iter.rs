use crate::arm::Arm;
use crate::arm_ref::ArmMotorRef;

impl<'a, const N: usize, const R: usize, const W: usize> IntoIterator
    for &'a crate::arm::Arm<N, R, W>
{
    type Item = ArmMotorRef<'a, R, W>;
    type IntoIter = ArmIter<'a, N, R, W>;

    fn into_iter(self) -> Self::IntoIter {
        ArmIter::new(self)
    }
}

pub struct ArmIter<'a, const N: usize, const R: usize, const W: usize> {
    r: &'a Arm<N, R, W>,
    idx: usize,
}

impl<'a, const N: usize, const R: usize, const W: usize> ArmIter<'a, N, R, W> {
    pub(crate) fn new(r: &'a Arm<N, R, W>) -> Self {
        Self { r, idx: 0 }
    }
}

impl<'a, const N: usize, const R: usize, const W: usize> Iterator for ArmIter<'a, N, R, W> {
    type Item = ArmMotorRef<'a, R, W>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.idx == N {
            return None;
        }

        //SAFETY: idx <= N are always valid
        let mref = unsafe { self.r.motor_unchecked(self.idx) };

        let next = ArmMotorRef::new(mref, self.idx);

        self.idx += 1;
        Some(next)
    }
}
