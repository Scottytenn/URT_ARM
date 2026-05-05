use crate::DynErr;
use io_uring::SubmissionQueue;
use udev_iouring_device_ctx::io_uring;

pub struct SendRecv {
    send: io_uring::squeue::Entry,
    send_timeout: io_uring::squeue::Entry,
    recv: io_uring::squeue::Entry,
    recv_timeout: io_uring::squeue::Entry,
}

impl SendRecv {
    pub fn queue(&self, q: &mut SubmissionQueue<'_>) -> Result<(), DynErr> {
        let Self {
            send,
            send_timeout,
            recv,
            recv_timeout,
        } = self;

        unsafe {
            q.push(send)?;
            q.push(send_timeout)?;
            q.push(recv)?;
            q.push(recv_timeout)?;
        }
        Ok(())
    }
}

use amber_aios::AiosMotor;
use std::os::fd::AsRawFd;

use io_uring::opcode::{LinkTimeout, Recv, Send};
use io_uring::types::Timespec;

pub fn setup_send_recv<
    'a,
    'b,
    const R: usize,
    const W: usize,
    C: amber_aios::cmds::SerializableCommand<'a>,
>(
    motor: &'b mut AiosMotor<R, W>,
    cmd: &'b C,
    read_timeout: &Timespec,
    write_timeout: &Timespec,
    extra_data: u32,
) -> SendRecv {
    let fd = motor.as_raw_fd();
    let addr = motor.sock_addr(C::PORT);
    let send = {
        use io_uring::squeue::Flags;
        use io_uring::types::Fd;

        // FIXME: good enough for now
        // we should only ever have valid json at this point
        let send_buf = unsafe { motor.serialize_cmd(cmd).unwrap_unchecked() };
        Send::new(Fd(fd), send_buf.as_ptr(), send_buf.len() as _)
            .dest_addr(addr.as_ptr())
            .dest_addr_len(addr.len())
            .build()
            .user_data((fd as u64) | (1 << 32))
            .flags(Flags::IO_LINK)
    };

    let send_timeout = LinkTimeout::new(write_timeout)
        .build()
        .user_data((fd as u64) | (1 << 32));

    let recv = {
        use io_uring::squeue::Flags;
        use io_uring::types::Fd;

        let recv_buf = motor.read_buf_mut();

        Recv::new(Fd(fd), recv_buf.as_mut_ptr(), recv_buf.len() as _)
            .build()
            .flags(Flags::IO_LINK)
            .user_data((fd as u64) | ((extra_data as u64) << 32))
    };
    let recv_timeout = LinkTimeout::new(read_timeout).build().user_data(fd as _);

    SendRecv {
        send,
        send_timeout,
        recv,
        recv_timeout,
    }
}
