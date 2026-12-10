"""Linux child entry point for supervised S0/S1 processes."""
import ctypes
import os
import signal
import sys


PR_SET_PDEATHSIG = 1


def run(parent, *command):
    libc = ctypes.CDLL(None, use_errno=True)
    if libc.prctl(PR_SET_PDEATHSIG, signal.SIGINT, 0, 0, 0) != 0:
        error = ctypes.get_errno()
        raise OSError(error, os.strerror(error))
    if os.getppid() != int(parent):
        raise SystemExit('控制台已退出，取消启动')
    os.execvpe(command[0], command, os.environ)


if __name__ == '__main__':
    run(*sys.argv[1:])
