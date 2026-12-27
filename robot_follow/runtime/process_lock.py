"""Cross-platform, nonblocking file ownership for local hardware processes."""
import os


def exclusive_lock(path, busy_message):
    """Keep the file handle open until the owner exits or releases it."""
    handle = path.open('a+b')
    try:
        if os.name == 'nt':
            import msvcrt
            handle.seek(0)
            msvcrt.locking(handle.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as exc:
        handle.close()
        raise RuntimeError(busy_message) from exc
    return handle
