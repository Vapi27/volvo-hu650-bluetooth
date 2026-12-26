"""Run esptool on a Mac whose CP210x driver rejects tcsetattr().

Measured 2026-10-11 (macOS, Darwin 27, Apple DriverKit AppleUSBSLCOM, CP2102):
every tcsetattr() on /dev/cu.usbserial-0001 fails with EINVAL, even re-applying the
attributes just read, and `stty -f <port> 115200` fails the same way. The macOS
speed ioctl IOSSIOSPEED works, and the port already comes up raw 8N1.

So: let tcsetattr fail quietly with EINVAL and set the speed through IOSSIOSPEED.
pyserial still sets non-standard rates with IOSSIOSPEED itself afterwards.
Usage: python -I tools/esptool_mac.py <esptool arguments>
"""
import errno
import fcntl
import runpy
import struct
import sys
import termios

IOSSIOSPEED = 0x80045402
_tcsetattr = termios.tcsetattr


def _tcsetattr_tolerant(fd, when, attrs):
    try:
        _tcsetattr(fd, when, attrs)
    except termios.error as e:
        if e.args[0] != errno.EINVAL:
            raise
        # On macOS the B* constants are the baud rates themselves.
        fcntl.ioctl(fd, IOSSIOSPEED, struct.pack("I", int(attrs[4])))


termios.tcsetattr = _tcsetattr_tolerant

# Second fault of the same driver, measured the same day: data sent TO the board
# arrives corrupted. Reads were byte-exact (two reads, same SHA), but the ROM loader
# rejected block 4 ("format of the received message is invalid") and the stub wrote
# pages of zeros. os.write() on this port returns after a partial 1 KB. So we send
# 256 bytes at a time and wait (tcdrain, which this driver does honour) before the
# next chunk: the driver never holds more than one chunk.
import serial.serialposix as _sp  # noqa: E402

_write = _sp.Serial.write
CHUNK = 256


def _write_chunked(self, data):
    view = memoryview(bytes(data))
    sent = 0
    for i in range(0, len(view), CHUNK):
        sent += _write(self, view[i:i + CHUNK])
        termios.tcdrain(self.fd)
    return sent


_sp.Serial.write = _write_chunked

# The actual cause of the corruption: esptool sets `port.timeout` before nearly
# every command, and pyserial answers each timeout change with a full
# _reconfigure_port(), which here means a new IOSSIOSPEED, i.e. a baud-rate
# reprogramming of the CP2102 while its own TX FIFO may still hold bytes (tcdrain
# only waits for the driver queue). pyserial implements timeouts with select(), not
# termios, so we reapply the port settings only when a line setting really changed.
_reconfigure = _sp.Serial._reconfigure_port


def _reconfigure_on_change(self, force_update=False):
    key = (self._baudrate, self._bytesize, self._parity, self._stopbits,
           self._rtscts, self._xonxoff)
    if getattr(self, "_hu650_applied", None) == key:
        return
    _reconfigure(self, force_update)
    self._hu650_applied = key


_sp.Serial._reconfigure_port = _reconfigure_on_change
sys.argv[0] = "esptool"
runpy.run_module("esptool", run_name="__main__", alter_sys=True)
