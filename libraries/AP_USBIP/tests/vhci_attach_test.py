#!/usr/bin/env python3
'''
end-to-end check with the Linux kernel usbip client (vhci_hcd), no usbip
userspace tools needed. Imports busid 1-1, hands the socket to vhci_hcd,
then (for the SITL fake CDC-ACM device) echoes through /dev/ttyACMx.

  sudo python3 libraries/AP_USBIP/tests/vhci_attach_test.py [host] [--keep]

--keep leaves the device attached (detach with: echo PORT > /sys/devices/platform/vhci_hcd.0/detach)
'''
import glob
import os
import socket
import struct
import sys
import time

VHCI = '/sys/devices/platform/vhci_hcd.0'
args = [a for a in sys.argv[1:] if not a.startswith('--')]
HOST = args[0] if args else '127.0.0.1'
KEEP = '--keep' in sys.argv


def recv_exact(s, n):
    b = b''
    while len(b) < n:
        c = s.recv(n - len(b))
        assert c, 'connection closed'
        b += c
    return b


def free_hs_port():
    # status columns: hub port sta spd dev sockfd local_busid
    for line in open(VHCI + '/status').read().splitlines()[1:]:
        f = line.split()
        if f[0] == 'hs' and int(f[2]) == 4:  # VDEV_ST_NULL
            return int(f[1])
    raise RuntimeError('no free vhci high-speed port')


before = set(glob.glob('/dev/ttyACM*'))
s = socket.create_connection((HOST, 3240), timeout=5)
s.sendall(struct.pack('>HHI', 0x0111, 0x8003, 0) + b'1-1'.ljust(32, b'\0'))
_, code, status = struct.unpack('>HHI', recv_exact(s, 8))
assert code == 3 and status == 0, 'import refused'
udev = recv_exact(s, 312)
busnum, devnum, speed = struct.unpack('>III', udev[288:300])
vid, pid = struct.unpack('>HH', udev[300:304])
print('imported %04x:%04x speed %u' % (vid, pid, speed))
s.settimeout(None)

port = free_hs_port()
with open(VHCI + '/attach', 'w') as f:
    f.write('%u %u %u %u' % (port, s.fileno(), (busnum << 16) | devnum, speed))
print('attached on vhci port %u' % port)

# only the SITL fake device (1209:0001) loops bulk data back
LOOPBACK = (vid, pid) == (0x1209, 0x0001)
tty = None
for _ in range(50):
    new = set(glob.glob('/dev/ttyACM*')) - before
    if new:
        tty = new.pop()
        break
    time.sleep(0.2)

if tty is None:
    print('no new ttyACM, check dmesg / lsusb')
else:
    print('device enumerated as %s' % tty)
if tty is not None and LOOPBACK:
    fd = os.open(tty, os.O_RDWR | os.O_NOCTTY)
    os.system('stty -F %s raw -echo' % tty)
    msg = b'usbip loopback 0123456789' * 20
    os.write(fd, msg)
    got = b''
    t0 = time.time()
    while len(got) < len(msg) and time.time() - t0 < 5:
        got += os.read(fd, 4096)
    os.close(fd)
    assert got == msg, 'echo mismatch: %r' % got[:64]
    print('echo of %u bytes ok' % len(msg))

if not KEEP:
    with open(VHCI + '/detach', 'w') as f:
        f.write('%u' % port)
    print('detached')
print('VHCI TEST PASSED' if tty and LOOPBACK else 'VHCI ATTACH DONE')
