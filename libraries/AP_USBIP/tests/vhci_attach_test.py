#!/usr/bin/env python3
'''
end-to-end check with the Linux kernel usbip client (vhci_hcd), no usbip
userspace tools needed. Imports each busid, hands its socket to vhci_hcd,
then (for the SITL fake CDC-ACM loopback devices) echoes through each
new /dev/ttyACMx.

  sudo python3 libraries/AP_USBIP/tests/vhci_attach_test.py [host] [busid ...] [--keep]

busids default to 1-1. Against SITL with AP_USBIP_SITL_HUB=1 use 1-1.1 1-1.2.
--keep leaves the devices attached (detach with: echo PORT > /sys/devices/platform/vhci_hcd.0/detach)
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
BUSIDS = args[1:] or ['1-1']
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


def attach(busid):
    '''import busid and hand it to vhci_hcd, returns (port, vid, socket)'''
    s = socket.create_connection((HOST, 3240), timeout=5)
    s.sendall(struct.pack('>HHI', 0x0111, 0x8003, 0) + busid.encode().ljust(32, b'\0'))
    _, code, status = struct.unpack('>HHI', recv_exact(s, 8))
    assert code == 3 and status == 0, 'import of %s refused' % busid
    udev = recv_exact(s, 312)
    busnum, devnum, speed = struct.unpack('>III', udev[288:300])
    vid, pid = struct.unpack('>HH', udev[300:304])
    print('imported %s %04x:%04x speed %u' % (busid, vid, pid, speed))
    s.settimeout(None)
    port = free_hs_port()
    with open(VHCI + '/attach', 'w') as f:
        f.write('%u %u %u %u' % (port, s.fileno(), (busnum << 16) | devnum, speed))
    print('attached %s on vhci port %u' % (busid, port))
    return port, vid, s


def echo(tty, msg):
    fd = os.open(tty, os.O_RDWR | os.O_NOCTTY)
    os.system('stty -F %s raw -echo' % tty)
    os.write(fd, msg)
    got = b''
    t0 = time.time()
    while len(got) < len(msg) and time.time() - t0 < 5:
        got += os.read(fd, 4096)
    os.close(fd)
    assert got == msg, 'echo mismatch on %s: %r' % (tty, got[:64])
    print('echo of %u bytes on %s ok' % (len(msg), tty))


before = set(glob.glob('/dev/ttyACM*'))
attached = [attach(b) for b in BUSIDS]

# only the SITL fake devices (vid 1209) loop bulk data back
loopbacks = sum(1 for _, vid, _ in attached if vid == 0x1209)
ttys = set()
for _ in range(50):
    ttys = set(glob.glob('/dev/ttyACM*')) - before
    if len(ttys) >= len(attached):
        break
    time.sleep(0.2)
print('new tty devices: %s' % (' '.join(sorted(ttys)) or 'none, check dmesg / lsusb'))

if loopbacks:
    assert len(ttys) >= loopbacks, 'expected %u new ttyACM' % loopbacks
    for i, tty in enumerate(sorted(ttys)):
        echo(tty, b'usbip loopback %u 0123456789' % i * 20)

if not KEEP:
    for port, _, _ in attached:
        with open(VHCI + '/detach', 'w') as f:
            f.write('%u' % port)
    print('detached')
print('VHCI TEST PASSED' if loopbacks else 'VHCI ATTACH DONE')
