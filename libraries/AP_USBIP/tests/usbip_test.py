#!/usr/bin/env python3
'''
protocol check for AP_USBIP against the SITL fake CDC-ACM loopback device.

  ./waf configure --board sitl_periph_universal --extra-hwdef=libraries/AP_USBIP/tests/sitl_usbip.hwdef
  ./waf AP_Periph
  run build/sitl_periph_universal/bin/AP_Periph with a sim feeding it state, then:
  python3 libraries/AP_USBIP/tests/usbip_test.py [host] [--hub]

--hub: run AP_Periph with AP_USBIP_SITL_HUB=1, which puts a fake 2 port
hub on the root port with loopback devices 1-1.1 and 1-1.2 behind it
'''
import socket
import struct
import sys

args = [a for a in sys.argv[1:] if not a.startswith('--')]
HOST = args[0] if args else '127.0.0.1'
HUB = '--hub' in sys.argv
PORT = 3240


def conn():
    return socket.create_connection((HOST, PORT), timeout=5)


def recv_exact(s, n):
    b = b''
    while len(b) < n:
        c = s.recv(n - len(b))
        assert c, 'connection closed'
        b += c
    return b


def submit(s, seq, ep, dir_in, length, setup=b'\0' * 8, data=b'', flags=0):
    s.sendall(struct.pack('>IIIII', 1, seq, 0x10001, dir_in, ep) +
              struct.pack('>IiiiI', flags, length, 0, 0, 0) + setup + data)


def unlink(s, seq, victim):
    s.sendall(struct.pack('>IIIIII', 2, seq, 0x10001, 0, 0, victim) + bytes(24))


def reply(s):
    '''returns (command, seqnum, status, data)'''
    h = recv_exact(s, 48)
    cmd, seq = struct.unpack('>II', h[:8])
    if cmd == 4:
        return cmd, seq, struct.unpack('>i', h[20:24])[0], b''
    assert cmd == 3, cmd
    status, actual = struct.unpack('>ii', h[20:28])
    return cmd, seq, status, actual


# busid -> pid of the fake CDC loopback devices the server should export
EXPECTED = {b'1-1.1': 0x0002, b'1-1.2': 0x0003} if HUB else {b'1-1': 0x0001}


def devlist():
    s = conn()
    s.sendall(struct.pack('>HHI', 0x0111, 0x8005, 0))
    ver, code, status, ndev = struct.unpack('>HHII', recv_exact(s, 12))
    assert (ver, code, status) == (0x0111, 0x0005, 0)
    found = {}
    for _ in range(ndev):
        udev = recv_exact(s, 312)
        busid = udev[256:288].rstrip(b'\0')
        devnum, = struct.unpack('>I', udev[292:296])
        vid, pid = struct.unpack('>HH', udev[300:304])
        nintf = udev[311]
        intfs = [recv_exact(s, 4) for _ in range(nintf)]
        assert vid == 0x1209, hex(vid)
        assert [i[0] for i in intfs] == [0x02, 0x0A], intfs
        found[busid] = (pid, devnum)
    s.close()
    assert {b: p for b, (p, _) in found.items()} == EXPECTED, found
    assert len({d for _, d in found.values()}) == len(found), 'devnums not unique'
    print('devlist ok')


def import_dev(busid):
    s = conn()
    s.sendall(struct.pack('>HHI', 0x0111, 0x8003, 0) + busid.ljust(32, b'\0'))
    ver, code, status = struct.unpack('>HHI', recv_exact(s, 8))
    assert code == 0x0003
    if status != 0:
        s.close()
        return None
    udev = recv_exact(s, 312)
    assert udev[256:288].rstrip(b'\0') == busid
    return s


def loopback(s, seq, data):
    '''bulk OUT then bulk IN on a fake CDC device, returns what came back'''
    submit(s, seq, 2, 0, len(data), data=data)
    submit(s, seq + 1, 2, 1, 64)
    got = {}
    for _ in range(2):
        cmd, rseq, status, actual = reply(s)
        assert status == 0, (rseq, status)
        got[rseq] = recv_exact(s, actual) if rseq == seq + 1 else actual
    return got[seq + 1]


def main():
    devlist()
    assert import_dev(b'9-9') is None
    if HUB:
        assert import_dev(b'1-1') is None, 'the hub itself must not be importable'
    busids = sorted(EXPECTED)
    s = import_dev(busids[0])
    assert s is not None
    # every other device can be imported by its own client at the same time
    others = [import_dev(b) for b in busids[1:]]
    assert None not in others
    print('import ok')

    # a second client can list but not import while attached
    devlist()
    assert import_dev(busids[0]) is None
    print('second client refused ok')

    # GET_DESCRIPTOR(device)
    submit(s, 1, 0, 1, 18, setup=bytes([0x80, 6, 0, 1, 0, 0, 18, 0]))
    cmd, seq, status, actual = reply(s)
    assert (seq, status, actual) == (1, 0, 18), (seq, status, actual)
    desc = recv_exact(s, actual)
    assert desc[0] == 18 and desc[1] == 1
    print('control IN ok')

    # SET_ADDRESS is absorbed by the server
    submit(s, 2, 0, 0, 0, setup=bytes([0, 5, 7, 0, 0, 0, 0, 0]))
    assert reply(s)[1:3] == (2, 0)
    print('set_address ok')

    # bulk IN waits (NAK) until bulk OUT supplies data
    submit(s, 3, 2, 1, 64)
    submit(s, 4, 2, 0, 5, data=b'hello')
    got = {}
    for _ in range(2):
        cmd, seq, status, actual = reply(s)
        assert status == 0, (seq, status)
        got[seq] = recv_exact(s, actual) if seq == 3 else actual
    assert got == {3: b'hello', 4: 5}, got
    print('bulk loopback ok')

    # URBs on one endpoint complete in order
    submit(s, 5, 2, 1, 64)
    submit(s, 6, 2, 1, 64)
    submit(s, 7, 2, 0, 6, data=b'abcdef')
    order = []
    for _ in range(2):
        cmd, seq, status, actual = reply(s)
        order.append(seq)
        if seq != 7:
            assert recv_exact(s, actual) == b'abcdef'
    assert order == [7, 5], order
    print('in-order ok')

    # unlink a pending URB: RET_UNLINK -ECONNRESET and no RET_SUBMIT for it
    unlink(s, 8, 6)
    assert reply(s) == (4, 8, -104, b''), 'unlink pending'
    submit(s, 9, 1, 1, 8)
    unlink(s, 10, 9)
    assert reply(s) == (4, 10, -104, b''), 'unlink interrupt'
    # unlink of an already completed URB returns 0
    unlink(s, 11, 4)
    assert reply(s) == (4, 11, 0, b'')
    print('unlink ok')

    # unknown endpoint stalls
    submit(s, 12, 5, 1, 8)
    assert reply(s)[1:3] == (12, -32)
    # short read with URB_SHORT_NOT_OK
    submit(s, 13, 2, 1, 64, flags=1)
    submit(s, 14, 2, 0, 3, data=b'xyz')
    res = {}
    for _ in range(2):
        cmd, seq, status, actual = reply(s)
        res[seq] = status
        if seq == 13:
            recv_exact(s, actual)
    assert res == {13: -121, 14: 0}, res
    print('errors ok')

    # devices behind the hub keep separate data, and the first still works afterwards
    for i, o in enumerate(others):
        assert loopback(o, 100, b'other %u' % i) == b'other %u' % i
    assert loopback(s, 100, b'first') == b'first'
    if others:
        print('independent devices ok')

    for o in others:
        o.close()
    s.close()
    print('ALL PASSED')


if __name__ == '__main__':
    main()
