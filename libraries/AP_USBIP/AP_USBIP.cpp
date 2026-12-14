/*
  USB/IP server, see AP_USBIP.h

  Wire format (all big endian) is the Linux usbip protocol, version 0x0111:
  https://docs.kernel.org/usb/usbip_protocol.html
 */

#include "AP_USBIP.h"

#if AP_USBIP_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_HAL/utility/sparse-endian.h>
#include <AP_Common/ExpandingString.h>
#include <GCS_MAVLink/GCS.h>
#include <stdio.h>
#include <string.h>

extern const AP_HAL::HAL& hal;

#define USBIP_VERSION      0x0111
#define OP_REQ_DEVLIST     0x8005
#define OP_REP_DEVLIST     0x0005
#define OP_REQ_IMPORT      0x8003
#define OP_REP_IMPORT      0x0003
#define CMD_SUBMIT         1
#define CMD_UNLINK         2
#define RET_SUBMIT         3
#define RET_UNLINK         4
#define URB_SHORT_NOT_OK   0x0001
#define URB_ZERO_PACKET    0x0040
#define USBIP_ESHUTDOWN    (-108)

#define BUSNUM             1
#define UDEV_LEN           312
#define HDR_LEN            48

// hub port status bits and features (USB 2.0 chapter 11)
#define HUB_PORT_CONNECTION    0x0001
#define HUB_PORT_ENABLE        0x0002
#define HUB_PORT_LOW_SPEED     0x0200
#define HUB_C_CONNECTION       0x0001
#define HUB_C_ENABLE           0x0002
#define HUB_C_RESET            0x0010
#define FEAT_PORT_RESET        4
#define FEAT_PORT_POWER        8
#define FEAT_C_PORT_CONNECTION 16
#define FEAT_C_PORT_ENABLE     17
#define FEAT_C_PORT_RESET      20

static_assert(AP_USBIP_MAX_DEVS >= 1 && AP_USBIP_MAX_DEVS < AP_USBIP_HCD::MAX_ADDR, "AP_USBIP_MAX_DEVS");

using EpType = AP_USBIP_HCD::EpType;

AP_USBIP *AP_USBIP::_singleton;

void AP_USBIP::init()
{
    _singleton = this;
    hcd = AP_USBIP_HCD_create();
    if (hcd == nullptr ||
        !hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AP_USBIP::thread, void),
                                      "usbip", 4096, AP_HAL::Scheduler::PRIORITY_IO, 0)) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "usbip: init failed");
    }
}

/*
  for @SYS/usbip.txt (the web UI). ponytail: reads devs without a lock
  while the server thread may be changing them; a device mid
  (re)enumeration can show stale ids for one refresh
 */
// trace of the first USB host events after a client imports a device, read from @SYS/usbip_trace.txt
struct UsbipDbgEv { uint32_t t, a, b; uint8_t ci; char ev; };
UsbipDbgEv usbip_dbg[1000];
uint16_t usbip_dbg_n;
bool usbip_dbg_on;

void AP_USBIP::device_list(ExpandingString &s) const
{
    // header line so the file is never empty, which @SYS reports as missing
    s.printf("# busid vid pid speed state<TAB>manufacturer<TAB>product\n");
    for (const auto &d : devs) {
        if (d.exported()) {
            s.printf("%s %04x %04x %u %s\t%s\t%s\n", d.busid, le16toh_ptr(&d.dev_desc[8]), le16toh_ptr(&d.dev_desc[10]),
                     unsigned(d.speed), d.client != nullptr ? "in-use" : "available", d.manufacturer, d.product);
        }
    }
}

// the event trace, kept out of device_list() which the web UI polls every second
void AP_USBIP::device_trace(ExpandingString &s) const
{
    s.printf("# usbip trace, %u events\n", usbip_dbg_n);
    for (uint16_t i=0; i<usbip_dbg_n; i++) {
        const auto &e = usbip_dbg[i];
        s.printf("%lu %c %u %08lx %08lx\n", (unsigned long)e.t, e.ev, e.ci, (unsigned long)e.a, (unsigned long)e.b);
    }
}

bool AP_USBIP::read_exact(SocketAPM *s, void *buf, uint32_t len)
{
    uint8_t *p = (uint8_t *)buf;
    while (len > 0) {
        const ssize_t n = s->recv(p, len, 2000);
        if (n <= 0) {
            return false;
        }
        p += n;
        len -= n;
    }
    return true;
}

bool AP_USBIP::send_all(SocketAPM *s, const void *buf, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)buf;
    const uint32_t t0 = AP_HAL::millis();
    while (len > 0) {
        const ssize_t n = s->send(p, len);
        if (n > 0) {
            p += n;
            len -= n;
            continue;
        }
        if (AP_HAL::millis() - t0 > 5000) {
            return false;
        }
        s->pollout(10);
    }
    return true;
}

/*
  run one control transfer on ep0 to completion, for our own enumeration
  and hub handling. Returns bytes transferred or a negative errno
 */
int32_t AP_USBIP::ctrl_sync(uint8_t addr, uint8_t mps, bool ls, uint8_t req_type, uint8_t req, uint16_t value, uint16_t index, uint8_t *buf, uint16_t len)
{
    AP_USBIP_HCD::Xfer x {};
    x.addr = addr;
    x.ls = ls;
    x.mps = mps;
    x.ep = req_type & 0x80;
    x.type = EpType::CTRL;
    x.setup[0] = req_type;
    x.setup[1] = req;
    put_le16_ptr(&x.setup[2], value);
    put_le16_ptr(&x.setup[4], index);
    put_le16_ptr(&x.setup[6], len);
    x.buf = buf;
    x.len = len;
    const uint32_t t0 = AP_HAL::millis();
    bool started = false;
    while (AP_HAL::millis() - t0 < 1000) {
        if (!started) {
            started = hcd->start(x);
        }
        hcd->poll();
        if (started && x.done) {
            return x.status < 0 ? x.status : int32_t(x.actual);
        }
        hal.scheduler->delay_microseconds(100);
    }
    if (started) {
        hcd->cancel(x);
    }
    return USBIP_ETIME;
}

// fetch the config descriptor whose bConfigurationValue is value
bool AP_USBIP::load_config(Dev &d, uint8_t value)
{
    for (uint8_t i=0; i<d.dev_desc[17]; i++) {
        uint8_t hdr[9];
        if (ctrl_sync(d, 0x80, 6, 0x0200 | i, 0, hdr, sizeof(hdr)) != sizeof(hdr)) {
            return false;
        }
        if (hdr[5] != value && value != 0) {
            continue;
        }
        const uint16_t total = le16toh_ptr(&hdr[2]);
        if (total > sizeof(d.cfg) || ctrl_sync(d, 0x80, 6, 0x0200 | i, 0, d.cfg, total) != total) {
            return false;
        }
        d.cfg_len = total;
        return true;
    }
    return false;
}

/*
  a freshly reset device answers on address 0: give it its address
  (index+1) and select its first configuration, leaving it in the same
  state a Linux usbip host would export it in
 */
bool AP_USBIP::enumerate(Dev &d)
{
    const uint8_t addr = uint8_t(&d - devs) + 1;
    d.addr = 0;
    d.cfg_len = 0;
    memset(d.dev_desc, 0, sizeof(d.dev_desc));
    const bool ls = d.speed == AP_USBIP_HCD::SPEED_LOW;
    if (ctrl_sync(0, 8, ls, 0x80, 6, 0x0100, 0, d.dev_desc, 8) != 8) {
        return false;
    }
    if (ctrl_sync(0, d.dev_desc[7], ls, 0x00, 5, addr, 0, nullptr, 0) != 0) {
        return false;
    }
    d.addr = addr;
    hal.scheduler->delay(10);
    if (ctrl_sync(d, 0x80, 6, 0x0100, 0, d.dev_desc, sizeof(d.dev_desc)) != sizeof(d.dev_desc) ||
        !load_config(d, 0) ||
        ctrl_sync(d, 0x00, 9, d.cfg[5], 0, nullptr, 0) != 0) {
        return false;
    }
    d.cur_config = d.cfg[5];
    memset(d.alt, 0, sizeof(d.alt));
    hcd->reset_all_toggles(d.addr);

    // names for the device list, in the first language the device offers
    uint8_t langs[4];
    const uint16_t lang = ctrl_sync(d, 0x80, 6, 0x0300, 0, langs, sizeof(langs)) == sizeof(langs) ? le16toh_ptr(&langs[2]) : 0x0409;
    read_string(d, d.dev_desc[14], lang, d.manufacturer, sizeof(d.manufacturer));
    read_string(d, d.dev_desc[15], lang, d.product, sizeof(d.product));
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "usbip: %s %s %04x:%04x ready", d.busid, d.is_hub() ? "hub" : "device",
                  le16toh_ptr(&d.dev_desc[8]), le16toh_ptr(&d.dev_desc[10]));
    return true;
}

// read a string descriptor as printable ASCII (others become '?'), empty if the device has none
void AP_USBIP::read_string(const Dev &d, uint8_t index, uint16_t lang, char *out, uint8_t out_len)
{
    out[0] = 0;
    uint8_t buf[2 + 2*31];
    const int32_t n = index == 0 ? 0 : ctrl_sync(d, 0x80, 6, 0x0300 | index, lang, buf, sizeof(buf));
    if (n < 2 || buf[1] != 3) {
        return;
    }
    const int32_t end = MIN(n, int32_t(buf[0]));
    uint8_t len = 0;
    for (int32_t i=2; i+1 < end && len+1 < out_len; i+=2) {
        const uint16_t c = le16toh_ptr(&buf[i]);
        out[len++] = (c >= 0x20 && c < 0x7F) ? char(c) : '?';
    }
    while (len > 0 && out[len-1] == ' ') {
        len--;
    }
    out[len] = 0;
}

// reset and enumerate whatever is on the root port, and power up its ports if it is a hub
void AP_USBIP::attach_root()
{
    Dev &r = devs[0];
    r.ok = false;
    hub_ports = 0;
    if (!hcd->port_reset()) {
        return;
    }
    r.port = 0;
    r.speed = hcd->speed();
    strcpy(r.busid, "1-1");
    r.ok = enumerate(r) && (!r.is_hub() || hub_init());
}

/*
  read the hub descriptor and power its ports. Devices behind it are
  picked up by hub_poll()
 */
bool AP_USBIP::hub_init()
{
    const Dev &r = devs[0];
    uint8_t desc[9];
    if (ctrl_sync(r, 0xA0, 6, 0x2900, 0, desc, sizeof(desc)) < 7) {
        return false;
    }
    const uint8_t nports = MIN(desc[2], uint8_t(AP_USBIP_MAX_DEVS - 1));
    for (uint8_t p=1; p<=nports; p++) {
        if (ctrl_sync(r, 0x23, 3, FEAT_PORT_POWER, p, nullptr, 0) != 0) {
            return false;
        }
        Dev &d = devs[p];
        d = Dev{};
        d.port = p;
        snprintf(d.busid, sizeof(d.busid), "1-1.%u", p);
    }
    // bPwrOn2PwrGood is in 2ms units, then let connections settle
    hal.scheduler->delay(desc[5] * 2 + 100);
    hub_ports = nports;
    last_hub_poll_ms = 0;
    return true;
}

bool AP_USBIP::hub_port_status(uint8_t port, uint16_t &status, uint16_t &change)
{
    uint8_t st[4];
    if (ctrl_sync(devs[0], 0xA3, 0, 0, port, st, sizeof(st)) != sizeof(st)) {
        return false;
    }
    status = le16toh_ptr(&st[0]);
    change = le16toh_ptr(&st[2]);
    return true;
}

// reset the hub port a device is on, leaving the device at address 0
bool AP_USBIP::hub_reset_port(Dev &d)
{
    const Dev &r = devs[0];
    if (ctrl_sync(r, 0x23, 3, FEAT_PORT_RESET, d.port, nullptr, 0) != 0) {
        return false;
    }
    uint16_t status = 0, change = 0;
    for (uint8_t i=0; i<50; i++) {
        hal.scheduler->delay(10);
        if (hub_port_status(d.port, status, change) && (change & HUB_C_RESET)) {
            break;
        }
    }
    ctrl_sync(r, 0x23, 1, FEAT_C_PORT_RESET, d.port, nullptr, 0);
    if (!(change & HUB_C_RESET) || !(status & HUB_PORT_ENABLE)) {
        return false;
    }
    d.speed = (status & HUB_PORT_LOW_SPEED) ? AP_USBIP_HCD::SPEED_LOW : AP_USBIP_HCD::SPEED_FULL;
    // reset recovery time
    hal.scheduler->delay(10);
    return true;
}

/*
  check each port of the root hub for connects and disconnects.
  ponytail: polls port status with control transfers, about 1ms per port
  every 250ms; use the hub's status change interrupt endpoint if that
  ever costs too much
 */
void AP_USBIP::hub_poll()
{
    const Dev &r = devs[0];
    for (uint8_t p=1; p<=hub_ports; p++) {
        Dev &d = devs[p];
        uint16_t status, change;
        if (!hub_port_status(p, status, change)) {
            return;
        }
        if (change & HUB_C_CONNECTION) {
            // whatever was there before is gone, even if something is connected again
            ctrl_sync(r, 0x23, 1, FEAT_C_PORT_CONNECTION, p, nullptr, 0);
            detach(d);
        }
        if (change & HUB_C_ENABLE) {
            // the hub disabled the port after an error
            ctrl_sync(r, 0x23, 1, FEAT_C_PORT_ENABLE, p, nullptr, 0);
            detach(d);
        }
        if (!(status & HUB_PORT_CONNECTION)) {
            detach(d);
            continue;
        }
        if (!d.ok && AP_HAL::millis() - d.last_enum_ms > 1000) {
            // retried each second on failure
            d.ok = hub_reset_port(d) && enumerate(d);
            d.last_enum_ms = AP_HAL::millis();
        }
    }
}

// a reset requested by the client: reset the device's port and enumerate it again
bool AP_USBIP::reset_device(Dev &d)
{
    if (d.port == 0) {
        return hcd->port_reset() && enumerate(d);
    }
    return hub_reset_port(d) && enumerate(d);
}

void AP_USBIP::detach(Dev &d)
{
    if (d.client != nullptr) {
        drop_client(d);
    }
    if (d.ok) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "usbip: %s removed", d.busid);
    }
    d.ok = false;
}

// look up an endpoint in the active configuration and alternate settings
bool AP_USBIP::find_ep(const Dev &d, uint8_t ep, EpType &type, uint16_t &mps) const
{
    bool active = false;
    for (uint16_t i=0; i+1 < d.cfg_len && d.cfg[i] >= 2; i += d.cfg[i]) {
        const uint8_t *e = &d.cfg[i];
        if (e[1] == 4 && e[0] >= 9) {
            active = e[2] < ARRAY_SIZE(d.alt) && d.alt[e[2]] == e[3];
        } else if (e[1] == 5 && e[0] >= 7 && active && e[2] == ep) {
            type = EpType(e[3] & 3);
            mps = le16toh_ptr(&e[4]) & 0x7FF;
            return true;
        }
    }
    return false;
}

// usbip_usb_device structure, optionally followed by the interface list (at most 32)
uint16_t AP_USBIP::fill_udev(const Dev &d, uint8_t *p, bool with_interfaces) const
{
    memset(p, 0, UDEV_LEN);
    snprintf((char *)p, 256, "/sys/devices/platform/ap_usbip/usb1/%s", d.busid);
    strcpy((char *)p + 256, d.busid);
    put_be32_ptr(p + 288, BUSNUM);
    put_be32_ptr(p + 292, d.addr);
    put_be32_ptr(p + 296, d.speed);
    put_be16_ptr(p + 300, le16toh_ptr(&d.dev_desc[8]));
    put_be16_ptr(p + 302, le16toh_ptr(&d.dev_desc[10]));
    put_be16_ptr(p + 304, le16toh_ptr(&d.dev_desc[12]));
    p[306] = d.dev_desc[4];
    p[307] = d.dev_desc[5];
    p[308] = d.dev_desc[6];
    p[309] = d.cur_config;
    p[310] = d.dev_desc[17];
    p[311] = d.cfg[4];
    uint16_t len = UDEV_LEN;
    if (with_interfaces) {
        for (uint16_t i=0; i+1 < d.cfg_len && d.cfg[i] >= 2 && len < UDEV_LEN + 4*32; i += d.cfg[i]) {
            const uint8_t *e = &d.cfg[i];
            if (e[1] == 4 && e[0] >= 9 && e[3] == 0) {
                p[len++] = e[5];
                p[len++] = e[6];
                p[len++] = e[7];
                p[len++] = 0;
            }
        }
    }
    return len;
}

// handle an OP_REQ_* on a fresh connection, may promote it to a device's client
void AP_USBIP::handle_op(SocketAPM *s)
{
    static uint8_t buf[8 + UDEV_LEN + 4*32];
    if (!read_exact(s, buf, 8)) {
        delete s;
        return;
    }
    const uint16_t code = be16toh_ptr(&buf[2]);
    put_be16_ptr(&buf[0], USBIP_VERSION);
    put_be32_ptr(&buf[4], 0);
    if (code == OP_REQ_DEVLIST) {
        uint32_t n = 0;
        for (const auto &d : devs) {
            n += d.exported() ? 1 : 0;
        }
        put_be16_ptr(&buf[2], OP_REP_DEVLIST);
        put_be32_ptr(&buf[8], n);
        bool ok = send_all(s, buf, 12);
        for (const auto &d : devs) {
            if (ok && d.exported()) {
                ok = send_all(s, buf, fill_udev(d, buf, true));
            }
        }
    } else if (code == OP_REQ_IMPORT) {
        char busid[32];
        if (!read_exact(s, busid, sizeof(busid))) {
            delete s;
            return;
        }
        busid[31] = 0;
        put_be16_ptr(&buf[2], OP_REP_IMPORT);
        for (auto &d : devs) {
            if (d.exported() && d.client == nullptr && strcmp(busid, d.busid) == 0) {
                // start each client with a freshly reset device, as if just plugged in:
                // a previous client can leave it wedged (e.g. mass storage waiting for a
                // reset recovery the Windows client never sends)
                d.ok = reset_device(d);
                usbip_dbg_n = 0;
                usbip_dbg_on = true;
                if (!d.ok) {
                    break;
                }
                if (send_all(s, buf, 8 + fill_udev(d, &buf[8], false))) {
                    d.client = s;
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "usbip: %s attached by client", d.busid);
                    return;
                }
                delete s;
                return;
            }
        }
        put_be32_ptr(&buf[4], 1);
        send_all(s, buf, 8);
    }
    delete s;
}

bool AP_USBIP::send_ret_submit(Dev &d, uint32_t seqnum, int32_t status, uint32_t actual, uint32_t num_packets, const uint8_t *data)
{
    uint8_t h[HDR_LEN] {};
    put_be32_ptr(&h[0], RET_SUBMIT);
    put_be32_ptr(&h[4], seqnum);
    put_be32_ptr(&h[20], status);
    put_be32_ptr(&h[24], actual);
    put_be32_ptr(&h[32], num_packets);
    return send_all(d.client, h, sizeof(h)) && (data == nullptr || send_all(d.client, data, actual));
}

bool AP_USBIP::send_ret_unlink(Dev &d, uint32_t seqnum, int32_t status)
{
    uint8_t h[HDR_LEN] {};
    put_be32_ptr(&h[0], RET_UNLINK);
    put_be32_ptr(&h[4], seqnum);
    put_be32_ptr(&h[20], status);
    return send_all(d.client, h, sizeof(h));
}

void AP_USBIP::free_urb(Urb &u)
{
    if (u.active) {
        hcd->cancel(u.x);
    }
    free(u.x.buf);
    u = Urb{};
}

void AP_USBIP::drop_client(Dev &d)
{
    const uint8_t di = &d - devs;
    for (auto &u : urbs) {
        if (u.used && u.dev == di) {
            free_urb(u);
        }
    }
    delete d.client;
    d.client = nullptr;
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "usbip: %s client gone", d.busid);
}

// read and dispatch one command from a device's client, false on a protocol or socket error
bool AP_USBIP::read_cmd(uint8_t di)
{
    Dev &d = devs[di];
    uint8_t h[HDR_LEN];
    if (!read_exact(d.client, h, sizeof(h))) {
        return false;
    }
    const uint32_t cmd = be32toh_ptr(&h[0]);
    const uint32_t seqnum = be32toh_ptr(&h[4]);
    const bool dir_in = be32toh_ptr(&h[12]) != 0;
    const uint8_t epnum = be32toh_ptr(&h[16]) & 0x0F;

    if (cmd == CMD_UNLINK) {
        const uint32_t victim = be32toh_ptr(&h[20]);
        for (auto &u : urbs) {
            if (u.used && u.dev == di && u.seqnum == victim) {
                free_urb(u);
                return send_ret_unlink(d, seqnum, USBIP_ECONNRESET);
            }
        }
        // already completed and returned
        return send_ret_unlink(d, seqnum, 0);
    }
    if (cmd != CMD_SUBMIT) {
        return false;
    }

    const uint32_t flags = be32toh_ptr(&h[20]);
    const int32_t len = int32_t(be32toh_ptr(&h[24]));
    const uint32_t num_packets = be32toh_ptr(&h[32]);
    if (len < 0 || len > AP_USBIP_MAX_URB_LEN) {
        return false;
    }

    Urb *u = nullptr;
    for (auto &slot : urbs) {
        if (!slot.used) {
            u = &slot;
            break;
        }
    }
    uint8_t *buf = (uint8_t *)malloc(MAX(len, 1));
    int32_t reject = 0;
    if (u == nullptr || buf == nullptr) {
        reject = USBIP_ENOMEM;
    }
    if (!dir_in && len > 0) {
        // OUT payload follows the header, consume it even when rejecting
        if (buf != nullptr) {
            if (!read_exact(d.client, buf, len)) {
                free(buf);
                return false;
            }
        } else {
            uint8_t tmp[64];
            for (int32_t n=len; n>0; n-=sizeof(tmp)) {
                if (!read_exact(d.client, tmp, MIN(n, int32_t(sizeof(tmp))))) {
                    return false;
                }
            }
        }
    }
    if (num_packets != 0 && num_packets != 0xFFFFFFFFU) {
        // isochronous is not supported, skip its packet descriptors
        reject = USBIP_EPIPE;
        uint8_t tmp[16];
        for (uint32_t i=0; i<num_packets; i++) {
            if (!read_exact(d.client, tmp, sizeof(tmp))) {
                free(buf);
                return false;
            }
        }
    }

    AP_USBIP_HCD::Xfer x {};
    x.addr = d.addr;
    x.ls = d.speed == AP_USBIP_HCD::SPEED_LOW;
    x.ep = epnum | (dir_in ? 0x80 : 0);
    x.buf = buf;
    x.len = len;
    x.zlp = (flags & URB_ZERO_PACKET) != 0;
    if (epnum == 0) {
        x.type = EpType::CTRL;
        x.mps = d.dev_desc[7];
        memcpy(x.setup, &h[40], 8);
    } else if (!find_ep(d, x.ep, x.type, x.mps) || x.type == EpType::ISO) {
        reject = USBIP_EPIPE;
    }

    if (reject == 0 && epnum == 0) {
        const uint8_t type = x.setup[0];
        const uint8_t req = x.setup[1];
        if (type == 0x00 && req == 5) {
            // SET_ADDRESS is handled by the client side, the device keeps ours
            free(buf);
            return send_ret_submit(d, seqnum, 0, 0, num_packets, nullptr);
        }
        if (type == 0x23 && req == 3 && le16toh_ptr(&x.setup[2]) == FEAT_PORT_RESET) {
            // SetPortFeature(PORT_RESET): reset and re-enumerate, as Linux usbip host does
            free(buf);
            for (auto &other : urbs) {
                if (other.used && other.dev == di) {
                    const uint32_t s = other.seqnum, np = other.num_packets;
                    free_urb(other);
                    if (!send_ret_submit(d, s, USBIP_ESHUTDOWN, 0, np, nullptr)) {
                        return false;
                    }
                }
            }
            d.ok = reset_device(d);
            return send_ret_submit(d, seqnum, d.ok ? 0 : USBIP_ENODEV, 0, num_packets, nullptr);
        }
    }

    if (reject != 0) {
        free(buf);
        return send_ret_submit(d, seqnum, reject, 0, num_packets, nullptr);
    }

    u->x = x;
    u->seqnum = seqnum;
    u->num_packets = num_packets;
    u->flags = flags;
    u->dev = di;
    // endpoints of different devices run independently
    u->key = (di << 5) | (epnum == 0 ? 0 : ((dir_in ? 0x10 : 0) | epnum));
    u->used = true;
    return true;
}

// start the oldest queued URB on each idle endpoint
void AP_USBIP::start_urbs()
{
    // ponytail: O(n^2) over AP_USBIP_MAX_URBS slots, fine for 64
    for (auto &u : urbs) {
        if (!u.used || u.active) {
            continue;
        }
        bool blocked = false;
        for (const auto &o : urbs) {
            if (&o == &u || !o.used) {
                continue;
            }
            const bool older = int32_t(o.seqnum - u.seqnum) < 0;
            // an older CLEAR_FEATURE(ENDPOINT_HALT) for this endpoint must finish first, the
            // Windows client sends it and the next transfer without waiting for the reply
            const bool clearing = older && o.dev == u.dev && o.x.type == EpType::CTRL &&
                                  o.x.setup[0] == 0x02 && o.x.setup[1] == 1 && o.x.setup[4] == u.x.ep;
            if (clearing || (o.key == u.key && (o.active || older))) {
                blocked = true;
                break;
            }
        }
        if (!blocked && hcd->start(u.x)) {
            u.active = true;
        }
    }
}

// track state changes made by standard requests the client sent
void AP_USBIP::control_done(const Urb &u)
{
    Dev &d = devs[u.dev];
    const uint8_t type = u.x.setup[0];
    const uint8_t req = u.x.setup[1];
    const uint16_t value = le16toh_ptr(&u.x.setup[2]);
    const uint16_t index = le16toh_ptr(&u.x.setup[4]);
    if (type == 0x00 && req == 9) {
        // SET_CONFIGURATION
        if (value != d.cur_config && value != 0) {
            load_config(d, value);
        }
        d.cur_config = value;
        memset(d.alt, 0, sizeof(d.alt));
        hcd->reset_all_toggles(d.addr);
    } else if (type == 0x01 && req == 11 && index < ARRAY_SIZE(d.alt)) {
        // SET_INTERFACE, toggles of all that interface's endpoints go back to DATA0
        d.alt[index] = value;
        bool in_intf = false;
        for (uint16_t i=0; i+1 < d.cfg_len && d.cfg[i] >= 2; i += d.cfg[i]) {
            const uint8_t *e = &d.cfg[i];
            if (e[1] == 4 && e[0] >= 9) {
                in_intf = e[2] == index;
            } else if (e[1] == 5 && e[0] >= 7 && in_intf) {
                hcd->reset_toggle(d.addr, e[2]);
            }
        }
    } else if (type == 0x02 && req == 1 && value == 0) {
        // CLEAR_FEATURE(ENDPOINT_HALT)
        hcd->reset_toggle(d.addr, index & 0xFF);
    }
}

void AP_USBIP::thread()
{
    hcd->init();

    // wait for the network to come up
    while (!hal.scheduler->is_system_initialized()) {
        hal.scheduler->delay(100);
    }
    listen_sock = NEW_NOTHROW SocketAPM(false);
    if (listen_sock == nullptr) {
        return;
    }
    listen_sock->reuseaddress();
    while (!listen_sock->bind("0.0.0.0", AP_USBIP_PORT) || !listen_sock->listen(2)) {
        hal.scheduler->delay(1000);
    }
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "usbip: listening on port %u", AP_USBIP_PORT);

    while (true) {
        const uint32_t now_ms = AP_HAL::millis();
        Dev &root = devs[0];
        if (!hcd->connected()) {
            if (root.ok) {
                for (uint8_t i=0; i<=hub_ports; i++) {
                    detach(devs[i]);
                }
                hub_ports = 0;
            }
        } else if (!root.ok && now_ms - root.last_enum_ms > 1000) {
            // debounce, then reset and enumerate (retried each second on failure)
            hal.scheduler->delay(100);
            attach_root();
            root.last_enum_ms = AP_HAL::millis();
        } else if (root.ok && hub_ports > 0 && now_ms - last_hub_poll_ms > 250) {
            hub_poll();
            last_hub_poll_ms = AP_HAL::millis();
        }

        bool any_client = false;
        for (auto &d : devs) {
            if (d.client != nullptr && !d.ok) {
                drop_client(d);
            }
            any_client |= d.client != nullptr;
        }

        // new connections: device list queries, or imports of devices nobody has
        SocketAPM *s = listen_sock->accept(any_client ? 0 : 10);
        if (s != nullptr) {
            s->set_blocking(true);
            handle_op(s);
        }
        if (!any_client) {
            continue;
        }

        for (uint8_t di=0; di<ARRAY_SIZE(devs); di++) {
            Dev &d = devs[di];
            bool ok = true;
            while (ok && d.client != nullptr && d.client->pollin(0)) {
                ok = read_cmd(di);
            }
            if (!ok) {
                drop_client(d);
            }
        }
        start_urbs();
        hcd->poll();

        bool busy = false;
        for (auto &u : urbs) {
            if (!u.used) {
                continue;
            }
            busy = true;
            if (!u.active || !u.x.done) {
                continue;
            }
            Dev &d = devs[u.dev];
            int32_t status = u.x.status;
            const bool in = (u.x.ep & 0x80) != 0;
            if (status == 0 && in && (u.flags & URB_SHORT_NOT_OK) && u.x.actual < u.x.len) {
                status = USBIP_EREMOTEIO;
            }
            if (status == 0 && u.x.type == EpType::CTRL) {
                control_done(u);
            }
            u.active = false;
            const bool ok = send_ret_submit(d, u.seqnum, status, u.x.actual, u.num_packets, in ? u.x.buf : nullptr);
            free_urb(u);
            if (!ok) {
                drop_client(d);
            }
        }
        hal.scheduler->delay_microseconds(busy ? 50 : 200);
    }
}

#endif // AP_USBIP_ENABLED
