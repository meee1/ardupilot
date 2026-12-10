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
#include <GCS_MAVLink/GCS.h>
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

#define BUSID              "1-1"
#define BUSNUM             1
#define DEVNUM             1
#define UDEV_LEN           312
#define HDR_LEN            48

using EpType = AP_USBIP_HCD::EpType;

void AP_USBIP::init()
{
    hcd = AP_USBIP_HCD_create();
    if (hcd == nullptr ||
        !hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AP_USBIP::thread, void),
                                      "usbip", 4096, AP_HAL::Scheduler::PRIORITY_IO, 0)) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "usbip: init failed");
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
  run one control transfer on ep0 to completion, for our own enumeration.
  Returns bytes transferred or a negative errno
 */
int32_t AP_USBIP::ctrl_sync(uint8_t req_type, uint8_t req, uint16_t value, uint16_t index, uint8_t *buf, uint16_t len)
{
    AP_USBIP_HCD::Xfer x {};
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
bool AP_USBIP::load_config(uint8_t value)
{
    for (uint8_t i=0; i<dev_desc[17]; i++) {
        uint8_t hdr[9];
        if (ctrl_sync(0x80, 6, 0x0200 | i, 0, hdr, sizeof(hdr)) != sizeof(hdr)) {
            return false;
        }
        if (hdr[5] != value && value != 0) {
            continue;
        }
        const uint16_t total = le16toh_ptr(&hdr[2]);
        if (total > sizeof(cfg) || ctrl_sync(0x80, 6, 0x0200 | i, 0, cfg, total) != total) {
            return false;
        }
        cfg_len = total;
        return true;
    }
    return false;
}

/*
  reset the device, give it address 1 and select its first configuration,
  leaving it in the same state a Linux usbip host would export it in
 */
bool AP_USBIP::enumerate()
{
    if (!hcd->port_reset()) {
        return false;
    }
    if (ctrl_sync(0x80, 6, 0x0100, 0, dev_desc, 8) != 8) {
        return false;
    }
    hcd->ep0_mps = dev_desc[7];
    if (ctrl_sync(0x00, 5, DEVNUM, 0, nullptr, 0) != 0) {
        return false;
    }
    hcd->dev_addr = DEVNUM;
    hal.scheduler->delay(10);
    if (ctrl_sync(0x80, 6, 0x0100, 0, dev_desc, sizeof(dev_desc)) != sizeof(dev_desc) ||
        !load_config(0) ||
        ctrl_sync(0x00, 9, cfg[5], 0, nullptr, 0) != 0) {
        return false;
    }
    cur_config = cfg[5];
    memset(alt, 0, sizeof(alt));
    hcd->reset_all_toggles();
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "usbip: device %04x:%04x ready",
                  le16toh_ptr(&dev_desc[8]), le16toh_ptr(&dev_desc[10]));
    return true;
}

// look up an endpoint in the active configuration and alternate settings
bool AP_USBIP::find_ep(uint8_t ep, EpType &type, uint16_t &mps) const
{
    bool active = false;
    for (uint16_t i=0; i+1 < cfg_len && cfg[i] >= 2; i += cfg[i]) {
        const uint8_t *d = &cfg[i];
        if (d[1] == 4 && d[0] >= 9) {
            active = d[2] < ARRAY_SIZE(alt) && alt[d[2]] == d[3];
        } else if (d[1] == 5 && d[0] >= 7 && active && d[2] == ep) {
            type = EpType(d[3] & 3);
            mps = le16toh_ptr(&d[4]) & 0x7FF;
            return true;
        }
    }
    return false;
}

// usbip_usb_device structure, optionally followed by the interface list
uint16_t AP_USBIP::fill_udev(uint8_t *p, bool with_interfaces) const
{
    memset(p, 0, UDEV_LEN);
    strcpy((char *)p, "/sys/devices/platform/ap_usbip/usb1/" BUSID);
    strcpy((char *)p + 256, BUSID);
    put_be32_ptr(p + 288, BUSNUM);
    put_be32_ptr(p + 292, DEVNUM);
    put_be32_ptr(p + 296, hcd->speed());
    put_be16_ptr(p + 300, le16toh_ptr(&dev_desc[8]));
    put_be16_ptr(p + 302, le16toh_ptr(&dev_desc[10]));
    put_be16_ptr(p + 304, le16toh_ptr(&dev_desc[12]));
    p[306] = dev_desc[4];
    p[307] = dev_desc[5];
    p[308] = dev_desc[6];
    p[309] = cur_config;
    p[310] = dev_desc[17];
    p[311] = cfg[4];
    uint16_t len = UDEV_LEN;
    if (with_interfaces) {
        for (uint16_t i=0; i+1 < cfg_len && cfg[i] >= 2; i += cfg[i]) {
            const uint8_t *d = &cfg[i];
            if (d[1] == 4 && d[0] >= 9 && d[3] == 0) {
                p[len++] = d[5];
                p[len++] = d[6];
                p[len++] = d[7];
                p[len++] = 0;
            }
        }
    }
    return len;
}

// handle an OP_REQ_* on a fresh connection, may promote it to the client
void AP_USBIP::handle_op(SocketAPM *s)
{
    static uint8_t buf[8 + 4 + UDEV_LEN + 4*32];
    bool keep = false;
    if (!read_exact(s, buf, 8)) {
        delete s;
        return;
    }
    const uint16_t code = be16toh_ptr(&buf[2]);
    put_be16_ptr(&buf[0], USBIP_VERSION);
    put_be32_ptr(&buf[4], 0);
    if (code == OP_REQ_DEVLIST) {
        put_be16_ptr(&buf[2], OP_REP_DEVLIST);
        put_be32_ptr(&buf[8], device_ok ? 1 : 0);
        const uint16_t len = device_ok ? fill_udev(&buf[12], true) : 0;
        send_all(s, buf, 12 + len);
    } else if (code == OP_REQ_IMPORT) {
        char busid[32];
        if (!read_exact(s, busid, sizeof(busid))) {
            delete s;
            return;
        }
        busid[31] = 0;
        put_be16_ptr(&buf[2], OP_REP_IMPORT);
        if (device_ok && client == nullptr && strcmp(busid, BUSID) == 0) {
            send_all(s, buf, 8 + fill_udev(&buf[8], false));
            keep = true;
        } else {
            put_be32_ptr(&buf[4], 1);
            send_all(s, buf, 8);
        }
    }
    if (keep) {
        client = s;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "usbip: device attached by client");
    } else {
        delete s;
    }
}

bool AP_USBIP::send_ret_submit(uint32_t seqnum, int32_t status, uint32_t actual, uint32_t num_packets, const uint8_t *data)
{
    uint8_t h[HDR_LEN] {};
    put_be32_ptr(&h[0], RET_SUBMIT);
    put_be32_ptr(&h[4], seqnum);
    put_be32_ptr(&h[20], status);
    put_be32_ptr(&h[24], actual);
    put_be32_ptr(&h[32], num_packets);
    return send_all(client, h, sizeof(h)) && (data == nullptr || send_all(client, data, actual));
}

bool AP_USBIP::send_ret_unlink(uint32_t seqnum, int32_t status)
{
    uint8_t h[HDR_LEN] {};
    put_be32_ptr(&h[0], RET_UNLINK);
    put_be32_ptr(&h[4], seqnum);
    put_be32_ptr(&h[20], status);
    return send_all(client, h, sizeof(h));
}

void AP_USBIP::free_urb(Urb &u)
{
    if (u.active) {
        hcd->cancel(u.x);
    }
    free(u.x.buf);
    u = Urb{};
}

void AP_USBIP::drop_client()
{
    for (auto &u : urbs) {
        if (u.used) {
            free_urb(u);
        }
    }
    delete client;
    client = nullptr;
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "usbip: client detached");
}

// read and dispatch one command from the client, false on a protocol or socket error
bool AP_USBIP::read_cmd()
{
    uint8_t h[HDR_LEN];
    if (!read_exact(client, h, sizeof(h))) {
        return false;
    }
    const uint32_t cmd = be32toh_ptr(&h[0]);
    const uint32_t seqnum = be32toh_ptr(&h[4]);
    const bool dir_in = be32toh_ptr(&h[12]) != 0;
    const uint8_t epnum = be32toh_ptr(&h[16]) & 0x0F;

    if (cmd == CMD_UNLINK) {
        const uint32_t victim = be32toh_ptr(&h[20]);
        for (auto &u : urbs) {
            if (u.used && u.seqnum == victim) {
                free_urb(u);
                return send_ret_unlink(seqnum, USBIP_ECONNRESET);
            }
        }
        // already completed and returned
        return send_ret_unlink(seqnum, 0);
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
            if (!read_exact(client, buf, len)) {
                free(buf);
                return false;
            }
        } else {
            uint8_t tmp[64];
            for (int32_t n=len; n>0; n-=sizeof(tmp)) {
                if (!read_exact(client, tmp, MIN(n, int32_t(sizeof(tmp))))) {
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
            if (!read_exact(client, tmp, sizeof(tmp))) {
                free(buf);
                return false;
            }
        }
    }

    AP_USBIP_HCD::Xfer x {};
    x.ep = epnum | (dir_in ? 0x80 : 0);
    x.buf = buf;
    x.len = len;
    x.zlp = (flags & URB_ZERO_PACKET) != 0;
    if (epnum == 0) {
        x.type = EpType::CTRL;
        memcpy(x.setup, &h[40], 8);
    } else if (!find_ep(x.ep, x.type, x.mps) || x.type == EpType::ISO) {
        reject = USBIP_EPIPE;
    }

    if (reject == 0 && epnum == 0) {
        const uint8_t type = x.setup[0];
        const uint8_t req = x.setup[1];
        if (type == 0x00 && req == 5) {
            // SET_ADDRESS is handled by the client side, the device keeps ours
            free(buf);
            return send_ret_submit(seqnum, 0, 0, num_packets, nullptr);
        }
        if (type == 0x23 && req == 3 && le16toh_ptr(&x.setup[2]) == 4) {
            // SetPortFeature(PORT_RESET): reset and re-enumerate, as Linux usbip host does
            free(buf);
            for (auto &other : urbs) {
                if (other.used) {
                    const uint32_t s = other.seqnum, np = other.num_packets;
                    free_urb(other);
                    if (!send_ret_submit(s, USBIP_ESHUTDOWN, 0, np, nullptr)) {
                        return false;
                    }
                }
            }
            device_ok = enumerate();
            return send_ret_submit(seqnum, device_ok ? 0 : USBIP_ENODEV, 0, num_packets, nullptr);
        }
    }

    if (reject != 0) {
        free(buf);
        return send_ret_submit(seqnum, reject, 0, num_packets, nullptr);
    }

    u->x = x;
    u->seqnum = seqnum;
    u->num_packets = num_packets;
    u->flags = flags;
    u->key = epnum == 0 ? 0 : x.ep;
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
            if (&o != &u && o.used && o.key == u.key && (o.active || int32_t(o.seqnum - u.seqnum) < 0)) {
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
    const uint8_t type = u.x.setup[0];
    const uint8_t req = u.x.setup[1];
    const uint16_t value = le16toh_ptr(&u.x.setup[2]);
    const uint16_t index = le16toh_ptr(&u.x.setup[4]);
    if (type == 0x00 && req == 9) {
        // SET_CONFIGURATION
        if (value != cur_config && value != 0) {
            load_config(value);
        }
        cur_config = value;
        memset(alt, 0, sizeof(alt));
        hcd->reset_all_toggles();
    } else if (type == 0x01 && req == 11 && index < ARRAY_SIZE(alt)) {
        // SET_INTERFACE, toggles of all that interface's endpoints go back to DATA0
        alt[index] = value;
        bool in_intf = false;
        for (uint16_t i=0; i+1 < cfg_len && cfg[i] >= 2; i += cfg[i]) {
            const uint8_t *d = &cfg[i];
            if (d[1] == 4 && d[0] >= 9) {
                in_intf = d[2] == index;
            } else if (d[1] == 5 && d[0] >= 7 && in_intf) {
                hcd->reset_toggle(d[2]);
            }
        }
    } else if (type == 0x02 && req == 1 && value == 0) {
        // CLEAR_FEATURE(ENDPOINT_HALT)
        hcd->reset_toggle(index & 0xFF);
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

    uint32_t last_enum_ms = 0;
    while (true) {
        const uint32_t now_ms = AP_HAL::millis();
        if (!hcd->connected()) {
            device_ok = false;
        } else if (!device_ok && now_ms - last_enum_ms > 1000) {
            // debounce, then reset and enumerate (retried each second on failure)
            hal.scheduler->delay(100);
            device_ok = enumerate();
            last_enum_ms = AP_HAL::millis();
        }
        if (client != nullptr && !device_ok) {
            drop_client();
        }

        // new connections: device list queries, or an import when nobody has it
        SocketAPM *s = listen_sock->accept(client == nullptr ? 10 : 0);
        if (s != nullptr) {
            s->set_blocking(true);
            handle_op(s);
        }
        if (client == nullptr) {
            continue;
        }

        bool ok = true;
        while (ok && client->pollin(0)) {
            ok = read_cmd();
        }
        if (ok) {
            start_urbs();
            hcd->poll();
        }
        bool busy = false;
        for (auto &u : urbs) {
            if (!ok) {
                break;
            }
            if (!u.used) {
                continue;
            }
            busy = true;
            if (!u.active || !u.x.done) {
                continue;
            }
            int32_t status = u.x.status;
            const bool in = (u.x.ep & 0x80) != 0;
            if (status == 0 && in && (u.flags & URB_SHORT_NOT_OK) && u.x.actual < u.x.len) {
                status = USBIP_EREMOTEIO;
            }
            if (status == 0 && u.x.type == EpType::CTRL) {
                control_done(u);
            }
            u.active = false;
            ok = send_ret_submit(u.seqnum, status, u.x.actual, u.num_packets, in ? u.x.buf : nullptr);
            free_urb(u);
        }
        if (!ok) {
            drop_client();
            continue;
        }
        if (busy) {
            hal.scheduler->delay_microseconds(50);
        } else {
            client->pollin(1);
        }
    }
}

#endif // AP_USBIP_ENABLED
