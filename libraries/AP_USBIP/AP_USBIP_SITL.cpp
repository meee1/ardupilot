/*
  SITL stand-in for the USB host controller: fake full speed CDC-ACM
  devices whose bulk OUT data loops back to bulk IN. Lets the usbip
  server be tested against a real Linux vhci client (shows up as
  /dev/ttyACMx and echoes what is written).

  By default one device (1209:0001) sits on the root port. With
  AP_USBIP_SITL_HUB=1 in the environment the root port has a 2 port
  hub with devices 1209:0002 and 1209:0003 behind it.
 */

#include "AP_USBIP_HCD.h"

#if AP_USBIP_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_SITL

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <stdlib.h>
#include <string.h>

static const uint8_t cdc_cfg_desc[] = {
    9, 2, 67, 0, 2, 1, 0, 0x80, 50,
    // interface 0, CDC comm, ACM
    9, 4, 0, 0, 1, 0x02, 0x02, 0x01, 0,
    5, 0x24, 0x00, 0x10, 0x01,      // header
    5, 0x24, 0x01, 0x00, 0x01,      // call management
    4, 0x24, 0x02, 0x02,            // ACM
    5, 0x24, 0x06, 0x00, 0x01,      // union
    7, 5, 0x81, 0x03, 8, 0, 16,     // interrupt IN
    // interface 1, CDC data
    9, 4, 1, 0, 2, 0x0A, 0x00, 0x00, 0,
    7, 5, 0x02, 0x02, 64, 0, 0,     // bulk OUT
    7, 5, 0x82, 0x02, 64, 0, 0,     // bulk IN
};
static_assert(sizeof(cdc_cfg_desc) == 67, "cdc_cfg_desc length");

static const uint8_t hub_dev_desc[18] = {
    18, 1, 0x00, 0x02, 0x09, 0x00, 0x00, 64,
    0x09, 0x12, 0x00, 0x10,   // 1209:1000
    0x00, 0x01, 0, 0, 0, 1
};

static const uint8_t hub_cfg_desc[] = {
    9, 2, 25, 0, 1, 1, 0, 0xE0, 0,
    9, 4, 0, 0, 1, 0x09, 0x00, 0x00, 0,
    7, 5, 0x81, 0x03, 1, 0, 255,    // status change interrupt IN
};
static_assert(sizeof(hub_cfg_desc) == 25, "hub_cfg_desc length");

#define HUB_PORTS 2

class AP_USBIP_SITL : public AP_USBIP_HCD {
public:
    AP_USBIP_SITL() {
        const char *e = getenv("AP_USBIP_SITL_HUB");
        if (e != nullptr && atoi(e) != 0) {
            root.hub = true;
            for (uint8_t i=0; i<HUB_PORTS; i++) {
                ports[i].dev.pid = 2 + i;
            }
        } else {
            root.pid = 1;
        }
    }
    void init() override {}
    bool connected() override { return true; }
    bool port_enabled() override { return true; }
    uint8_t speed() override { return SPEED_FULL; }
    bool port_reset() override {
        for (auto &p : pending) {
            p = nullptr;
        }
        root.reset();
        for (auto &p : ports) {
            p = Port{p.dev.pid};
        }
        return true;
    }
    bool start(Xfer &x) override {
        for (auto &p : pending) {
            if (p == nullptr) {
                x.actual = 0;
                x.status = 0;
                x.done = false;
                p = &x;
                return true;
            }
        }
        return false;
    }
    void poll() override {
        for (auto &p : pending) {
            if (p != nullptr && service(*p)) {
                p->done = true;
                p = nullptr;
            }
        }
    }
    void cancel(Xfer &x) override {
        for (auto &p : pending) {
            if (p == &x) {
                p = nullptr;
            }
        }
    }
    void reset_toggle(uint8_t addr, uint8_t ep) override {}
    void reset_all_toggles(uint8_t addr) override {}

private:
    struct Fake {
        uint16_t pid;
        bool hub;
        uint8_t addr;
        uint16_t loop_len;
        uint8_t loop_buf[4096];
        uint8_t line_coding[7];
        void reset() {
            addr = 0;
            loop_len = 0;
            static const uint8_t lc[7] = { 0x00, 0xC2, 0x01, 0x00, 0, 0, 8 };
            memcpy(line_coding, lc, sizeof(lc));
        }
    } root;

    struct Port {
        Port(uint16_t pid=0) { dev.pid = pid; dev.reset(); }
        Fake dev;
        bool powered;
        bool enabled;
        bool c_connection;
        bool c_reset;
    } ports[HUB_PORTS];

    Xfer *pending[16];

    // the fake device a transfer is addressed to, nullptr if none answers
    Fake *route(const Xfer &x) {
        if (root.addr == x.addr) {
            return &root;
        }
        if (!root.hub || root.addr == 0) {
            return nullptr;
        }
        for (auto &p : ports) {
            if (p.enabled && p.dev.addr == x.addr) {
                return &p.dev;
            }
        }
        return nullptr;
    }

    static void reply(Xfer &x, const void *data, uint32_t n) {
        x.actual = MIN(n, x.len);
        memcpy(x.buf, data, x.actual);
    }

    // return true when the transfer is finished, false to keep it pending (NAK)
    bool service(Xfer &x) {
        Fake *f = route(x);
        if (f == nullptr) {
            // nobody answers: transaction errors, as real hardware reports
            x.status = USBIP_EPROTO;
            return true;
        }
        switch (x.type) {
        case EpType::CTRL:
            if (f->hub) {
                hub_control(*f, x);
            } else {
                cdc_control(*f, x);
            }
            return true;
        case EpType::BULK:
            if (f->hub) {
                x.status = USBIP_EPIPE;
                return true;
            }
            if (x.ep == 0x02) {
                if (f->loop_len + x.len > sizeof(f->loop_buf)) {
                    return false;
                }
                memcpy(&f->loop_buf[f->loop_len], x.buf, x.len);
                f->loop_len += x.len;
                x.actual = x.len;
                return true;
            }
            if (x.ep == 0x82 && f->loop_len > 0) {
                const uint16_t n = MIN(uint32_t(f->loop_len), x.len);
                memcpy(x.buf, f->loop_buf, n);
                memmove(f->loop_buf, &f->loop_buf[n], f->loop_len - n);
                f->loop_len -= n;
                x.actual = n;
                return true;
            }
            return false;
        default:
            // interrupt notifications never arrive
            return false;
        }
    }

    // standard requests both kinds of fake answer, false if not one of them
    bool std_control(Fake &f, Xfer &x, const uint8_t *dev_desc, const uint8_t *cfg, uint16_t cfg_len) {
        const uint8_t type = x.setup[0];
        const uint8_t req = x.setup[1];
        const uint16_t wvalue = x.setup[2] | (x.setup[3] << 8);
        if (type == 0x80 && req == 6) {
            switch (wvalue >> 8) {
            case 1:
                reply(x, dev_desc, 18);
                return true;
            case 2:
                reply(x, cfg, cfg_len);
                return true;
            case 3:
                if ((wvalue & 0xFF) == 0) {
                    static const uint8_t langs[] = { 4, 3, 0x09, 0x04 };
                    reply(x, langs, sizeof(langs));
                    return true;
                }
                break;
            }
        } else if (type == 0x00 && req == 5) {
            f.addr = wvalue;
            return true;
        } else if (type == 0x00 && req == 9) {
            return true;
        } else if (type == 0x02 && req == 1) {
            // CLEAR_FEATURE(ENDPOINT_HALT)
            return true;
        }
        return false;
    }

    void cdc_control(Fake &f, Xfer &x) {
        uint8_t dev_desc[18] = {
            18, 1, 0x00, 0x02, 0x02, 0x00, 0x00, 64,
            0x09, 0x12, uint8_t(f.pid), uint8_t(f.pid >> 8),   // pid.codes test VID 1209
            0x00, 0x01, 0, 0, 0, 1
        };
        if (std_control(f, x, dev_desc, cdc_cfg_desc, sizeof(cdc_cfg_desc))) {
            return;
        }
        const uint8_t type = x.setup[0];
        const uint8_t req = x.setup[1];
        if (type == 0x21 && req == 0x20) {
            memcpy(f.line_coding, x.buf, MIN(x.len, sizeof(f.line_coding)));
            x.actual = x.len;
            return;
        } else if (type == 0xA1 && req == 0x21) {
            reply(x, f.line_coding, sizeof(f.line_coding));
            return;
        } else if (type == 0x21 && req == 0x22) {
            return;
        }
        x.status = USBIP_EPIPE;
    }

    void hub_control(Fake &f, Xfer &x) {
        if (std_control(f, x, hub_dev_desc, hub_cfg_desc, sizeof(hub_cfg_desc))) {
            return;
        }
        const uint8_t type = x.setup[0];
        const uint8_t req = x.setup[1];
        const uint16_t wvalue = x.setup[2] | (x.setup[3] << 8);
        const uint16_t windex = x.setup[4] | (x.setup[5] << 8);
        Port *p = (windex >= 1 && windex <= HUB_PORTS) ? &ports[windex-1] : nullptr;
        if (type == 0xA0 && req == 6 && (wvalue >> 8) == 0x29) {
            static const uint8_t hub_desc[] = { 9, 0x29, HUB_PORTS, 0x00, 0x00, 50, 0, 0x00, 0xFF };
            reply(x, hub_desc, sizeof(hub_desc));
            return;
        }
        if (type == 0xA0 && req == 0) {
            static const uint8_t zero[4] {};
            reply(x, zero, sizeof(zero));
            return;
        }
        if (type == 0xA3 && req == 0 && p != nullptr) {
            // the fake device is always plugged in, visible once the port is powered
            const uint16_t status = (p->powered ? 0x0101 : 0) | (p->enabled ? 0x0002 : 0);
            const uint16_t change = (p->c_connection ? 0x0001 : 0) | (p->c_reset ? 0x0010 : 0);
            const uint8_t st[4] = { uint8_t(status), uint8_t(status >> 8), uint8_t(change), uint8_t(change >> 8) };
            reply(x, st, sizeof(st));
            return;
        }
        if (type == 0x23 && req == 3 && p != nullptr) {
            // SetPortFeature
            if (wvalue == 8 && !p->powered) {
                p->powered = true;
                p->c_connection = true;
            } else if (wvalue == 4 && p->powered) {
                p->dev.reset();
                p->enabled = true;
                p->c_reset = true;
            }
            return;
        }
        if (type == 0x23 && req == 1 && p != nullptr) {
            // ClearPortFeature
            if (wvalue == 16) {
                p->c_connection = false;
            } else if (wvalue == 20) {
                p->c_reset = false;
            } else if (wvalue == 1) {
                p->enabled = false;
            }
            return;
        }
        x.status = USBIP_EPIPE;
    }
};

AP_USBIP_HCD *AP_USBIP_HCD_create()
{
    return NEW_NOTHROW AP_USBIP_SITL();
}

#endif // AP_USBIP_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_SITL
