/*
  SITL stand-in for the USB host controller: a fake full speed CDC-ACM
  device whose bulk OUT data loops back to bulk IN. Lets the usbip
  server be tested against a real Linux vhci client (shows up as
  /dev/ttyACMx and echoes what is written).
 */

#include "AP_USBIP_HCD.h"

#if AP_USBIP_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_SITL

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <string.h>

static const uint8_t dev_desc[18] = {
    18, 1, 0x00, 0x02, 0x02, 0x00, 0x00, 64,
    0x09, 0x12, 0x01, 0x00,   // pid.codes test VID/PID 1209:0001
    0x00, 0x01, 0, 0, 0, 1
};

static const uint8_t cfg_desc[] = {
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
static_assert(sizeof(cfg_desc) == 67, "cfg_desc length");

class AP_USBIP_SITL : public AP_USBIP_HCD {
public:
    void init() override {}
    bool connected() override { return true; }
    bool port_enabled() override { return true; }
    uint8_t speed() override { return SPEED_FULL; }
    bool port_reset() override {
        for (auto &p : pending) {
            p = nullptr;
        }
        dev_addr = 0;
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
    void reset_toggle(uint8_t ep) override {}
    void reset_all_toggles() override {}

private:
    Xfer *pending[8];
    uint8_t loop_buf[4096];
    uint16_t loop_len;
    uint8_t line_coding[7] = { 0x00, 0xC2, 0x01, 0x00, 0, 0, 8 };

    void reply(Xfer &x, const void *data, uint32_t n) {
        x.actual = MIN(n, x.len);
        memcpy(x.buf, data, x.actual);
    }

    // return true when the transfer is finished, false to keep it pending (NAK)
    bool service(Xfer &x) {
        switch (x.type) {
        case EpType::CTRL:
            control(x);
            return true;
        case EpType::BULK:
            if (x.ep == 0x02) {
                if (loop_len + x.len > sizeof(loop_buf)) {
                    return false;
                }
                memcpy(&loop_buf[loop_len], x.buf, x.len);
                loop_len += x.len;
                x.actual = x.len;
                return true;
            }
            if (x.ep == 0x82 && loop_len > 0) {
                const uint16_t n = MIN(uint32_t(loop_len), x.len);
                memcpy(x.buf, loop_buf, n);
                memmove(loop_buf, &loop_buf[n], loop_len - n);
                loop_len -= n;
                x.actual = n;
                return true;
            }
            return false;
        default:
            // interrupt notifications never arrive
            return false;
        }
    }

    void control(Xfer &x) {
        const uint8_t type = x.setup[0];
        const uint8_t req = x.setup[1];
        const uint16_t wvalue = x.setup[2] | (x.setup[3] << 8);
        if (type == 0x80 && req == 6) {
            switch (wvalue >> 8) {
            case 1:
                reply(x, dev_desc, sizeof(dev_desc));
                return;
            case 2:
                reply(x, cfg_desc, sizeof(cfg_desc));
                return;
            case 3:
                if ((wvalue & 0xFF) == 0) {
                    static const uint8_t langs[] = { 4, 3, 0x09, 0x04 };
                    reply(x, langs, sizeof(langs));
                    return;
                }
                break;
            }
        } else if (type == 0x00 && (req == 5 || req == 9)) {
            // SET_ADDRESS, SET_CONFIGURATION
            if (req == 5) {
                dev_addr = wvalue;
            }
            return;
        } else if (type == 0x21 && req == 0x20) {
            memcpy(line_coding, x.buf, MIN(x.len, sizeof(line_coding)));
            x.actual = x.len;
            return;
        } else if (type == 0xA1 && req == 0x21) {
            reply(x, line_coding, sizeof(line_coding));
            return;
        } else if (type == 0x21 && req == 0x22) {
            return;
        } else if (type == 0x02 && req == 1) {
            // CLEAR_FEATURE(ENDPOINT_HALT)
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
