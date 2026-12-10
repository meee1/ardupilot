#pragma once

/*
  minimal USB host controller interface used by AP_USBIP. One device
  directly on the root port, no hubs. All calls come from one thread.
 */

#include "AP_USBIP_config.h"

#if AP_USBIP_ENABLED

#include <stdint.h>

// Linux errno values, which is what the usbip wire protocol carries
#define USBIP_EPIPE       (-32)
#define USBIP_EPROTO      (-71)
#define USBIP_EOVERFLOW   (-75)
#define USBIP_ECONNRESET  (-104)
#define USBIP_ENOMEM      (-12)
#define USBIP_ENODEV      (-19)
#define USBIP_EREMOTEIO   (-121)
#define USBIP_ETIME       (-62)

class AP_USBIP_HCD {
public:
    enum class EpType : uint8_t { CTRL=0, ISO=1, BULK=2, INTR=3 };

    // one transfer (URB) on one endpoint
    struct Xfer {
        uint8_t ep;          // endpoint address, bit7 set for IN
        EpType type;
        uint16_t mps;
        uint8_t setup[8];    // CTRL only
        uint8_t *buf;
        uint32_t len;
        bool zlp;            // OUT: send a zero length packet when len % mps == 0

        // filled in by the HCD
        uint32_t actual;
        int32_t status;
        bool done;
    };

    // USB speeds as numbered by Linux usb_device_speed
    static constexpr uint8_t SPEED_LOW = 1;
    static constexpr uint8_t SPEED_FULL = 2;

    virtual void init() = 0;

    // true when a device is attached
    virtual bool connected() = 0;
    // true when a device is attached and its port is enabled (after reset)
    virtual bool port_enabled() = 0;
    virtual uint8_t speed() = 0;

    // bus reset, leaves device at address 0. Blocking. Aborts all transfers
    virtual bool port_reset() = 0;

    // address and ep0 max packet size used for subsequent transfers
    uint8_t dev_addr;
    uint8_t ep0_mps = 8;

    // start a transfer, false if no channel is free right now
    virtual bool start(Xfer &x) = 0;

    // advance all transfers, setting done on any that finish
    virtual void poll() = 0;

    // abort an in-flight transfer, x.done is not set
    virtual void cancel(Xfer &x) = 0;

    // next DATA PID back to DATA0
    virtual void reset_toggle(uint8_t ep) = 0;
    virtual void reset_all_toggles() = 0;
};

// implemented by the one backend built for this board
AP_USBIP_HCD *AP_USBIP_HCD_create();

#endif // AP_USBIP_ENABLED
