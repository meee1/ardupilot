#pragma once

/*
  USB/IP server: exports the devices attached to the USB host port over
  TCP. Compatible with the Linux usbip client (vhci_hcd) and usbip-win2
  on Windows.

  A device directly on the port shows up with busid "1-1". If the port
  has a full speed hub, each full speed device behind it is exported
  separately as "1-1.N" (N is the hub port) and can be attached by a
  different client. ponytail: one hub level only, hubs behind the hub
  are ignored.
 */

#include "AP_USBIP_config.h"

#if AP_USBIP_ENABLED

#include "AP_USBIP_HCD.h"
#include <AP_HAL/utility/Socket.h>

class ExpandingString;

class AP_USBIP {
public:
    // start the server thread
    void init();

    // one line per exported device: busid vid pid speed in-use|available
    void device_list(ExpandingString &s) const;
    void device_trace(ExpandingString &s) const;

    static AP_USBIP *get_singleton() { return _singleton; }

private:
    // one device on the bus: [0] is on the root port, [n] on port n of a hub there
    struct Dev {
        SocketAPM *client;      // socket that has imported the device
        uint32_t last_enum_ms;
        uint16_t cfg_len;
        uint8_t addr;           // USB address, also the usbip devnum
        uint8_t port;           // hub port, 0 on the root port
        uint8_t speed;
        bool ok;                // enumerated and configured
        uint8_t cur_config;
        uint8_t dev_desc[18];
        uint8_t alt[16];        // current alternate setting per interface
        uint8_t cfg[1024];      // config descriptor for cur_config
        char busid[8];
        char manufacturer[32];  // device strings as printable ASCII, empty if none
        char product[32];
        bool is_hub() const { return dev_desc[4] == 9; }
        bool exported() const { return ok && !is_hub(); }
    } devs[AP_USBIP_MAX_DEVS];
    uint8_t hub_ports;          // ports in use on the root hub, 0 when no hub
    uint32_t last_hub_poll_ms;

    struct Urb {
        AP_USBIP_HCD::Xfer x;
        uint32_t seqnum;
        uint32_t num_packets;   // echoed back in RET_SUBMIT
        uint32_t flags;
        uint8_t dev;            // index into devs
        uint8_t key;            // endpoint key for in-order per-endpoint execution
        bool used;
        bool active;
    } urbs[AP_USBIP_MAX_URBS];

    AP_USBIP_HCD *hcd;
    SocketAPM *listen_sock;
    static AP_USBIP *_singleton;

    void thread();
    int32_t ctrl_sync(uint8_t addr, uint8_t mps, bool ls, uint8_t req_type, uint8_t req, uint16_t value, uint16_t index, uint8_t *buf, uint16_t len);
    int32_t ctrl_sync(const Dev &d, uint8_t req_type, uint8_t req, uint16_t value, uint16_t index, uint8_t *buf, uint16_t len) {
        return ctrl_sync(d.addr, d.dev_desc[7], d.speed == AP_USBIP_HCD::SPEED_LOW, req_type, req, value, index, buf, len);
    }
    bool load_config(Dev &d, uint8_t value);
    bool enumerate(Dev &d);
    void read_string(const Dev &d, uint8_t index, uint16_t lang, char *out, uint8_t out_len);
    void attach_root();
    bool hub_init();
    bool hub_port_status(uint8_t port, uint16_t &status, uint16_t &change);
    bool hub_reset_port(Dev &d);
    void hub_poll();
    bool reset_device(Dev &d);
    void detach(Dev &d);
    bool find_ep(const Dev &d, uint8_t ep, AP_USBIP_HCD::EpType &type, uint16_t &mps) const;

    void handle_op(SocketAPM *s);
    uint16_t fill_udev(const Dev &d, uint8_t *p, bool with_interfaces) const;

    bool read_cmd(uint8_t di);
    void start_urbs();
    void control_done(const Urb &u);
    bool send_ret_submit(Dev &d, uint32_t seqnum, int32_t status, uint32_t actual, uint32_t num_packets, const uint8_t *data);
    bool send_ret_unlink(Dev &d, uint32_t seqnum, int32_t status);
    void drop_client(Dev &d);
    void free_urb(Urb &u);

    static bool read_exact(SocketAPM *s, void *buf, uint32_t len);
    static bool send_all(SocketAPM *s, const void *buf, uint32_t len);
};

#endif // AP_USBIP_ENABLED
