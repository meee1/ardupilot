#pragma once

/*
  USB/IP server: exports the single device attached to the USB host
  port over TCP. Compatible with the Linux usbip client (vhci_hcd) and
  usbip-win2 on Windows. The device shows up with busid "1-1".
 */

#include "AP_USBIP_config.h"

#if AP_USBIP_ENABLED

#include "AP_USBIP_HCD.h"
#include <AP_HAL/utility/Socket.h>

class AP_USBIP {
public:
    // start the server thread
    void init();

private:
    struct Urb {
        AP_USBIP_HCD::Xfer x;
        uint32_t seqnum;
        uint32_t num_packets;   // echoed back in RET_SUBMIT
        uint32_t flags;
        uint8_t key;            // endpoint key for in-order per-endpoint execution
        bool used;
        bool active;
    } urbs[AP_USBIP_MAX_URBS];

    AP_USBIP_HCD *hcd;
    SocketAPM *listen_sock;
    SocketAPM *client;          // socket that has imported the device

    bool device_ok;
    uint8_t dev_desc[18];
    uint8_t cfg[1024];          // config descriptor for cur_config
    uint16_t cfg_len;
    uint8_t cur_config;
    uint8_t alt[16];            // current alternate setting per interface

    void thread();
    bool enumerate();
    int32_t ctrl_sync(uint8_t req_type, uint8_t req, uint16_t value, uint16_t index, uint8_t *buf, uint16_t len);
    bool load_config(uint8_t value);
    bool find_ep(uint8_t ep, AP_USBIP_HCD::EpType &type, uint16_t &mps) const;

    void handle_op(SocketAPM *s);
    uint16_t fill_udev(uint8_t *p, bool with_interfaces) const;

    bool read_cmd();
    void submit(Urb &u);
    void start_urbs();
    void control_done(const Urb &u);
    bool send_ret_submit(uint32_t seqnum, int32_t status, uint32_t actual, uint32_t num_packets, const uint8_t *data);
    bool send_ret_unlink(uint32_t seqnum, int32_t status);
    void drop_client();
    void free_urb(Urb &u);

    static bool read_exact(SocketAPM *s, void *buf, uint32_t len);
    static bool send_all(SocketAPM *s, const void *buf, uint32_t len);
};

#endif // AP_USBIP_ENABLED
