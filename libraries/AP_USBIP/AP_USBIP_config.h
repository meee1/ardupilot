#pragma once

#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Networking/AP_Networking_Config.h>

#ifndef AP_USBIP_ENABLED
#define AP_USBIP_ENABLED 0
#endif

#if AP_USBIP_ENABLED && !AP_NETWORKING_SOCKETS_ENABLED
#error "AP_USBIP needs AP_NETWORKING_SOCKETS_ENABLED"
#endif

// TCP port, 3240 is the IANA usbip port that clients default to
#ifndef AP_USBIP_PORT
#define AP_USBIP_PORT 3240
#endif

// largest single URB buffer we will allocate (usb-storage uses 120k)
#ifndef AP_USBIP_MAX_URB_LEN
#define AP_USBIP_MAX_URB_LEN (128*1024)
#endif

// max URBs queued from the client at once
#ifndef AP_USBIP_MAX_URBS
#define AP_USBIP_MAX_URBS 64
#endif

// devices tracked: the one on the root port, plus one per port of a hub there
#ifndef AP_USBIP_MAX_DEVS
#define AP_USBIP_MAX_DEVS 8
#endif
