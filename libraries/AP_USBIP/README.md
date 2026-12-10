# AP_USBIP

AP_USBIP shares the USB devices plugged into a board's USB host port
over the network using the USB/IP protocol. Clients attach them with the
standard USB/IP tools on Linux (`usbip`) and Windows (usbip-win2), and
the device then appears as if it were plugged into the client.

The board listens on TCP port 3240. The examples below use
`<board-ip>` for the board's IP address, replace it with yours.

## Supported devices

- A device plugged directly into the board is exported with busid `1-1`.
- With a USB hub on the board, each device behind the hub is exported
  separately as `1-1.N`, where N is the hub port number. The hub itself
  is not exported.
- Each device can be attached by one client at a time. Different devices
  on a hub can be attached by different clients.
- Control, bulk and interrupt transfers are supported. Isochronous
  transfers (audio, webcams) are not.
- The host port runs at USB full speed (12 Mbit/s), shared by all
  devices behind a hub. High speed devices fall back to full speed.
- Only one hub level is supported.

## Linux

Install the USB/IP tools and load the client kernel module:

```sh
# Debian
sudo apt install usbip
# Ubuntu
sudo apt install linux-tools-generic

sudo modprobe vhci-hcd
```

List the devices the board offers, then attach one by its busid:

```sh
usbip list -r <board-ip>
sudo usbip attach -r <board-ip> -b 1-1
```

The device now shows up in `lsusb` and its normal driver loads, e.g. a
serial device appears as `/dev/ttyACM0`.

To detach, find the port number and release it:

```sh
usbip port
sudo usbip detach -p 0
```

## Windows

Install usbip-win2 from <https://github.com/vadimgrn/usbip-win2/releases>.
The installer adds the client driver and `usbip.exe` (by default in
`C:\Program Files\USBip`).

From a command prompt:

```bat
usbip.exe list -r <board-ip>
usbip.exe attach -r <board-ip> -b 1-1
```

The device appears in Device Manager and its normal driver loads, e.g. a
serial device gets a COM port.

To detach:

```bat
usbip.exe port
usbip.exe detach -p 1
```

## Notes

- If the device is unplugged from the board, the client connection is
  dropped and the device disappears from the client. Attach it again
  after plugging it back in.
- Low speed devices (most keyboards and mice) behind a hub are supported
  but not yet tested on hardware.
- The board firmware for CubeNode-ETH is `CubeNode-ETH-USBIP`:

  ```sh
  ./waf configure --board CubeNode-ETH-USBIP
  ./waf AP_Periph
  ```

- Tests that run against SITL are in `tests/`, see `tests/usbip_test.py`.
