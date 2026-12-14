/*
  polled USB host driver for the STM32H7 OTG_FS core (Synopsys DWC2) in
  slave (non-DMA) mode. Transfers carry their device address and speed,
  so a full speed hub on the root port and the devices behind it work.
  For a low speed device behind the hub the core sends the PRE packets
  itself when LSDEV is set and the root port runs at full speed.

  Each in-flight transfer owns a host channel and is moved one packet
  at a time. On NAK the channel is halted and the packet re-issued on
  the next poll, the same approach Linux dwc2 uses in slave mode. That
  lets many endpoints be pending at once (e.g. a bulk IN read that NAKs
  for seconds while bulk OUT writes continue).

  ponytail: one packet per channel enable caps throughput well below FS
  line rate under heavy NAKing; switch to multi-packet PKTCNT if a
  device needs more.
 */

#include "AP_USBIP_HCD.h"

#if AP_USBIP_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <hal.h>
#include "stm32_otg.h"

#ifndef STM32H7
#error "AP_USBIP DWC2 backend only supports the STM32H7 OTG_FS core"
#endif

extern const AP_HAL::HAL& hal;

// trace of the first USB host events after a client imports a device, read from @SYS/usbip_trace.txt
struct UsbipDbgEv { uint32_t t, a, b; uint8_t ci; char ev; };
extern UsbipDbgEv usbip_dbg[1000];
extern uint16_t usbip_dbg_n;
extern bool usbip_dbg_on;
static void dbg(char ev, uint8_t ci, uint32_t a, uint32_t b)
{
    if (usbip_dbg_on && usbip_dbg_n < ARRAY_SIZE(usbip_dbg)) {
        usbip_dbg[usbip_dbg_n++] = {AP_HAL::micros(), a, b, ci, ev};
    }
}

#define NUM_CH 16
// HPRT bits that are write-1-to-clear, must be masked on read-modify-write
#define HPRT_W1C (HPRT_PENA | HPRT_PCDET | HPRT_PENCHNG | HPRT_POCCHNG)
#define MAX_ERRORS 3

class AP_USBIP_DWC2 : public AP_USBIP_HCD {
public:
    void init() override;
    bool connected() override { return (otg->HPRT & HPRT_PCSTS) != 0; }
    bool port_enabled() override;
    uint8_t speed() override;
    bool port_reset() override;
    bool start(Xfer &x) override;
    void poll() override;
    void cancel(Xfer &x) override;
    void reset_toggle(uint8_t addr, uint8_t ep) override;
    void reset_all_toggles(uint8_t addr) override;

private:
    stm32_otg_t *const otg = OTG_FS;

    enum class State : uint8_t { IDLE, PENDING, ACTIVE, HALTING };
    enum class Next : uint8_t { NONE, RESTART, COMPLETE, DROP };
    enum class Stage : uint8_t { SETUP, DATA, STATUS };

    struct Chan {
        Xfer *x;
        State state;
        Next next;
        Stage stage;
        bool in;
        bool zlp_sent;
        bool overflow;
        uint8_t errors;
        uint32_t pid;      // HCTSIZ DPID bits for the current packet
        uint16_t pkt_len;  // OUT bytes in the current packet
        uint16_t rx;       // IN bytes received in the current packet
        int32_t result;
    } chans[NUM_CH];

    // next DPID per device address and endpoint number
    uint32_t tog_in[MAX_ADDR][16], tog_out[MAX_ADDR][16];

    static uint16_t mps_of(const Xfer &x) { return x.mps != 0 ? x.mps : 8; }
    static uint8_t addr_of(const Xfer &x) { return x.addr < MAX_ADDR ? x.addr : 0; }
    bool start_packet(uint8_t ci);
    Next packet_done(uint8_t ci);
    void finish(uint8_t ci, Next next);
    void drain_rx();
    void cleanup_channels();
    void request_halt(uint8_t ci);
    void halt_wait(uint8_t ci);
    void save_toggle(uint8_t ci);
};

void AP_USBIP_DWC2::init()
{
    palSetLineMode(PAL_LINE(GPIOA, 11U), PAL_MODE_ALTERNATE(10) | PAL_STM32_OSPEED_HIGHEST);
    palSetLineMode(PAL_LINE(GPIOA, 12U), PAL_MODE_ALTERNATE(10) | PAL_STM32_OSPEED_HIGHEST);

    rccEnableUSB2_OTG_FS(true);
    // the internal FS PHY stops in WFI if the ULPI clock stays enabled in low power
    RCC->AHB1LPENR &= ~RCC_AHB1LPENR_USB2OTGFSULPILPEN;

    // soft reset sometimes never completes (seen on re-init with a device
    // attached); a peripheral reset clears that, so retry both
    for (uint8_t attempt=0; attempt<5; attempt++) {
        rccResetUSB2_OTG_FS();
        otg->GAHBCFG = 0;
        otg->GUSBCFG = GUSBCFG_PHYSEL | GUSBCFG_TRDT(5);
        uint32_t t0 = AP_HAL::micros();
        while ((otg->GRSTCTL & GRSTCTL_AHBIDL) == 0 && AP_HAL::micros() - t0 < 10000) {}
        otg->GRSTCTL = GRSTCTL_CSRST;
        t0 = AP_HAL::micros();
        while ((otg->GRSTCTL & GRSTCTL_CSRST) != 0 && AP_HAL::micros() - t0 < 10000) {}
        if ((otg->GRSTCTL & GRSTCTL_CSRST) == 0) {
            break;
        }
    }
    hal.scheduler->delay_microseconds(20);

    otg->GUSBCFG |= GUSBCFG_FHMOD;
    // transceiver on, no VBUS sensing (VBUS is always on for this board)
    otg->GCCFG = GCCFG_PWRDWN;
    // with VBUS sensing off the core sees no valid A-session and never
    // schedules host transactions, so force VBUS and A-session valid
    otg->GOTGCTL |= GOTGCTL_VBVALOEN | GOTGCTL_VBVALOVAL | GOTGCTL_AVALOEN | GOTGCTL_AVALOVAL;

    // forced host mode takes up to 25ms to apply
    for (uint8_t i=0; i<100 && (otg->GINTSTS & 1U) == 0; i++) {
        hal.scheduler->delay(1);
    }
    if ((otg->GINTSTS & 1U) == 0) {
        // leave the port dead rather than reboot loop the node, connected() stays false
        return;
    }

    otg->PCGCCTL = 0;
    otg->HCFG = HCFG_FSLSPCS_48 | HCFG_FSLSS;
    otg->HFIR = 48000;

    // FIFO RAM in words: RX 128, non-periodic TX 96, periodic TX 96
    otg->GRXFSIZ = 128;
    otg->DIEPTXF0 = (96U << 16) | 128U;
    otg->HPTXFSIZ = (96U << 16) | 224U;
    for (uint8_t i=0; i<16; i++) {
        otg->hc[i].HCINTMSK = 0x7FFU;
    }
    // fresh core: nothing to flush, flushing here upset the host queue
    for (auto &c : chans) {
        c.state = State::IDLE;
        c.x = nullptr;
    }
    // polled: no interrupts, status bits still latch in GINTSTS/HCINT
    otg->GINTMSK = 0;
    otg->GINTSTS = 0xFFFFFFFFU;

    otg->HPRT = (otg->HPRT & ~HPRT_W1C) | HPRT_PPWR;
}

/*
  force every channel off and flush the FIFOs without waiting for CHH,
  which never arrives on a dead port. Drops all transfers. As Linux
  dwc2_hcd_cleanup_channels
 */
void AP_USBIP_DWC2::cleanup_channels()
{
    for (uint8_t i=0; i<16; i++) {
        otg->hc[i].HCCHAR = (otg->hc[i].HCCHAR & ~HCCHAR_CHENA) | HCCHAR_CHDIS;
        otg->hc[i].HCINT = 0xFFFFFFFFU;
    }
    otg->GRSTCTL = GRSTCTL_TXFNUM(0x10) | GRSTCTL_TXFFLSH;
    while ((otg->GRSTCTL & GRSTCTL_TXFFLSH) != 0) {}
    otg->GRSTCTL = GRSTCTL_RXFFLSH;
    while ((otg->GRSTCTL & GRSTCTL_RXFFLSH) != 0) {}
    for (auto &c : chans) {
        c.state = State::IDLE;
        c.x = nullptr;
    }
}

/*
  ask the core to halt a channel. The disable goes through the request
  queue, if that is full write CHDIS alone so the channel halts after
  its current transaction (as Linux dwc2_hc_halt)
 */
void AP_USBIP_DWC2::request_halt(uint8_t ci)
{
    auto &hc = otg->hc[ci];
    const bool periodic = (hc.HCCHAR & HCCHAR_EPTYP_MASK) == HCCHAR_EPTYP_INTR ||
                          (hc.HCCHAR & HCCHAR_EPTYP_MASK) == HCCHAR_EPTYP_ISO;
    const uint32_t queue_space = ((periodic ? otg->HPTXSTS : otg->HNPTXSTS) >> 16) & 0xFF;
    uint32_t hcchar = hc.HCCHAR | HCCHAR_CHDIS;
    if (queue_space == 0) {
        hcchar &= ~HCCHAR_CHENA;
    } else {
        hcchar |= HCCHAR_CHENA;
    }
    hc.HCCHAR = hcchar;
    dbg('H', ci, hcchar, queue_space);
}

bool AP_USBIP_DWC2::port_enabled()
{
    const uint32_t hprt = otg->HPRT;
    return (hprt & HPRT_PCSTS) && (hprt & HPRT_PENA);
}

uint8_t AP_USBIP_DWC2::speed()
{
    return (otg->HPRT & HPRT_PSPD_MASK) == HPRT_PSPD_LS ? SPEED_LOW : SPEED_FULL;
}

bool AP_USBIP_DWC2::port_reset()
{
    // full core reset: a halt can wedge the non-periodic request queue
    // (NPTXQTOP stuck on a halt entry), which only a core reset clears
    init();
    for (uint16_t i=0; i<500 && !connected(); i++) {
        hal.scheduler->delay(1);
    }
    if (!connected()) {
        return false;
    }
    hal.scheduler->delay(100);
    for (uint8_t attempt=0; attempt<2; attempt++) {
        const uint32_t hprt = otg->HPRT & ~HPRT_W1C;
        otg->HPRT = hprt | HPRT_PRST;
        hal.scheduler->delay(15);
        otg->HPRT = hprt & ~HPRT_PRST;
        hal.scheduler->delay(20);
        if (!port_enabled()) {
            return false;
        }
        // PHY clock must match the attached device speed, reset again after changing it
        const bool ls = speed() == SPEED_LOW;
        const uint32_t hcfg = ls ? (HCFG_FSLSPCS_6 | HCFG_FSLSS) : (HCFG_FSLSPCS_48 | HCFG_FSLSS);
        if (otg->HCFG == hcfg) {
            break;
        }
        otg->HCFG = hcfg;
        otg->HFIR = ls ? 6000 : 48000;
    }
    for (uint8_t a=0; a<MAX_ADDR; a++) {
        reset_all_toggles(a);
    }
    return port_enabled();
}

void AP_USBIP_DWC2::reset_toggle(uint8_t addr, uint8_t ep)
{
    if (addr >= MAX_ADDR) {
        return;
    }
    if (ep & 0x80) {
        tog_in[addr][ep & 0xF] = HCTSIZ_DPID_DATA0;
    } else {
        tog_out[addr][ep & 0xF] = HCTSIZ_DPID_DATA0;
    }
}

void AP_USBIP_DWC2::reset_all_toggles(uint8_t addr)
{
    if (addr >= MAX_ADDR) {
        return;
    }
    for (uint8_t i=0; i<16; i++) {
        tog_in[addr][i] = tog_out[addr][i] = HCTSIZ_DPID_DATA0;
    }
}

bool AP_USBIP_DWC2::start(Xfer &x)
{
    for (uint8_t ci=0; ci<NUM_CH; ci++) {
        Chan &c = chans[ci];
        if (c.state != State::IDLE) {
            continue;
        }
        c = Chan{};
        c.x = &x;
        x.actual = 0;
        x.status = 0;
        x.done = false;
        c.stage = x.type == EpType::CTRL ? Stage::SETUP : Stage::DATA;
        dbg('A', ci, x.ep | (uint32_t(x.type) << 8) | (uint32_t(x.addr) << 16), x.len);
        if (!start_packet(ci)) {
            c.state = State::PENDING;
        }
        return true;
    }
    return false;
}

// issue one packet on channel ci, false if the TX FIFO has no room yet
bool AP_USBIP_DWC2::start_packet(uint8_t ci)
{
    Chan &c = chans[ci];
    Xfer &x = *c.x;
    const uint16_t mps = mps_of(x);
    const bool ctrl = x.type == EpType::CTRL;
    const uint8_t epnum = x.ep & 0x0F;
    const uint16_t wlen = x.setup[6] | (x.setup[7] << 8);
    const uint8_t *src = nullptr;
    uint16_t len = 0;

    switch (c.stage) {
    case Stage::SETUP:
        c.in = false;
        c.pid = HCTSIZ_DPID_SETUP;
        src = x.setup;
        len = 8;
        break;
    case Stage::DATA:
        c.in = ctrl ? (x.setup[0] & 0x80) != 0 : (x.ep & 0x80) != 0;
        if (!ctrl) {
            c.pid = c.in ? tog_in[addr_of(x)][epnum] : tog_out[addr_of(x)][epnum];
        }
        if (!c.in) {
            src = x.buf + x.actual;
            len = MIN(x.len - x.actual, (uint32_t)mps);
        }
        break;
    case Stage::STATUS:
        // opposite direction to the data stage, IN when there was no data stage
        c.in = !(wlen > 0 && (x.setup[0] & 0x80));
        c.pid = HCTSIZ_DPID_DATA1;
        break;
    }

    if (!ctrl && !c.in) {
        // some devices (e.g. Genesys 05e3:0751 card reader) ACK but drop a bulk OUT
        // packet that arrives while they are servicing a control transfer, so hold
        // OUT packets to a device until its control transfer has finished
        for (uint8_t i=0; i<NUM_CH; i++) {
            const Chan &o = chans[i];
            if (i != ci && o.state != State::IDLE && o.x != nullptr && o.x->type == EpType::CTRL && o.x->addr == x.addr) {
                return false;
            }
        }
    }

    const bool periodic = x.type == EpType::INTR;
    if (!c.in) {
        const uint32_t sts = periodic ? otg->HPTXSTS : otg->HNPTXSTS;
        const uint32_t space_words = sts & 0xFFFF;
        const uint32_t queue_space = (sts >> 16) & 0xFF;
        if (queue_space == 0 || space_words < (len + 3U) / 4U) {
            return false;
        }
    } else if (((periodic ? otg->HPTXSTS : otg->HNPTXSTS) >> 16 & 0xFF) == 0) {
        return false;
    }

    static const uint32_t eptyp[] = { HCCHAR_EPTYP_CTL, HCCHAR_EPTYP_ISO, HCCHAR_EPTYP_BULK, HCCHAR_EPTYP_INTR };
    auto &hc = otg->hc[ci];
    hc.HCINT = 0xFFFFFFFFU;
    hc.HCTSIZ = HCTSIZ_XFRSIZ(c.in ? mps : len) | HCTSIZ_PKTCNT(1) | c.pid;
    uint32_t hcchar = HCCHAR_MPS(mps) | HCCHAR_EPNUM(epnum) | eptyp[uint8_t(x.type)] | HCCHAR_MCNT(1) |
                      HCCHAR_DAD(x.addr) | (c.in ? HCCHAR_EPDIR : 0) | (x.ls ? HCCHAR_LSDEV : 0);
    if (periodic && (otg->HFNUM & 1U) == 0) {
        // schedule for the next (odd) frame
        hcchar |= HCCHAR_ODDFRM;
    }
    hc.HCCHAR = hcchar | HCCHAR_CHENA;
    dbg('S', ci, hcchar, hc.HCTSIZ | (uint32_t(c.stage) << 30));

    for (uint16_t i=0; i<len; i+=4) {
        uint32_t w = 0;
        memcpy(&w, src+i, MIN(4, len-i));
        otg->FIFO[ci][0] = w;
    }
    c.pkt_len = len;
    c.rx = 0;
    c.state = State::ACTIVE;
    return true;
}

// pop received IN data from the shared RX FIFO into the owning transfer
void AP_USBIP_DWC2::drain_rx()
{
    while (otg->GINTSTS & GINTSTS_RXFLVL) {
        const uint32_t st = otg->GRXSTSP;
        const uint8_t ci = st & 0xF;
        const uint16_t bcnt = (st >> 4) & 0x7FF;
        const uint8_t pktsts = (st >> 17) & 0xF;
        if (pktsts != 2) {
            // transfer complete / toggle error / halted markers carry no data
            dbg('r', ci, st, 0);
            continue;
        }
        Chan *c = (ci < NUM_CH && chans[ci].x != nullptr) ? &chans[ci] : nullptr;
        // only the data stage of a transfer keeps bytes, status stage IN is zero length
        const bool keep = c != nullptr && c->stage == Stage::DATA;
        uint32_t w0 = 0;
        for (uint16_t i=0; i<bcnt; i+=4) {
            const uint32_t w = otg->FIFO[0][0];
            if (i == 0) {
                w0 = w;
            }
            if (!keep) {
                continue;
            }
            const uint32_t off = c->x->actual + c->rx + i;
            const uint32_t n = MIN(4U, uint32_t(bcnt - i));
            if (off + n <= c->x->len) {
                memcpy(c->x->buf + off, &w, n);
            } else {
                c->overflow = true;
            }
        }
        dbg('R', ci, st, w0);
        if (c != nullptr) {
            c->rx += bcnt;
        }
    }
}

void AP_USBIP_DWC2::save_toggle(uint8_t ci)
{
    Chan &c = chans[ci];
    if (c.x->type == EpType::CTRL || c.stage != Stage::DATA) {
        return;
    }
    const uint32_t pid = otg->hc[ci].HCTSIZ & HCTSIZ_DPID_MASK;
    (c.in ? tog_in : tog_out)[addr_of(*c.x)][c.x->ep & 0xF] = pid;
}

// handle XFRC for one packet, return what to do next
AP_USBIP_DWC2::Next AP_USBIP_DWC2::packet_done(uint8_t ci)
{
    Chan &c = chans[ci];
    Xfer &x = *c.x;
    const bool ctrl = x.type == EpType::CTRL;
    const uint16_t mps = mps_of(x);
    c.errors = 0;
    c.result = 0;

    switch (c.stage) {
    case Stage::SETUP: {
        const uint16_t wlen = x.setup[6] | (x.setup[7] << 8);
        c.stage = wlen > 0 ? Stage::DATA : Stage::STATUS;
        c.pid = HCTSIZ_DPID_DATA1;
        return Next::RESTART;
    }
    case Stage::DATA: {
        const uint32_t next_pid = otg->hc[ci].HCTSIZ & HCTSIZ_DPID_MASK;
        if (ctrl) {
            c.pid = next_pid;
        } else {
            save_toggle(ci);
        }
        bool last;
        if (c.in) {
            if (c.overflow) {
                c.result = USBIP_EOVERFLOW;
                x.actual = x.len;
                return Next::COMPLETE;
            }
            x.actual += c.rx;
            last = c.rx < mps || x.actual >= x.len;
        } else {
            x.actual += c.pkt_len;
            last = x.actual >= x.len;
            if (last && !ctrl && x.zlp && x.len > 0 && (x.len % mps) == 0 && !c.zlp_sent) {
                c.zlp_sent = true;
                last = false;
            }
        }
        if (!last) {
            return Next::RESTART;
        }
        if (ctrl) {
            c.stage = Stage::STATUS;
            return Next::RESTART;
        }
        return Next::COMPLETE;
    }
    case Stage::STATUS:
        return Next::COMPLETE;
    }
    return Next::COMPLETE;
}

void AP_USBIP_DWC2::finish(uint8_t ci, Next next)
{
    Chan &c = chans[ci];
    dbg('F', ci, uint32_t(next) | (uint32_t(c.stage) << 8), c.x ? c.x->actual : 0xFFFF);
    switch (next) {
    case Next::NONE:
        break;
    case Next::RESTART:
        c.state = start_packet(ci) ? State::ACTIVE : State::PENDING;
        break;
    case Next::COMPLETE:
        c.x->status = c.result;
        c.x->done = true;
        FALLTHROUGH;
    case Next::DROP:
        c.state = State::IDLE;
        c.x = nullptr;
        break;
    }
}

void AP_USBIP_DWC2::poll()
{
    drain_rx();
    const bool connected = (otg->HPRT & HPRT_PCSTS) != 0;

    for (uint8_t ci=0; ci<NUM_CH; ci++) {
        Chan &c = chans[ci];
        auto &hc = otg->hc[ci];
        if (c.state == State::IDLE) {
            continue;
        }
        if (!connected) {
            // fail every transfer, then force the hardware channels off
            for (auto &d : chans) {
                if (d.state != State::IDLE) {
                    d.x->status = USBIP_ENODEV;
                    d.x->done = true;
                }
            }
            cleanup_channels();
            return;
        }
        if (c.state == State::PENDING) {
            if (start_packet(ci)) {
                c.state = State::ACTIVE;
            }
            continue;
        }
        const uint32_t hcint = hc.HCINT;
        if (hcint != 0) {
            dbg(c.state == State::HALTING ? 'h' : 'I', ci, hcint, hc.HCTSIZ);
        }
        if (c.state == State::HALTING) {
            if ((hcint & HCINT_CHH) || (hc.HCCHAR & HCCHAR_CHENA) == 0) {
                hc.HCINT = hcint;
                if ((hcint & HCINT_XFRC) && c.next == Next::RESTART) {
                    // the core retried after the NAK and the packet got through before the halt
                    c.next = packet_done(ci);
                }
                finish(ci, c.next);
            }
            continue;
        }

        Next next;
        if (hcint & HCINT_XFRC) {
            next = packet_done(ci);
        } else if (hcint & HCINT_STALL) {
            c.result = USBIP_EPIPE;
            next = Next::COMPLETE;
        } else if (hcint & HCINT_BBERR) {
            c.result = USBIP_EOVERFLOW;
            next = Next::COMPLETE;
        } else if (hcint & (HCINT_TRERR | HCINT_DTERR | HCINT_AHBERR)) {
            if (++c.errors < MAX_ERRORS) {
                next = Next::RESTART;
            } else {
                c.result = USBIP_EPROTO;
                next = Next::COMPLETE;
            }
        } else if (hcint & (HCINT_NAK | HCINT_FRMOR)) {
            // the device answered, so earlier transaction errors were transient
            c.errors = 0;
            next = Next::RESTART;
        } else if (hcint & HCINT_CHH) {
            // halted with no recognised reason, count it as an error
            if (++c.errors < MAX_ERRORS) {
                next = Next::RESTART;
            } else {
                c.result = USBIP_EPROTO;
                next = Next::COMPLETE;
            }
        } else {
            continue;
        }
        hc.HCINT = hcint;
        if ((hc.HCCHAR & HCCHAR_CHENA) && !(hcint & HCINT_CHH)) {
            request_halt(ci);
            c.next = next;
            c.state = State::HALTING;
            continue;
        }
        finish(ci, next);
    }
}

// synchronously halt a channel, discarding its data
void AP_USBIP_DWC2::halt_wait(uint8_t ci)
{
    auto &hc = otg->hc[ci];
    if (hc.HCCHAR & HCCHAR_CHENA) {
        request_halt(ci);
        const uint32_t t0 = AP_HAL::micros();
        while ((hc.HCINT & HCINT_CHH) == 0 && AP_HAL::micros() - t0 < 5000) {
            drain_rx();
        }
    }
    hc.HCINT = 0xFFFFFFFFU;
}

void AP_USBIP_DWC2::cancel(Xfer &x)
{
    for (uint8_t ci=0; ci<NUM_CH; ci++) {
        Chan &c = chans[ci];
        if (c.state == State::IDLE || c.x != &x) {
            continue;
        }
        if (c.state != State::PENDING) {
            halt_wait(ci);
            save_toggle(ci);
        }
        finish(ci, Next::DROP);
    }
}

AP_USBIP_HCD *AP_USBIP_HCD_create()
{
    return NEW_NOTHROW AP_USBIP_DWC2();
}

#endif // AP_USBIP_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
