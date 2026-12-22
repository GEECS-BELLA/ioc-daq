/* One NI USB-6525 (8 solid-state relays on port 0, 8 isolated inputs on port
 * 1; digital only): its protocol, as decoded from USB captures of NI-DAQmx 20,
 * and the unit. Plain C++17 over the same Bus/Transport as the 621x and the
 * 6008 (libusb, the fake, the tests' replay). tests/test_cpp.py holds it to
 * NI-DAQmx's bytes. Not thread safe: the asyn port serializes every call.
 *
 * The 6525 needs no firmware: it enumerates ready as 3923:71DF (full speed,
 * interface 0, bulk ep01 out and ep81 in, an interrupt ep83 not used here).
 * The framing is NiUsbProtocol's with family byte 04; every message is kind 1
 * and gets one ep81 reply (byte 11 the status, 02 ok; data from byte 12). The
 * messages used:
 *
 *   09 04 02  mask(u32) value(u32)  the relays: bit n = line n; NI-DAQmx
 *                                   always sends mask ff and the whole byte
 *   08 04 02                        the inputs: reply data u32 (see diRead)
 *   0a 04 05  00000003              sent by NI-DAQmx at each DI task start
 *
 * The unit has no relay readback in NI-DAQmx's use of it (a DO read makes no
 * USB traffic: DAQmx answers from memory), so the relays' state here is the
 * last written since the open, and it is known for all eight lines or none
 * (every write is the whole byte); the per-line known mask and the
 * Bo<n>_Known records keep their per-line form for clients.
 *
 * Opening the unit writes nothing to the relays unless told to: restoreAtOpen
 * (the byte last written, which the IOC keeps in a file: saveRelays) or
 * offAtOpen. With the byte restored, a start or a reconnect leaves every
 * relay known and where it was last put, whether or not the unit lost power.
 * NI-DAQmx's start of the unit after enumeration (five messages, one of them
 * all relays off) is not sent: README "NI USB-6525". */
#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "NiUsbTransport.h"

namespace niusb {
namespace n6525 {

constexpr uint16_t PID = 0x71DF;
constexpr const char *MODEL = "USB-6525";
constexpr uint8_t FAMILY = 0x04;
constexpr uint8_t SUB_LINES = 0x02, SUB_DI_TASK = 0x05;
constexpr int N_RELAYS = 8, N_DI = 8;
constexpr uint8_t ALL = 0xFF;

Bytes msg6525(uint8_t verb, uint8_t subsys, const Bytes &payload = {});
Bytes relayWrite(uint8_t value, uint8_t mask = ALL);
Bytes diRead();
Bytes diTaskStart();

/* The relay byte kept in a file across IOC restarts (one line, the byte in
 * decimal). loadRelays: 0-255, or -1 with problem set (no file yet, not
 * readable, not a byte). saveRelays: written to path.tmp, flushed and renamed
 * over path, so a crash leaves the old byte or the new one; throws Error. */
int loadRelays(const std::string &path, std::string &problem);
void saveRelays(const std::string &path, uint8_t value);

} // namespace n6525

class Device6525 {
public:
    /* serial: the unit's USB serial (e.g. 01ABCDEF), or "" for the first.
     * offAtOpen: write every relay off after each open, as NI-DAQmx does
     * when it starts the unit (README: an open question for the maintainer). */
    Device6525(Bus &bus, std::string serial, bool offAtOpen = false);

    /* The relay byte written at each open (the start and every reconnect),
     * whole, before anything else: 0-255, or -1 for none. Takes precedence
     * over offAtOpen. The IOC sets it from its saved byte and after each
     * write, so a reopen restores the byte last written. A restore the unit
     * refuses (a status error, not a USB one) leaves the unit open, every
     * line unknown, and says why in restoreProblem; a USB error fails the
     * open as before. */
    int restoreAtOpen = -1;
    std::string restoreProblem;

    void open();
    void close();
    bool isOpen() const { return t_ != nullptr; }
    const std::string &serial() const { return info_.serial; }

    /* The eight inputs, and the reply's whole data word (for the bench: the
     * captures had every line low, so the byte the lines occupy is our
     * inference, the word's low byte). The first read after an open is
     * preceded by NI-DAQmx's DI task start message. */
    uint8_t diRead();
    uint32_t diRaw() const { return diRaw_; }

    /* The relays: the lines in mask take value's bits. The unit takes a
     * write's value as the whole byte whatever its mask (the bench,
     * 2026-12-04), so every write is NI-DAQmx's message, mask ff and the whole
     * byte, and a write naming some lines is refused, nothing sent, until
     * every line is known (written since the open: a whole-byte write, the
     * restore of restoreAtOpen or the all-off of offAtOpen). Returns the
     * state as known. A refusal by the unit leaves every line unknown. */
    uint8_t relayWrite(uint8_t value, uint8_t mask);
    uint8_t relays() const { return relays_; }
    uint8_t known() const { return known_; }   // bit n: line n written since the open
    /* The whole byte of the last relay write sent, taken or not (a USB error
     * may come after the unit took it): the latest intent. -1 before any. */
    int attempted() const { return attempted_; }

    /* For the tests: adopt an open transport, no I/O. */
    void adopt(std::unique_ptr<Transport> t, const UnitInfo &u);

    Bytes check(const Bytes &m);

    double replyTimeout = 5.0;   // s

private:
    void forget();

    Bus &bus_;
    std::string want_;
    bool offAtOpen_;
    std::unique_ptr<Transport> t_;
    UnitInfo info_;
    uint8_t relays_ = 0, known_ = 0;
    int attempted_ = -1;
    bool diStarted_ = false;
    uint32_t diRaw_ = 0;
};

} // namespace niusb
