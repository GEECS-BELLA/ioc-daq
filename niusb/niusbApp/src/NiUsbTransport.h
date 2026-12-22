/* What the device code needs from USB, so the same code runs on libusb, on
 * the fake (NiUsbFake) and on the tests' replay of a NI-DAQmx capture. */
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "NiUsbProtocol.h"

namespace niusb {

/* One opened unit. Errors are TransportError (Timeout on a timeout). */
class Transport {
public:
    virtual ~Transport() = default;
    /* Vendor control requests on the default pipe (bmRequestType 0x40 / 0xC0). */
    virtual void ctrlOut(uint8_t req, uint16_t value, uint16_t index, const Bytes &data, int timeoutMs) = 0;
    virtual Bytes ctrlIn(uint8_t req, uint16_t value, uint16_t index, uint16_t length, int timeoutMs) = 0;
    virtual void write(uint8_t ep, const Bytes &data, int timeoutMs) = 0;
    /* One transfer of at most maxLen bytes. */
    virtual Bytes read(uint8_t ep, size_t maxLen, int timeoutMs) = 0;
};

/* A unit on the bus as enumerated: blank (PID_BLANK, no serial) or loaded. */
struct UnitInfo {
    uint16_t pid = 0;
    std::string serial;
    int bus = 0;
    std::vector<int> ports;   // the port path, which survives a renumeration
    int address = 0;          // the bus address, new at each enumeration (0: unknown)
    bool samePlace(const UnitInfo &o) const { return bus == o.bus && ports == o.ports; }
};

/* One request on an open unit: m on ep01 and, for a kind-1 message (byte 6),
 * its ep81 reply on m's channel, replies on other channels skipped (64 at
 * most); a kind-0 message gets none ({}). The USB-6008 and USB-6525 use it;
 * the 621x keeps its own copy (NiUsb621x.cpp), frozen with its bench proof. */
inline Bytes exchange(Transport &t, const Bytes &m, int writeTimeoutMs, int replyTimeoutMs)
{
    t.write(EP_CMD, m, writeTimeoutMs);
    if (m.size() < 7 || m[6] != 1)
        return {};
    for (int stray = 0; stray < 64; stray++) {
        Bytes r = t.read(EP_REPLY, 512, replyTimeoutMs);
        if (r.size() >= 12 && r[0] == m[0] && r[1] == m[1])
            return r;
    }
    throw TransportError("no reply on channel " + std::to_string(m.size() > 1 ? m[1] : 0) + " among 64");
}

/* A reply whose status (byte 11) is not 02 is a refusal: Error, not a
 * transport failure. An empty reply (kind 0) passes. */
inline const Bytes &checkStatus(const Bytes &m, const Bytes &r)
{
    if (!r.empty() && r[11] != 2)
        throw Error("refused (status " + std::to_string(r[11]) + "): " + toHex(m) + " -> " + toHex(r));
    return r;
}

/* Drop what an interrupted transaction (a killed or crashed IOC) left on ep,
 * which would be taken for the answers to the next requests. */
inline void drain(Transport &t, uint8_t ep, size_t maxLen)
{
    for (int i = 0; i < 64; i++) {
        try {
            if (t.read(ep, maxLen, 100).empty())
                break;
        } catch (const Timeout &) {
            break;
        }
    }
}

class Bus {
public:
    virtual ~Bus() = default;
    /* The units on the bus. Called only while no transport from open() is
     * alive: the libusb bus renews its context here (see NiUsbLibusb.cpp). */
    virtual std::vector<UnitInfo> list() = 0;
    /* Open a unit. A loaded one gets its interface claimed (and a
     * configuration set only if it has none: a second SET_CONFIGURATION
     * wedges this firmware); a blank one needs only its default pipe. */
    virtual std::unique_ptr<Transport> open(const UnitInfo &unit) = 0;
    virtual void sleep(double seconds) = 0;
    /* A USB port reset of the unit (the host enumerates it again and sets
     * its configuration); none on a bus that has no such thing. */
    virtual void reset(const UnitInfo &) {}
};

} // namespace niusb
