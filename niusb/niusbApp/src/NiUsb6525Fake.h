/* A device-level fake of the USB-6525 (geecs-epics decision 13): a Bus whose
 * units answer the protocol as the captured 6525 did under NI-DAQmx. Relay n
 * loops back to input n unless loopback is off (then the inputs read
 * `inputs`); a relay write takes its value as the whole byte and ignores its
 * mask, as the unit does (the bench, 2026-12-04; README "NI USB-6525"). A
 * unit can be unplugged and plugged back, and can refuse every message. The
 * IOC's simulate mode runs on it, as do the tests. */
#pragma once

#include <deque>
#include <memory>
#include <mutex>

#include "NiUsb6525.h"

namespace niusb {

struct Fake6525Unit {
    explicit Fake6525Unit(std::string serial) : serial(std::move(serial)) {}

    std::string serial;
    bool present = true;
    bool refuse = false;          // answer every message with status 06
    bool loopback = true;         // input n reads relay n
    uint8_t relays = 0;           // the relays' state, as the unit holds it
    uint8_t inputs = 0;           // the inputs when loopback is off
    std::deque<Bytes> replies;
    std::vector<Bytes> received;  // every ep01 message, for the tests

    void command(const Bytes &m);
};

class Fake6525Bus : public Bus {
public:
    std::vector<std::shared_ptr<Fake6525Unit>> units;
    std::mutex lock;

    std::shared_ptr<Fake6525Unit> add(const std::string &serial);
    std::vector<UnitInfo> list() override;
    std::unique_ptr<Transport> open(const UnitInfo &unit) override;
    void sleep(double) override {}
};

} // namespace niusb
