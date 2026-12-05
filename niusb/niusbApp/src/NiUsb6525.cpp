#include "NiUsb6525.h"

namespace niusb {
namespace n6525 {

static Bytes u32(uint32_t v)
{
    return {uint8_t(v >> 24), uint8_t(v >> 16), uint8_t(v >> 8), uint8_t(v)};
}

Bytes msg6525(uint8_t verb, uint8_t subsys, const Bytes &payload)
{
    return familyMsg(FAMILY, 1, verb, subsys, 0, payload, 1);
}

Bytes relayWrite(uint8_t value, uint8_t mask)
{
    Bytes p = u32(mask);
    Bytes v = u32(uint8_t(value & mask));
    p.insert(p.end(), v.begin(), v.end());
    return msg6525(0x09, SUB_LINES, p);
}

Bytes diRead()
{
    return msg6525(0x08, SUB_LINES);
}

Bytes diTaskStart()
{
    return msg6525(0x0A, SUB_DI_TASK, u32(3));
}

} // namespace n6525

using namespace n6525;

Device6525::Device6525(Bus &bus, std::string serial, bool offAtOpen)
    : bus_(bus), want_(std::move(serial)), offAtOpen_(offAtOpen)
{
}

void Device6525::forget()
{
    relays_ = 0;
    known_ = 0;
    diStarted_ = false;
    diRaw_ = 0;
}

void Device6525::close()
{
    t_.reset();
    forget();
}

void Device6525::open()
{
    close();
    try {
        for (const UnitInfo &u : bus_.list())
            if (u.pid == PID && (want_.empty() || u.serial == want_)) {
                t_ = bus_.open(u);
                info_ = u;
                drain(*t_, EP_REPLY, 512);
                if (offAtOpen_)
                    relayWrite(0, ALL);
                return;
            }
        throw Error(std::string("no NI ") + MODEL + (want_.empty() ? std::string() : " with serial " + want_) +
                    " found");
    } catch (...) {
        close();
        throw;
    }
}

void Device6525::adopt(std::unique_ptr<Transport> t, const UnitInfo &u)
{
    t_ = std::move(t);
    info_ = u;
    forget();
}

Bytes Device6525::check(const Bytes &m)
{
    if (!t_)
        throw TransportError(std::string("no ") + MODEL + " open");
    Bytes r = exchange(*t_, m, 5000, int(replyTimeout * 1000));
    checkStatus(m, r);
    return r;
}

uint8_t Device6525::diRead()
{
    if (!diStarted_) {
        check(diTaskStart());
        diStarted_ = true;
    }
    Bytes r = check(n6525::diRead());
    if (r.size() < 16)
        throw Error("short DI reply: " + toHex(r));
    diRaw_ = be32(&r[12]);
    return uint8_t(diRaw_ & 0xFF);
}

uint8_t Device6525::relayWrite(uint8_t value, uint8_t mask)
{
    if (!mask)
        return relays_;
    // The unit takes a write's value as the whole relay byte, whatever its
    // mask (the bench, 2026-12-04: Bo1 on, then Bo2 on with mask 02 turned
    // line 0 off). So every write is NI-DAQmx's whole byte, and a write that
    // names some lines is refused, nothing sent, while any other line is
    // unknown: sending it would drive the unknown lines to whatever this
    // driver guessed.
    if (mask != ALL && known_ != ALL)
        throw Error("relay lines " + toHex(Bytes{uint8_t(~known_ & ~mask & ALL)}) +
                    " not known since the open: write all eight relays first (BoWord), or open with relays_off_at_open");
    uint8_t next = uint8_t((relays_ & ~mask) | (value & mask));
    try {
        check(n6525::relayWrite(next, ALL));
    } catch (const TransportError &) {
        throw;  // the port closes the unit, which forgets every line
    } catch (...) {
        known_ = 0;  // refused: the unit's byte is not known now
        throw;
    }
    relays_ = next;
    known_ = ALL;
    return relays_;
}

} // namespace niusb
