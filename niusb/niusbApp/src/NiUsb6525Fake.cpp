#include "NiUsb6525Fake.h"

namespace niusb {

using namespace n6525;

void Fake6525Unit::command(const Bytes &m)
{
    received.push_back(m);
    if (m.size() < 12 || m[6] != 1)
        return;
    if (refuse || m[8] != FAMILY) {
        replies.push_back(replyTo(m, 6));
        return;
    }
    uint8_t verb = m[7], sub = m[9];
    if (sub == SUB_LINES && verb == 0x09 && m.size() >= 20) {
        // as the unit does (the bench, 2026-12-04): the value is the whole
        // byte, the mask is not applied
        relays = uint8_t(be32(&m[16]));
        replies.push_back(replyTo(m, 2));
    } else if (sub == SUB_LINES && verb == 0x08) {
        replies.push_back(replyTo(m, 2, {0, 0, 0, loopback ? relays : inputs}));
    } else {
        replies.push_back(replyTo(m, 2));
    }
}

namespace {

class Fake6525Transport : public Transport {
public:
    Fake6525Transport(Fake6525Bus &bus, std::shared_ptr<Fake6525Unit> u) : bus_(bus), u_(std::move(u)) {}

    void ctrlOut(uint8_t, uint16_t, uint16_t, const Bytes &, int) override
    {
        throw TransportError("fake 6525: no vendor control requests");
    }
    Bytes ctrlIn(uint8_t, uint16_t, uint16_t, uint16_t, int) override
    {
        throw TransportError("fake 6525: no vendor control requests");
    }

    void write(uint8_t ep, const Bytes &data, int) override
    {
        std::lock_guard<std::mutex> g(bus_.lock);
        gone();
        if (ep != EP_CMD)
            throw TransportError("fake 6525: write to ep " + std::to_string(ep));
        u_->command(data);
    }

    Bytes read(uint8_t ep, size_t maxLen, int) override
    {
        std::lock_guard<std::mutex> g(bus_.lock);
        gone();
        if (ep != EP_REPLY)
            throw TransportError("fake 6525: read from ep " + std::to_string(ep));
        if (u_->replies.empty())
            throw Timeout("fake 6525: no reply pending");
        Bytes r = u_->replies.front();
        u_->replies.pop_front();
        if (r.size() > maxLen)
            r.resize(maxLen);
        return r;
    }

private:
    void gone() const
    {
        if (!u_->present)
            throw TransportError("fake 6525: LIBUSB_ERROR_NO_DEVICE (unplugged)");
    }
    Fake6525Bus &bus_;
    std::shared_ptr<Fake6525Unit> u_;
};

} // namespace

std::shared_ptr<Fake6525Unit> Fake6525Bus::add(const std::string &serial)
{
    std::lock_guard<std::mutex> g(lock);
    units.push_back(std::make_shared<Fake6525Unit>(serial));
    return units.back();
}

std::vector<UnitInfo> Fake6525Bus::list()
{
    std::lock_guard<std::mutex> g(lock);
    std::vector<UnitInfo> out;
    for (size_t i = 0; i < units.size(); i++) {
        if (!units[i]->present)
            continue;
        UnitInfo u;
        u.bus = 1;
        u.ports = {int(i) + 1};
        u.pid = PID;
        u.serial = units[i]->serial;
        out.push_back(u);
    }
    return out;
}

std::unique_ptr<Transport> Fake6525Bus::open(const UnitInfo &unit)
{
    std::lock_guard<std::mutex> g(lock);
    if (unit.ports.empty() || unit.ports[0] < 1 || size_t(unit.ports[0]) > units.size() ||
        !units[unit.ports[0] - 1]->present)
        throw TransportError("fake 6525: no such unit");
    return std::make_unique<Fake6525Transport>(*this, units[unit.ports[0] - 1]);
}

} // namespace niusb
