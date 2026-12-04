/* The replay of a NI-DAQmx capture as a Bus: the unit's replies (ep81) and
 * samples (ep82), each due once as many ep01 messages have been sent as
 * preceded it in the capture (a read before then times out, as on the unit);
 * every message the driver sends is printed as "ep01 <hex>", for the test to
 * compare with what NI-DAQmx sent. Shared by the 6008's and the 6525's replay
 * tools. */
#pragma once

#include <algorithm>
#include <deque>
#include <iostream>
#include <memory>
#include <string>

#include "NiUsbTransport.h"

namespace niusb {
namespace replay {

struct Due {
    size_t after;
    Bytes data;
};

struct Replay {
    std::deque<Due> ep81, ep82;
    size_t writes = 0;
};

class ReplayTransport : public Transport {
public:
    explicit ReplayTransport(Replay &r) : r_(r) {}
    void ctrlOut(uint8_t, uint16_t, uint16_t, const Bytes &, int) override { throw Error("replay: control out"); }
    Bytes ctrlIn(uint8_t, uint16_t, uint16_t, uint16_t, int) override { throw Error("replay: control in"); }
    void write(uint8_t ep, const Bytes &data, int) override
    {
        std::cout << "ep" << (ep < 16 ? "0" : "") << std::hex << int(ep) << std::dec << " " << toHex(data) << "\n";
        r_.writes++;
    }
    Bytes read(uint8_t ep, size_t maxLen, int) override
    {
        std::deque<Due> &q = ep == EP_REPLY ? r_.ep81 : r_.ep82;
        if (q.empty() || q.front().after > r_.writes)
            throw Timeout("replay: nothing due on ep " + std::to_string(ep));
        Bytes &x = q.front().data;
        Bytes out(x.begin(), x.begin() + std::min(maxLen, x.size()));
        x.erase(x.begin(), x.begin() + out.size());
        if (x.empty())
            q.pop_front();
        return out;
    }

private:
    Replay &r_;
};

/* One unit of product ID pid, serial REPLAY, on the replay. */
class ReplayBus : public Bus {
public:
    ReplayBus(Replay &r, uint16_t pid) : r_(r), pid_(pid) {}
    std::vector<UnitInfo> list() override
    {
        UnitInfo u;
        u.bus = 1;
        u.ports = {1};
        u.pid = pid_;
        u.serial = "REPLAY";
        return {u};
    }
    std::unique_ptr<Transport> open(const UnitInfo &) override { return std::make_unique<ReplayTransport>(r_); }
    void sleep(double) override {}

private:
    Replay &r_;
    uint16_t pid_;
};

/* A script line "ep81|ep82 <after> <hex>" queued; false if the line is not one. */
inline bool queue(Replay &r, const std::string &op, std::istream &ls)
{
    if (op != "ep81" && op != "ep82")
        return false;
    size_t after;
    std::string h;
    ls >> after >> h;
    (op == "ep81" ? r.ep81 : r.ep82).push_back({after, fromHex(h)});
    return true;
}

} // namespace replay
} // namespace niusb
