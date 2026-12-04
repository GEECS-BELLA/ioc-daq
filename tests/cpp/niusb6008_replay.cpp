/* Replays a NI-DAQmx capture of a USB-6008 against the driver: the script
 * (from tests/replay6008.py) queues the unit's replies and samples, each due
 * once as many ep01 messages have been sent as preceded it in the capture,
 * and names the calls; every message the driver sends is printed, for the
 * test to compare with what NI-DAQmx sent.
 *
 * script lines:
 *   cal <hex>                  adopt an open unit with this calibration memory (no I/O)
 *   ep81|ep82 <after> <hex>    a reply or sample transfer, due after <after> messages
 *   open                       find the unit and read its calibration
 *   ai <chan> <range> <RSE|DIFF> <n>
 *   timed <c,c,...> <rate> <n> <range> <mode>
 *   ao <chan> <volts> | do <value> | di <port>
 * output lines: ep01 <hex>, result <...>, error <what>. */
#include <fstream>
#include <iostream>
#include <sstream>

#include "NiUsb6008.h"
#include "replay_transport.h"

using namespace niusb;
using namespace niusb::n6008;
using namespace niusb::replay;

namespace {

Term mode(const std::string &s)
{
    if (s == "RSE")
        return Term::RSE;
    if (s == "DIFF")
        return Term::DIFF;
    throw Error("mode " + s);
}

} // namespace

int main(int argc, char **argv)
{
    if (argc != 2) {
        std::cerr << "usage: niusb6008_replay SCRIPT\n";
        return 2;
    }
    std::ifstream in(argv[1]);
    Replay r;
    ReplayBus bus(r, PID);
    Device6008 dev(bus, "");
    std::string line;
    std::cout.precision(12);
    while (std::getline(in, line)) {
        std::istringstream ls(line);
        std::string op;
        ls >> op;
        try {
            if (op.empty() || op[0] == '#') {
                continue;
            } else if (op == "cal") {
                std::string h;
                ls >> h;
                UnitInfo u;
                u.pid = PID;
                u.serial = "REPLAY";
                dev.adopt(std::make_unique<ReplayTransport>(r), u, fromHex(h));
            } else if (queue(r, op, ls)) {
                continue;
            } else if (op == "open") {
                dev.open();
                std::cout << "result open " << toHex(dev.calMemory()) << "\n";
            } else if (op == "ai") {
                int ch;
                uint32_t n;
                double range;
                std::string m;
                ls >> ch >> range >> m >> n;
                std::vector<uint16_t> w = dev.aiReadWords(ch, range, mode(m), n);
                std::cout << "result ai";
                for (uint16_t x : w)
                    std::cout << " " << dev.scale(x, range, mode(m), ch);
                std::cout << "\n";
            } else if (op == "timed") {
                std::string cs, m;
                double rate, range;
                uint32_t n;
                ls >> cs >> rate >> n >> range >> m;
                std::vector<int> chans;
                std::stringstream ss(cs);
                for (std::string c; std::getline(ss, c, ',');)
                    chans.push_back(std::stoi(c));
                std::vector<uint16_t> w = dev.aiTimedWords(chans, rate, n, range, mode(m));
                std::cout << "result timed " << w.size();
                for (size_t i = 0; i < std::min<size_t>(w.size(), 6); i++)
                    std::cout << " " << dev.scale(w[i], range, mode(m), chans[i % chans.size()]);
                std::cout << "\n";
            } else if (op == "ao") {
                int ch;
                double v;
                ls >> ch >> v;
                int16_t code = dev.aoWrite(ch, v);
                std::cout << "result ao " << code << "\n";
            } else if (op == "do") {
                int v;
                ls >> v;
                int now = dev.doWrite(uint8_t(v));  // its requests print first
                std::cout << "result do " << now << "\n";
            } else if (op == "di") {
                int p;
                ls >> p;
                int v = dev.diRead(uint8_t(p));
                std::cout << "result di " << v << "\n";
            } else {
                throw Error("unknown script line: " + line);
            }
        } catch (const std::exception &e) {
            std::cout << "error " << e.what() << "\n";
        }
    }
    return 0;
}
