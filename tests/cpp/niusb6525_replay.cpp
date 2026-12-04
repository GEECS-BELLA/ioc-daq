/* Replays a NI-DAQmx capture of a USB-6525 against the driver (the script
 * from tests/test_cpp.py; replay_transport.h serves it); every message the
 * driver sends is printed, for the test to compare with what NI-DAQmx sent.
 *
 * script lines:
 *   ep81 <after> <hex>      a reply, due after <after> messages
 *   open | open-off         find the unit (open-off: relays off at the open)
 *   di                      read the inputs
 *   relay <value> <mask>    write the relays (hex)
 * output lines: ep01 <hex>, result <...>, error <what>. */
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>

#include "NiUsb6525.h"
#include "replay_transport.h"

using namespace niusb;
using namespace niusb::replay;

int main(int argc, char **argv)
{
    if (argc != 2) {
        std::cerr << "usage: niusb6525_replay SCRIPT\n";
        return 2;
    }
    std::ifstream in(argv[1]);
    Replay r;
    ReplayBus bus(r, n6525::PID);
    std::unique_ptr<Device6525> dev;
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream ls(line);
        std::string op;
        ls >> op;
        try {
            if (op.empty() || op[0] == '#' || queue(r, op, ls)) {
                continue;
            } else if (op == "open" || op == "open-off") {
                dev = std::make_unique<Device6525>(bus, "", op == "open-off");
                dev->open();
                std::cout << "result open " << dev->serial() << " known " << int(dev->known()) << "\n";
            } else if (op == "di") {
                int v = dev->diRead();
                std::cout << "result di " << v << " raw " << dev->diRaw() << "\n";
            } else if (op == "relay") {
                std::string v, m;
                ls >> v >> m;
                int now = dev->relayWrite(uint8_t(std::stoul(v, nullptr, 16)), uint8_t(std::stoul(m, nullptr, 16)));
                std::cout << "result relay " << now << " known " << int(dev->known()) << "\n";
            } else {
                throw Error("unknown script line: " + line);
            }
        } catch (const std::exception &e) {
            std::cout << "error " << e.what() << "\n";
        }
    }
    return 0;
}
