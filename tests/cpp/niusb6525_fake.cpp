/* The USB-6525 driver against its fake (decision 13): the open leaves the
 * relays alone, the inputs, the whole-byte relay writes and the refusal of a
 * one-line write while lines are unknown, the readback's known
 * lines, refusals, an unplug and replug, the relays-off-at-open option, and
 * the saved byte restored at each open and its file.
 * Prints one "check <name> <ok|FAIL> <detail>" line per check. */
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>

#include <unistd.h>

#include "NiUsb6525.h"
#include "NiUsb6525Fake.h"

using namespace niusb;
using namespace niusb::n6525;

static int failures = 0;

static void check(const std::string &name, bool ok, const std::string &detail = "")
{
    std::cout << "check " << name << " " << (ok ? "ok" : "FAIL") << " " << detail << "\n";
    failures += !ok;
}

static bool relaysWritten(const Fake6525Unit &u)
{
    for (const Bytes &m : u.received)
        if (m.size() >= 10 && m[7] == 0x09 && m[9] == SUB_LINES)
            return true;
    return false;
}

static std::string last(const Fake6525Unit &u)
{
    return u.received.empty() ? "" : toHex(u.received.back());
}

int main()
{
    Fake6525Bus bus;
    auto a = bus.add("FAKEA");
    auto b = bus.add("FAKEB");
    a->relays = 0x24;  // the state an earlier IOC left: two plungers in

    Device6525 d(bus, "FAKEA");
    d.open();
    check("open-by-serial", d.serial() == "FAKEA" && b->received.empty());
    check("open-writes-nothing", a->received.empty() && a->relays == 0x24, std::to_string(a->received.size()));
    check("open-knows-no-line", d.known() == 0);

    // the inputs: the DI task start once, then a read per call
    check("di-loopback", d.diRead() == 0x24 && d.diRaw() == 0x24);
    d.diRead();
    check("di-task-start-once", a->received.size() == 3 && toHex(a->received[0]) == "00010010000c010a0405000000000003" &&
                                    toHex(a->received[1]) == "0001000c0008010804020000" && a->received[2] == a->received[1],
          std::to_string(a->received.size()));
    check("di-does-not-touch-relays", !relaysWritten(*a) && a->relays == 0x24);

    // one line while the others are unknown: refused, nothing sent (the unit
    // takes any write as the whole byte, so it would drive the unknown lines)
    a->received.clear();
    try {
        d.relayWrite(0x01, 0x01);
        check("unknown-refused", false, "not refused");
    } catch (const TransportError &e) {
        check("unknown-refused", false, std::string("a transport error: ") + e.what());
    } catch (const Error &e) {
        check("unknown-refused", std::string(e.what()).find("not known") != std::string::npos, e.what());
    }
    check("unknown-nothing-sent", a->received.empty() && a->relays == 0x24 && d.known() == 0 && d.isOpen(),
          std::to_string(a->received.size()));

    // a whole-word write: NI-DAQmx's form, every line known after it
    d.relayWrite(0xA5, 0xFF);
    check("word-ni-form", last(*a) == "000100140010010904020000" "000000ff" "000000a5" && a->relays == 0xA5, last(*a));
    check("word-all-known", d.known() == 0xFF && d.relays() == 0xA5);
    // every line known: a one-line write sends the whole byte, the other lines kept
    d.relayWrite(0x02, 0x02);
    check("known-whole-byte", last(*a) == "000100140010010904020000" "000000ff" "000000a7" && a->relays == 0xA7, last(*a));
    d.relayWrite(0x00, 0x01);
    check("known-one-off-keeps-others", last(*a) == "000100140010010904020000" "000000ff" "000000a6" && a->relays == 0xA6,
          last(*a));
    d.relayWrite(0x01, 0x01);
    check("di-follows", d.diRead() == 0xA7);

    // a refusal by the unit: every line becomes unknown, the unit's state is untouched
    a->refuse = true;
    try {
        d.relayWrite(0x00, 0x80);
        check("refused", false, "not refused");
    } catch (const TransportError &e) {
        check("refused", false, std::string("a transport error: ") + e.what());
    } catch (const Error &e) {
        check("refused", std::string(e.what()).find("refused") != std::string::npos, e.what());
    }
    a->refuse = false;
    check("refused-all-unknown", d.known() == 0 && d.isOpen() && a->relays == 0xA7, std::to_string(d.known()));
    a->received.clear();
    try {
        d.relayWrite(0x40, 0x40);
        check("after-refusal-one-line-refused", false, "not refused");
    } catch (const Error &) {
        check("after-refusal-one-line-refused", a->received.empty());
    }
    d.relayWrite(0xE7, 0xFF);  // the whole word again: every line known
    check("after-refusal-word", d.known() == 0xFF && a->relays == 0xE7, last(*a));

    // unplugged: a transport error; the reopen forgets every line and writes nothing
    a->present = false;
    try {
        d.diRead();
        check("unplug", false, "no error");
    } catch (const TransportError &) {
        check("unplug", true);
    }
    d.close();
    a->present = true;
    a->received.clear();
    d.open();
    check("reopen-forgets", d.known() == 0 && a->received.empty() && a->relays == 0xE7);
    try {
        d.relayWrite(0x01, 0x01);
        check("reopen-one-line-refused", false, "not refused");
    } catch (const TransportError &e) {
        check("reopen-one-line-refused", false, std::string("a transport error: ") + e.what());
    } catch (const Error &) {
        check("reopen-one-line-refused", a->received.empty() && a->relays == 0xE7);
    }
    check("reopen-di-task-start-again", d.diRead() == 0xE7 && a->received.size() == 2);

    // a unit no longer there
    Device6525 gone(bus, "NOSUCH");
    try {
        gone.open();
        check("no-such-serial", false, "opened");
    } catch (const Error &e) {
        check("no-such-serial", std::string(e.what()).find("NOSUCH") != std::string::npos && !gone.isOpen(), e.what());
    }

    // the option: every relay off at the open, NI-DAQmx's message
    b->relays = 0x0F;
    Device6525 off(bus, "FAKEB", true);
    off.open();
    check("off-at-open", b->relays == 0 && off.known() == 0xFF && b->received.size() == 1 &&
                             toHex(b->received[0]) == "000100140010010904020000" "000000ff" "00000000",
          last(*b));

    // the inputs with the loopback off
    a->loopback = false;
    a->inputs = 0x81;
    check("di-inputs", d.diRead() == 0x81);

    // the saved byte (the maintainer, 2026-12-22): written whole at the open,
    // every line known, whatever the unit held (here: power lost, all off)
    Fake6525Bus bus3;
    auto r = bus3.add("REST");
    Device6525 rd(bus3, "REST");
    rd.restoreAtOpen = 0x24;
    rd.open();
    check("restore-at-open", r->relays == 0x24 && rd.relays() == 0x24 && rd.known() == 0xFF &&
                                 r->received.size() == 1 &&
                                 toHex(r->received[0]) == "000100140010010904020000" "000000ff" "00000024",
          last(*r));
    rd.relayWrite(0x01, 0x01);  // a one-line write is taken at once: every line known
    check("one-line-after-restore", r->relays == 0x25, toHex(Bytes{r->relays}));
    // a reconnect restores again (the IOC keeps restoreAtOpen at the last byte)
    r->present = false;
    try {
        rd.diRead();
    } catch (const Error &) {
    }
    rd.close();
    r->present = true;
    r->relays = 0;
    rd.restoreAtOpen = 0x25;
    rd.open();
    check("restore-at-reconnect", r->relays == 0x25 && rd.known() == 0xFF);
    // the saved byte wins over the all-off
    Device6525 both(bus3, "REST", true);
    both.restoreAtOpen = 0x81;
    rd.close();
    both.open();
    check("restore-wins-over-off", r->relays == 0x81, toHex(Bytes{r->relays}));
    both.close();

    // a restore the unit refuses: the unit stays open, every line unknown,
    // the reason kept (a cold unit that wanted NI's start messages, say)
    Fake6525Bus bus4;
    auto rf = bus4.add("REFUSE");
    rf->refuse = true;
    Device6525 refused(bus4, "REFUSE");
    refused.restoreAtOpen = 0x24;
    try {
        refused.open();
        check("refused-restore-stays-open", refused.isOpen() && refused.known() == 0 && !refused.restoreProblem.empty(),
              refused.restoreProblem);
    } catch (const Error &e) {
        check("refused-restore-stays-open", false, e.what());
    }
    rf->refuse = false;
    refused.relayWrite(0x24, ALL);
    check("write-after-refused-restore", rf->relays == 0x24 && refused.known() == 0xFF && refused.attempted() == 0x24);

    // the file: a round trip, a missing file, a file that is not a byte
    const char *tmpdir = std::getenv("TMPDIR");
    std::string path = std::string(tmpdir && *tmpdir ? tmpdir : "/tmp") + "/niusb6525-relays-" + std::to_string(::getpid());
    std::string problem;
    std::remove(path.c_str());
    check("file-missing", loadRelays(path, problem) == -1 && !problem.empty(), problem);
    saveRelays(path, 0x24);
    check("file-round-trip", loadRelays(path, problem) == 0x24 && problem.empty(), problem);
    saveRelays(path, 0);
    check("file-zero", loadRelays(path, problem) == 0, problem);
    {
        std::ofstream f(path);
        f << "256\n";
    }
    check("file-not-a-byte", loadRelays(path, problem) == -1 && !problem.empty(), problem);
    {
        std::ofstream f(path);
        f << "0x24\n";
    }
    check("file-not-decimal", loadRelays(path, problem) == -1, problem);
    std::remove(path.c_str());
    try {
        saveRelays("/nonexistent-dir/relays", 1);
        check("file-save-refused", false);
    } catch (const Error &e) {
        check("file-save-refused", true, e.what());
    }

    std::cout << (failures ? "FAILED " : "PASSED ") << failures << "\n";
    return failures ? 1 : 0;
}
