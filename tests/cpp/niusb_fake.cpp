/* The driver against the fake (decision 13): two units on one bus, one
 * blank (loaded with filler firmware) and one already loaded; then the
 * loopbacks. Prints one "check <name> <ok|FAIL> <detail>" line per check. */
#include <cmath>
#include <iostream>

#include "NiUsb621x.h"
#include "NiUsbFake.h"

using namespace niusb;

static int failures = 0;

static void check(const std::string &name, bool ok, const std::string &detail = "")
{
    std::cout << "check " << name << " " << (ok ? "ok" : "FAIL") << " " << detail << "\n";
    failures += !ok;
}

int main()
{
    FakeBus bus;
    auto blank = bus.add(0x7270, "FAKE6211", false);
    auto ready = bus.add(0x726F, "FAKE6210", true);
    Firmware fw;
    fw.loader.assign(1284, 1);
    fw.main16k.assign(16384, 2);
    fw.bank0.assign(10438, 3);
    fw.bank1.assign(3601, 4);
    fw.fpga0.assign(78422, 5);
    fw.fpga1.assign(283776, 6);

    Device d6211(bus, "FAKE6211", &fw);
    d6211.open();
    check("blank-loaded", blank->loaded && blank->renumerations == 1 && blank->fpga0 && blank->fpga1);
    check("model", std::string(d6211.model().name) == "USB-6211", d6211.model().name);

    Device d6210(bus, "FAKE6210", nullptr);
    d6210.open();
    check("loaded-unit-no-firmware-needed", std::string(d6210.model().name) == "USB-6210");
    check("6210-ai3", std::fabs(d6210.aiRead(3, 10.0, Mode::RSE, 4) - 0.3) < 1e-3);

    Device none(bus, "NOSUCH", nullptr);
    try {
        none.open();
        check("missing-serial-refused", false);
    } catch (const Error &e) {
        check("missing-serial-refused", true, e.what());
    }

    for (double v : {2.5, -7.5, 0.0}) {
        d6211.aoWrite(1, v);
        double got = d6211.aiRead(2, 10.0, Mode::RSE, 3);
        check("ao1-ai2 " + std::to_string(v), std::fabs(got - v) < 2e-3, std::to_string(got));
    }
    d6211.aoWrite(0, 1.0);
    check("ao0-ai1-1V-range", std::fabs(d6211.aiRead(1, 1.0, Mode::RSE, 2) - 1.0) < 1e-3);
    for (int v = 0; v < 16; v++) {
        d6211.doWrite(uint8_t(v));
        uint32_t w = d6211.pfiRead();
        if (((w >> 4) & 0xF) != uint32_t(v) || (w & 1) != uint32_t(v & 1)) {
            check("do-readback " + std::to_string(v), false, std::to_string(w));
        }
    }
    check("do-readback-all", true);
    d6211.aoWrite(1, 3.0);
    std::vector<int16_t> c = d6211.aiTimedCodes({0, 2}, 10000, 500, 10.0, Mode::RSE);
    double a0 = 0, a2 = 0;
    for (size_t i = 0; i < c.size(); i += 2) {
        a0 += d6211.scale(c[i], 10.0);
        a2 += d6211.scale(c[i + 1], 10.0);
    }
    check("timed-count", c.size() == 1000, std::to_string(c.size()));
    check("timed-ai2", std::fabs(a2 / 500 - 3.0) < 2e-3, std::to_string(a2 / 500));
    check("timed-ai0", std::fabs(a0 / 500) < 2e-3, std::to_string(a0 / 500));
    try {
        d6210.aoWrite(0, 1.0);
        check("6210-no-ao", false);
    } catch (const Error &) {
        check("6210-no-ao", true);
    }
    try {
        d6211.aiRead(0, 2.0, Mode::RSE);
        check("bad-range-refused", false);
    } catch (const Error &) {
        check("bad-range-refused", true);
    }
    try {
        d6211.aiRead(9, 10.0, Mode::DIFF);
        check("diff-channel-refused", false);
    } catch (const Error &) {
        check("diff-channel-refused", true);
    }
    check("fresh-after-blank-load", d6211.freshlyLoaded());
    d6211.open();
    check("not-fresh-on-reopen", !d6211.freshlyLoaded());
    try {
        d6211.aiTimedCodes({0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15}, 100000, 10, 10.0, Mode::RSE);
        check("aggregate-rate-refused", false);
    } catch (const Error &e) {
        check("aggregate-rate-refused", true, e.what());
    }

    // A unit with its firmware loaded but not its FPGAs (a load stopped half
    // way): without NI's firmware the open fails and nothing stays open;
    // with it, the open brings the FPGAs up.
    FakeBus bus2;
    auto half = bus2.add(0x7270, "HALF", true);
    half->fpga0 = half->fpga1 = false;
    Device noFw(bus2, "HALF", nullptr);
    try {
        noFw.open();
        check("half-loaded-no-firmware-refused", false);
    } catch (const Error &e) {
        check("half-loaded-no-firmware-refused", true, e.what());
    }
    check("failed-open-leaves-nothing-open", !noFw.isOpen());
    try {
        noFw.aiRead(3, 10.0, Mode::RSE);
        check("no-reading-after-failed-open", false);
    } catch (const Error &) {
        check("no-reading-after-failed-open", true);
    }
    Device withFw(bus2, "HALF", &fw);
    withFw.loadLock = "/dev/null";
    withFw.open();
    check("half-loaded-brought-up", half->fpga0 && half->fpga1 &&
                                        std::fabs(withFw.aiRead(3, 10.0, Mode::RSE) - 0.3) < 1e-3);

    // A blank unit loaded under the lock.
    FakeBus bus3;
    auto b3 = bus3.add(0x726F, "LOCKED", false);
    Device locked(bus3, "LOCKED", &fw);
    locked.loadLock = "/dev/null";
    locked.open();
    check("blank-load-under-lock", b3->loaded && locked.freshlyLoaded());

    // Another IOC loads the unit while this one waits: still fresh.
    FakeBus bus4;
    auto b4 = bus4.add(0x7270, "RACE", false);
    struct RacingBus : public Bus {
        FakeBus &inner;
        Firmware &fw;
        int lists = 0;
        RacingBus(FakeBus &b, Firmware &f) : inner(b), fw(f) {}
        std::vector<UnitInfo> list() override
        {
            if (++lists == 2) {  // after the first listing: the other IOC loads it
                Device other(inner, "", &fw);
                other.open();
            }
            return inner.list();
        }
        std::unique_ptr<Transport> open(const UnitInfo &u) override { return inner.open(u); }
        void sleep(double) override {}
    } racing(bus4, fw);
    Device late(racing, "RACE", &fw);
    late.open();
    check("fresh-when-another-ioc-loaded-it", late.freshlyLoaded() && b4->renumerations == 1);
    Device badLock(bus3, "LOCKED", &fw);
    badLock.loadLock = "/nonexistent/fw";
    badLock.open();
    check("lock-problem-reported-only-when-loading", badLock.lockProblem.empty());

    // A reply left by a killed process waits on ep81: drained at open.
    FakeBus bus5;
    auto b5 = bus5.add(0x7270, "STALE", true);
    b5->replies.push_back(fromHex("0001000c0008010000000002"));
    b5->data = {0x12, 0x34};
    Device stale(bus5, "STALE", nullptr);
    stale.open();
    check("stale-reply-drained", std::fabs(stale.aiRead(3, 10.0, Mode::RSE) - 0.3) < 1e-3 &&
                                     std::string(stale.model().name) == "USB-6211");

    // A healthy loaded unit is opened as it is: no FX2 request, its outputs kept.
    FakeBus bus6;
    auto b6 = bus6.add(0x7270, "HEALTHY", true);
    b6->ao[1] = 1234;
    b6->doValue = 0x5;
    Device healthy(bus6, "HEALTHY", &fw);
    healthy.loadLock = "/dev/null";
    healthy.open();
    check("healthy-loaded-opened-as-is", b6->fx2Writes.empty() && b6->renumerations == 0 && b6->ao[1] == 1234 &&
                                             b6->doValue == 0x5 && !healthy.freshlyLoaded() &&
                                             healthy.recovery.empty());

    // A loaded unit that does not answer (a warm host reboot kept it powered,
    // 2026-12-22): reloaded in place, brought up, fresh, and reported.
    FakeBus bus7;
    auto b7 = bus7.add(0x7270, "WEDGED", true);
    b7->wedged = true;
    Device wedged(bus7, "WEDGED", &fw);
    wedged.loadLock = "/dev/null";
    wedged.replyTimeout = 0.01;
    wedged.deepDrainS = 0.05;
    wedged.open();
    check("wedged-reloaded-in-place", b7->renumerations == 1 && !b7->wedged && b7->fpga0 && b7->fpga1 &&
                                          wedged.freshlyLoaded() && !wedged.recovery.empty(),
          wedged.recovery);
    check("wedged-serves-after-reload", std::fabs(wedged.aiRead(3, 10.0, Mode::RSE) - 0.3) < 1e-3);
    wedged.open();
    check("reloaded-unit-reopened-as-is", b7->renumerations == 1 && !wedged.freshlyLoaded() &&
                                              wedged.recovery.empty());

    // Without NI's firmware a wedged unit cannot be reloaded: the open fails,
    // naming the replug, and nothing stays open.
    FakeBus bus8;
    auto b8 = bus8.add(0x7270, "WEDGED2", true);
    b8->wedged = true;
    Device wedgedNoFw(bus8, "WEDGED2", nullptr);
    wedgedNoFw.replyTimeout = 0.01;
    wedgedNoFw.deepDrainS = 0.05;
    try {
        wedgedNoFw.open();
        check("wedged-no-firmware-refused", false);
    } catch (const Error &e) {
        check("wedged-no-firmware-refused",
              std::string(e.what()).find("replug") != std::string::npos && !wedgedNoFw.isOpen() &&
                  b8->renumerations == 0,
              e.what());
    }

    // The reloaded image keeps the old enumeration (RENUM survives a CPU
    // reset, TRM 7.4): no new address comes, a port reset configures it.
    FakeBus bus9;
    auto b9 = bus9.add(0x7270, "NORENUM", true);
    b9->wedged = true;
    b9->reloadRenumerates = false;
    Device noRenum(bus9, "NORENUM", &fw);
    noRenum.loadLock = "/dev/null";
    noRenum.replyTimeout = 0.01;
    noRenum.deepDrainS = 0.05;
    noRenum.open();
    check("no-renumeration-port-reset", b9->resets == 1 && b9->fpga0 && b9->fpga1 && noRenum.freshlyLoaded() &&
                                            std::fabs(noRenum.aiRead(3, 10.0, Mode::RSE) - 0.3) < 1e-3);

    // The old enumeration stays listed after the new image renumerates: it is
    // not taken for the new one (it cannot be opened).
    FakeBus bus10;
    auto b10 = bus10.add(0x7270, "STALELIST", true);
    b10->wedged = true;
    b10->staleLists = 3;
    Device staleList(bus10, "STALELIST", &fw);
    staleList.loadLock = "/dev/null";
    staleList.replyTimeout = 0.01;
    staleList.deepDrainS = 0.05;
    try {
        staleList.open();
        check("old-enumeration-skipped", b10->renumerations == 1 && b10->resets == 0 && staleList.freshlyLoaded());
    } catch (const Error &e) {
        check("old-enumeration-skipped", false, e.what());
    }

    // Busy, not wedged: a killed IOC's scan still streaming (commands lost
    // while samples wait). The drain clears it; no reload, outputs kept.
    FakeBus bus11;
    auto b11 = bus11.add(0x7270, "BUSY", true);
    b11->repliesWaitForData = true;
    b11->data.assign(300000, 0x11);
    b11->ao[1] = 4321;
    Device busy(bus11, "BUSY", &fw);
    busy.loadLock = "/dev/null";
    busy.replyTimeout = 0.01;
    busy.open();
    check("busy-unit-drained-not-reloaded", b11->renumerations == 0 && b11->fx2Writes.empty() && b11->ao[1] == 4321 &&
                                                !busy.freshlyLoaded() && busy.recovery.empty());

    // A reload that fails part way (here: no port reset on this bus, so the
    // unreconfigured image never answers): counted, and after MAX_RELOADS
    // the open refuses, naming the replug, with nothing sent.
    struct NoResetBus : public Bus {
        FakeBus &inner;
        explicit NoResetBus(FakeBus &b) : inner(b) {}
        std::vector<UnitInfo> list() override { return inner.list(); }
        std::unique_ptr<Transport> open(const UnitInfo &u) override { return inner.open(u); }
        void sleep(double) override {}
    };
    FakeBus bus12;
    auto b12 = bus12.add(0x7270, "DEAD", true);
    b12->wedged = true;
    b12->reloadRenumerates = false;
    NoResetBus noReset(bus12);
    Device dead(noReset, "DEAD", &fw);
    dead.loadLock = "/dev/null";
    dead.replyTimeout = 0.01;
    dead.deepDrainS = 0.05;
    int failedOpens = 0;
    for (int i = 0; i < Device::MAX_RELOADS; i++) {
        try {
            dead.open();
        } catch (const Error &) {
            failedOpens++;
        }
    }
    size_t writes = b12->fx2Writes.size();
    try {
        dead.open();
        check("reloads-limited", false);
    } catch (const Error &e) {
        check("reloads-limited", failedOpens == Device::MAX_RELOADS && b12->fx2Writes.size() == writes &&
                                     std::string(e.what()).find("replug") != std::string::npos,
              e.what());
    }
    // Refused again at once while the enumeration is the same: no attach, no
    // FX2 request (the port thread is not held for the drain).
    bool refusedFast = false;
    int opensBefore = bus12.opens;
    try {
        dead.open();
    } catch (const Error &e) {
        refusedFast = std::string(e.what()).find("still does not answer") != std::string::npos;
    }
    check("refused-at-once-until-replug", refusedFast && b12->fx2Writes.size() == writes && bus12.opens == opensBefore);

    // One reload that fails part way, then the host configures the unit (here
    // by hand): the next open finishes the reload begun earlier, fresh and
    // reported; a healthy reopen after it is not fresh.
    FakeBus bus15;
    auto b15 = bus15.add(0x7270, "HALFWAY", true);
    b15->wedged = true;
    b15->reloadRenumerates = false;
    NoResetBus noReset15(bus15);
    Device halfway(noReset15, "HALFWAY", &fw);
    halfway.loadLock = "/dev/null";
    halfway.replyTimeout = 0.01;
    halfway.deepDrainS = 0.05;
    try {
        halfway.open();
    } catch (const Error &) {
    }
    bus15.reset(noReset15.list()[0]);
    halfway.open();
    check("unfinished-reload-reported", halfway.freshlyLoaded() && !halfway.recovery.empty() && b15->fpga0 && b15->fpga1,
          halfway.recovery);
    halfway.open();
    check("healthy-reopen-after-finished-reload-not-fresh", !halfway.freshlyLoaded() && halfway.recovery.empty());

    // Failed reloads, then a replug (blank) loaded by the blank path: a later
    // healthy reconnect is not fresh either.
    FakeBus bus13;
    auto b13 = bus13.add(0x7270, "REPLUGGED", true);
    b13->wedged = true;
    b13->reloadRenumerates = false;
    NoResetBus noReset13(bus13);
    Device replugged(noReset13, "REPLUGGED", &fw);
    replugged.loadLock = "/dev/null";
    replugged.replyTimeout = 0.01;
    replugged.deepDrainS = 0.05;
    try {
        replugged.open();
    } catch (const Error &) {
    }
    b13->loaded = false;  // the replug: blank again, firmware and state gone
    b13->halted = b13->wedged = b13->needsReset = false;
    b13->reloadRenumerates = true;
    replugged.open();
    bool blankFresh = replugged.freshlyLoaded();
    replugged.open();
    check("reconnect-after-replug-not-fresh", blankFresh && !replugged.freshlyLoaded() && replugged.recovery.empty());

    // A slow scan between points: commands lost for a while with no samples
    // to drain. Retried until deepDrainS, never reloaded.
    FakeBus bus14;
    auto b14 = bus14.add(0x7270, "SLOWSCAN", true);
    b14->lostCommands = 4;
    b14->ao[1] = 777;
    Device slow(bus14, "SLOWSCAN", &fw);
    slow.loadLock = "/dev/null";
    slow.replyTimeout = 0.01;
    slow.deepDrainS = 5.0;
    slow.open();
    check("slow-scan-retried-not-reloaded", b14->renumerations == 0 && b14->fx2Writes.empty() && b14->ao[1] == 777 &&
                                                !slow.freshlyLoaded());

    std::cout << (failures ? "FAILED" : "PASSED") << "\n";
    return failures ? 1 : 0;
}
