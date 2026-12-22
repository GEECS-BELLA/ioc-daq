/* One NI USB-621x unit: finding it, loading NI's firmware into a blank one,
 * bringing up its FPGAs, reading its calibration, and the I/O. Plain C++17
 * over a Bus/Transport (libusb, the fake, or the tests' replay). Not thread
 * safe: the asyn port serializes every call. */
#pragma once

#include <array>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "NiUsbFirmware.h"
#include "NiUsbTransport.h"

namespace niusb {

class Device {
public:
    /* serial: the unit's USB serial (e.g. 016CD81D), or "" for the first.
     * fw: NI's firmware, needed only when a blank unit has to be loaded. */
    Device(Bus &bus, std::string serial, const Firmware *fw);

    /* A file every IOC on the host can open (the firmware folder): the
     * blank-unit load runs under an exclusive flock on it, so two IOCs
     * starting together never load one unit at once. "" for none. */
    std::string loadLock;
    /* Set when the last open loaded a blank unit without the lock (the
     * path could not be opened or locked): for the IOC to report. */
    std::string lockProblem;
    /* Set when the last open found its unit loaded but not answering and
     * reloaded NI's firmware into it in place: for the IOC to report. */
    std::string recovery;
    /* The 621x's aggregate AI rate, samples/s. */
    static constexpr double MAX_AI_RATE = 250e3;

    /* Find the unit and make it ready: an already loaded unit is opened
     * as it is (its outputs untouched); blank units are loaded one by one
     * until the one with the serial appears (the others stay loaded for
     * their own IOCs). A loaded unit that does not answer at the open (a
     * Timeout: seen after a warm host reboot that kept it powered), and
     * still does not after draining and retrying for deepDrainS (a killed IOC's
     * scan may still be streaming), has NI's firmware reloaded in place and
     * is brought up as a blank one would be, its outputs at their power-up
     * state: the FX2 serves the 0xA0 load request whether or not its
     * firmware has renumerated (Cypress EZ-USB FX2 TRM 2.3.11), so no replug
     * is needed. At most MAX_RELOADS failed reloads in a row; then the open
     * fails asking for a replug. */
    void open();
    void close();
    bool isOpen() const { return t_ != nullptr; }
    /* The unit was blank during the last open (it had lost power; this IOC
     * or another loaded it), or this open reloaded it in place: its outputs
     * are at their power-up state (AO 0 V, P1 low). Not seen if another IOC
     * loaded it before this one listed the bus. */
    bool freshlyLoaded() const { return fresh_; }

    const Model &model() const;
    const std::string &serial() const { return info_.serial; }
    const Bytes &eeprom() const { return eeprom_; }
    /* The self-cal pair (V per code, offset V) of a range. */
    std::pair<double, double> aiCal(double range) const;

    /* On-demand reads of one channel: n raw codes, and their mean in volts. */
    std::vector<int16_t> aiReadCodes(int chan, double range, Mode mode, int n);
    double aiRead(int chan, double range, Mode mode, int n = 1);
    /* A finite hardware-timed scan, n samples per channel at rate Hz (the
     * clock is TIMEBASE / round(TIMEBASE / rate)); the codes interleaved. */
    std::vector<int16_t> aiTimedCodes(const std::vector<int> &chans, double rate, uint32_t n, double range, Mode mode);
    double aiTimedRate(double rate) const;
    double scale(int16_t code, double range) const;

    /* Static AO, calibrated; returns the code written. */
    int16_t aoWrite(int chan, double volts);
    /* The PFI word: P0 (inputs) in bits 0-3, P1 (outputs, read back) in 4-7. */
    uint32_t pfiRead();
    void doWrite(uint8_t value);

    /* For the tests: adopt an open transport and a known EEPROM, no I/O. */
    void adopt(std::unique_ptr<Transport> t, const UnitInfo &u, const Bytes &eeprom);

    /* Low level, for the tests: one message, its reply (empty for kind 0). */
    Bytes send(const Bytes &m);
    Bytes check(const Bytes &m);

    double replyTimeout = 10.0;   // s
    /* How long a loaded unit that times out at the open is drained and
     * retried before a reload: a killed IOC's scan holds it at most 30 s. */
    double deepDrainS = 35.0;
    static constexpr int MAX_RELOADS = 2;

private:
    void attach(const UnitInfo &u, bool fresh, double drainS = 0);
    bool waitAt(const UnitInfo &was, bool newAddress, double seconds, UnitInfo &out);
    void loadFx2(const UnitInfo &u);
    UnitInfo waitLoaded(const UnitInfo &was);
    void reloadInPlace(const UnitInfo &u, const std::string &why);
    void fx2Write(Transport &t, uint8_t req, uint16_t base, const Bytes &data);
    void fpga(uint8_t target, const Bytes &image);
    void bringup();
    void readEeprom();
    void setEeprom(const Bytes &eeprom);
    void teardown(bool timed);
    const Model &requireModel() const;

    Bus &bus_;
    std::string want_;
    const Firmware *fw_;
    std::unique_ptr<Transport> t_;
    UnitInfo info_;
    const Model *model_ = nullptr;
    Bytes eeprom_;
    std::array<std::pair<double, double>, 7> cal_{};
    std::vector<std::pair<double, double>> aoCal_;
    bool fresh_ = false;
    // A reload in place begun and not finished (its open failed part way):
    // the next open of that place is fresh and says so.
    bool reloadOpen_ = false;
    UnitInfo reloading_;
    int reloadFailures_ = 0;
    int refusedAddress_ = -1;   // the enumeration refused after MAX_RELOADS: refused at once until it changes
    void openUnlocked();
};

} // namespace niusb
