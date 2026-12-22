/* drvNiUsb6525: one NI USB-6525 as an asyn port (ASYN_CANBLOCK: the port's
 * thread makes every USB call, one at a time). The reconnect is the 6008's
 * (drvNiUsb6008.cpp), kept apart as that file keeps itself apart from the
 * 621x's; a fix to one belongs in the others. Parameters:
 *
 *   DI           uint32Digital, addr 0   the eight inputs (port 1), read from
 *                                        the unit at each record read
 *   DI_RAW       uint32Digital, addr 0   the DI reply's whole data word, for
 *                                        the bench (README "NI USB-6525")
 *   DO           uint32Digital, addr 0   the relays (port 0), with readback to
 *                                        the setpoint records once all eight
 *                                        are known (the restore too): every write
 *                                        sends the whole byte (the unit
 *                                        ignores the mask); a write of some
 *                                        lines is refused until all eight are
 *                                        known (BoWord, the restore, or
 *                                        relaysOffAtOpen)
 *   DO_RBV       uint32Digital, addr n   the relays as last written since the
 *                                        open (the restore included); UDF
 *                                        INVALID at addr n while line n is
 *                                        unknown (not written since the open),
 *                                        by the parameter's alarm, so no read
 *                                        error is logged
 *   DO_WORD_RBV  uint32Digital, addr 0   the same byte; UDF INVALID until all
 *                                        eight lines are known
 *   DO_KNOWN     uint32Digital, addr 0   bit n: line n known (Bo<n>_Known), so a
 *                                        client that ignores severity cannot
 *                                        take an unknown relay for Off
 *   MODEL, SERIAL, STATUS, FIRMWARE, CONNECTED as the 621x and the 6008
 *
 * relaysFile (the instance's: a file on its /autosave volume) keeps the relay
 * byte last written: saved at once after each write the unit took, and
 * written back, whole, at each open (the IOC's start and every reconnect), so
 * every relay is known and where it was last put whether or not the unit lost
 * power (the maintainer, 2026-12-22). With no file yet (a first start) or
 * none configured, the open writes nothing unless relaysOffAtOpen (NI-DAQmx's
 * all-off when it starts the unit), and the relays read unknown until a
 * BoWord write. A transport error closes the unit and forgets the relays; the
 * next request reopens it, at most once per RETRY_S. */
#include <memory>
#include <string>

#include <alarm.h>
#include <asynPortDriver.h>
#include <epicsExport.h>
#include <epicsStdio.h>
#include <epicsTime.h>
#include <errlog.h>
#include <iocsh.h>

#include "NiUsb6525.h"
#include "NiUsb6525Fake.h"
#include "NiUsbLibusb.h"

using namespace niusb;
using namespace niusb::n6525;

static const double RETRY_S = 5.0;

class drvNiUsb6525 : public asynPortDriver {
public:
    drvNiUsb6525(const char *port, const char *serial, int simulate, int relaysOffAtOpen, const char *relaysFile);

    asynStatus readUInt32Digital(asynUser *u, epicsUInt32 *value, epicsUInt32 mask) override;
    asynStatus writeUInt32Digital(asynUser *u, epicsUInt32 value, epicsUInt32 mask) override;

private:
    bool ready(asynUser *u);
    void failed(asynUser *u, const std::exception &e);
    void publishRelays();
    void setKnown(int list, int param, bool known);

    int pModel, pSerial, pStatus, pFirmware, pConnected;
    int pDi, pDiRaw, pDo, pDoRbv, pDoWordRbv, pDoKnown;

    std::unique_ptr<Bus> bus_;
    std::unique_ptr<Device6525> dev_;
    epicsTimeStamp lastTry_;
    bool tried_ = false;
    std::string relaysFile_;
};

drvNiUsb6525::drvNiUsb6525(const char *port, const char *serial, int simulate, int relaysOffAtOpen,
                           const char *relaysFile)
    : asynPortDriver(port, N_RELAYS, asynInt32Mask | asynUInt32DigitalMask | asynOctetMask | asynDrvUserMask,
                     asynInt32Mask | asynUInt32DigitalMask | asynOctetMask, ASYN_CANBLOCK | ASYN_MULTIDEVICE, 1, 0,
                     0),
      relaysFile_(relaysFile ? relaysFile : "")
{
    createParam("MODEL", asynParamOctet, &pModel);
    createParam("SERIAL", asynParamOctet, &pSerial);
    createParam("STATUS", asynParamOctet, &pStatus);
    createParam("FIRMWARE", asynParamOctet, &pFirmware);
    createParam("CONNECTED", asynParamInt32, &pConnected);
    createParam("DI", asynParamUInt32Digital, &pDi);
    createParam("DI_RAW", asynParamUInt32Digital, &pDiRaw);
    createParam("DO", asynParamUInt32Digital, &pDo);
    createParam("DO_RBV", asynParamUInt32Digital, &pDoRbv);
    createParam("DO_WORD_RBV", asynParamUInt32Digital, &pDoWordRbv);
    createParam("DO_KNOWN", asynParamUInt32Digital, &pDoKnown);

    setIntegerParam(pConnected, 0);
    setStringParam(pModel, "");
    setStringParam(pSerial, serial ? serial : "");
    setStringParam(pStatus, "");

    if (simulate) {
        auto fake = std::make_unique<Fake6525Bus>();
        fake->add(serial && *serial ? serial : "SIM");
        bus_ = std::move(fake);
        setStringParam(pFirmware, "simulated; the 6525 needs no firmware");
    } else {
        bus_ = std::make_unique<LibusbBus>([](uint16_t pid) { return pid == PID; });
        setStringParam(pFirmware, "none needed (USB-6525)");
    }
    dev_ = std::make_unique<Device6525>(*bus_, serial ? serial : "", relaysOffAtOpen != 0);
    if (!relaysFile_.empty()) {
        std::string problem;
        dev_->restoreAtOpen = loadRelays(relaysFile_, problem);
        if (dev_->restoreAtOpen >= 0)
            errlogPrintf("%s: the relays are restored to %d (0x%02X), the byte last written (%s), at each open\n",
                         portName, dev_->restoreAtOpen, dev_->restoreAtOpen, relaysFile_.c_str());
        else
            errlogPrintf("%s: %s: %s\n", portName, problem.c_str(),
                         relaysOffAtOpen ? "every relay is written off at each open (relays_off_at_open)"
                                         : "the relays stay unknown until a BoWord or AllOff write");
    }
    publishRelays();
    ready(pasynUserSelf);
    callParamCallbacks();
}

/* A readback's alarm: none when known, UDF INVALID when not. The asyn
 * status stays success, so an unknown line is not logged as a read error. */
void drvNiUsb6525::setKnown(int list, int param, bool known)
{
    setParamAlarmStatus(list, param, known ? NO_ALARM : UDF_ALARM);
    setParamAlarmSeverity(list, param, known ? NO_ALARM : INVALID_ALARM);
}

/* The relays as known: each line's readback valid only once written since
 * the open (or written off at the open, with relaysOffAtOpen). */
void drvNiUsb6525::publishRelays()
{
    uint8_t v = dev_->relays(), k = dev_->known();
    for (int line = 0; line < N_RELAYS; line++) {
        setUIntDigitalParam(line, pDoRbv, v, ALL, ALL);
        setKnown(line, pDoRbv, k >> line & 1);
        callParamCallbacks(line);
    }
    setUIntDigitalParam(0, pDoWordRbv, v, ALL, ALL);  // (list, index, ...): the 4-argument overload is ambiguous
    setKnown(0, pDoWordRbv, k == ALL);
    setUIntDigitalParam(0, pDoKnown, k, ALL, ALL);
    // The setpoint records (Bo1-8, BoWord: asyn:READBACK) follow the relays
    // whenever all eight are known, the restore at the open included, so a
    // page never shows Off for a relay that is on. While unknown they keep
    // their last value: the readbacks carry the alarm. The interrupt mask is
    // ALL on purpose: every setpoint record is reprocessed even when the byte
    // is unchanged, which corrects one that differs from it (after a refused
    // one-line write).
    if (k == ALL)
        setUIntDigitalParam(0, pDo, v, ALL, ALL);
    callParamCallbacks(0);
}

bool drvNiUsb6525::ready(asynUser *u)
{
    if (dev_->isOpen())
        return true;
    epicsTimeStamp now;
    epicsTimeGetCurrent(&now);
    if (tried_ && epicsTimeDiffInSeconds(&now, &lastTry_) < RETRY_S) {
        epicsSnprintf(u->errorMessage, u->errorMessageSize, "%s: unit closed; next open attempt within %.0f s",
                      portName, RETRY_S);
        return false;
    }
    tried_ = true;
    lastTry_ = now;
    try {
        dev_->open();
        setStringParam(pModel, MODEL);
        setStringParam(pSerial, dev_->serial());
        setIntegerParam(pConnected, 1);
        setStringParam(pStatus, dev_->restoreProblem);
        if (!dev_->restoreProblem.empty())
            errlogPrintf("%s: %s; the relays are unknown until a BoWord or AllOff write\n", portName,
                         dev_->restoreProblem.c_str());
        publishRelays();
        callParamCallbacks();
        return true;
    } catch (const std::exception &e) {
        dev_->close();
        failed(u, e);
        return false;
    }
}

void drvNiUsb6525::failed(asynUser *u, const std::exception &e)
{
    if (dynamic_cast<const TransportError *>(&e) || !dev_->isOpen()) {
        dev_->close();
        setIntegerParam(pConnected, 0);
    }
    publishRelays();
    setStringParam(pStatus, e.what());
    asynPrint(u, ASYN_TRACE_ERROR, "%s: %s\n", portName, e.what());
    callParamCallbacks();
    epicsSnprintf(u->errorMessage, u->errorMessageSize, "%s", e.what());
}

asynStatus drvNiUsb6525::readUInt32Digital(asynUser *u, epicsUInt32 *value, epicsUInt32 mask)
{
    if (u->reason != pDi)
        return asynPortDriver::readUInt32Digital(u, value, mask);  // the readbacks: no USB traffic
    if (!ready(u))
        return asynError;
    try {
        uint8_t di = dev_->diRead();
        setUIntDigitalParam(pDi, di, ALL);
        setUIntDigitalParam(0, pDiRaw, dev_->diRaw(), 0xFFFFFFFF, 0xFFFFFFFF);  // a callback even when unchanged
        setStringParam(pStatus, "");
        callParamCallbacks();
        *value = di & mask;
        return asynSuccess;
    } catch (const std::exception &e) {
        failed(u, e);
        return asynError;
    }
}

asynStatus drvNiUsb6525::writeUInt32Digital(asynUser *u, epicsUInt32 value, epicsUInt32 mask)
{
    if (u->reason != pDo)
        return asynPortDriver::writeUInt32Digital(u, value, mask);
    if (!ready(u))
        return asynError;
    try {
        uint8_t now = dev_->relayWrite(uint8_t(value & mask & ALL), uint8_t(mask & ALL));
        setStringParam(pStatus, "");
        if (!relaysFile_.empty()) {
            dev_->restoreAtOpen = now;  // a reconnect restores this byte even if the file cannot be written
            try {
                saveRelays(relaysFile_, now);
            } catch (const std::exception &e) {
                // the unit took the write: report the save, refuse nothing
                setStringParam(pStatus, std::string("relays written; ") + e.what());
                errlogPrintf("%s: %s\n", portName, e.what());
            }
        }
        publishRelays();
        callParamCallbacks();
        return asynSuccess;
    } catch (const std::exception &e) {
        // A USB error may come after the unit took the byte: the reconnect
        // restores the latest intent, the byte just sent, not the one before.
        if (!relaysFile_.empty() && dynamic_cast<const TransportError *>(&e) && dev_->attempted() >= 0) {
            dev_->restoreAtOpen = dev_->attempted();
            try {
                saveRelays(relaysFile_, uint8_t(dev_->attempted()));
            } catch (const std::exception &se) {
                errlogPrintf("%s: %s\n", portName, se.what());
            }
        }
        failed(u, e);
        return asynError;
    }
}

/* niUsb6525Config(port, serial, simulate, relaysOffAtOpen, relaysFile)
 * serial: the unit's USB serial, "" for the first 6525; simulate: 1 for the
 * fake; relaysOffAtOpen: 1 writes every relay off after each open when there
 * is no saved byte; relaysFile: the file that keeps the byte last written and
 * restores it at each open, "" for none. */
extern "C" int niUsb6525Config(const char *port, const char *serial, int simulate, int relaysOffAtOpen,
                               const char *relaysFile)
{
    try {
        new drvNiUsb6525(port, serial, simulate, relaysOffAtOpen, relaysFile);
    } catch (const std::exception &e) {
        errlogPrintf("niUsb6525Config %s: %s\n", port, e.what());
        return -1;
    }
    return 0;
}

static const iocshArg arg0 = {"port", iocshArgString};
static const iocshArg arg1 = {"serial", iocshArgString};
static const iocshArg arg2 = {"simulate", iocshArgInt};
static const iocshArg arg3 = {"relaysOffAtOpen", iocshArgInt};
static const iocshArg arg4 = {"relaysFile", iocshArgString};
static const iocshArg *const args[] = {&arg0, &arg1, &arg2, &arg3, &arg4};
static const iocshFuncDef configDef = {"niUsb6525Config", 5, args};

static void configCall(const iocshArgBuf *a)
{
    niUsb6525Config(a[0].sval, a[1].sval, a[2].ival, a[3].ival, a[4].sval);
}

static void niUsb6525Register()
{
    iocshRegister(&configDef, configCall);
}

extern "C" {
epicsExportRegistrar(niUsb6525Register);
}
