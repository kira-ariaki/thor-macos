// SPDX-License-Identifier: BSD-2-Clause-Patent
// What ThorBattery.cpp's power source uses of libkern and IOPMPowerSource, for the host tests; defined in thor_adsp_start_host.cpp after xnu's
// IOPMPowerSource.cpp. Key names as in xnu's IOPM.h.
#ifndef THOR_ADSP_HOST_POWER_H
#define THOR_ADSP_HOST_POWER_H
#include "kernel.h"
struct OSObject {
    OSObject(); virtual ~OSObject();
    void retain() const; void release() const;
    virtual bool isEqualTo(const OSObject *o) const {return o == this;}
    mutable int refs;
};
struct OSSymbol : OSObject {static const OSSymbol *withCString(const char *); char text[40];};
struct OSString : OSObject {static OSString *withCString(const char *); bool isEqualTo(const OSObject *) const override; char text[40];};
struct OSNumber : OSObject {static OSNumber *withNumber(unsigned long long, unsigned); bool isEqualTo(const OSObject *) const override; unsigned long long value; unsigned bits;};
struct OSBoolean : OSObject {};
extern OSBoolean *const kOSBooleanTrue, *const kOSBooleanFalse;
struct OSDictionary : OSObject {OSObject *getObject(const OSSymbol *) const; bool setObject(const OSSymbol *, const OSObject *); void removeObject(const OSSymbol *); void *map;};
#define OSSafeReleaseNULL(x) do {if (x) (x)->release(); (x) = nullptr;} while (0)
struct IOPMPowerSource : IOService {
    IOPMPowerSource(); virtual ~IOPMPowerSource();
    virtual bool init(); virtual void updateStatus();
    void release();
protected:
    bool settingsChangedSinceUpdate;
    OSDictionary *properties;
    void setPSProperty(const OSSymbol *, OSObject *);
    void setExternalConnected(bool); void setExternalChargeCapable(bool); void setBatteryInstalled(bool); void setAtWarnLevel(bool); void setAtCriticalLevel(bool);
    void setCurrentCapacity(unsigned); void setMaxCapacity(unsigned); void setTimeRemaining(int);
};
#define OSDeclareDefaultStructors(c) public: c() {} private:
#define OSDefineMetaClassAndStructors(c, s)
bool host_alloc_ok(void);
#define OSTypeAlloc(c) (host_alloc_ok() ? new c : nullptr)
#define kIOPMPSIsChargingKey "IsCharging"
#define kIOPMPSDesignCapacityKey "DesignCapacity"
#define kIOPMPSAmperageKey "Amperage"
#define kIOPMPSVoltageKey "Voltage"
#define kIOPMPSCycleCountKey "CycleCount"
#define kIOPMPSErrorConditionKey "ErrorCondition"
#define kIOPMPSBatteryTemperatureKey "Temperature"
#endif
