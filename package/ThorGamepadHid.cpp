// SPDX-License-Identifier: BSD-2-Clause-Patent
// AYN Thor game pad as its own IOHIDDevice (thor-pad=3; ThorPad.cpp creates it and hands it each changed report). Compiled with the
// command NativeHidInput is compiled with, as KeyboardCover.cpp is (build-gop-legacy-display-27.py), so its IOHIDDevice virtuals bind to
// the original entries. Separate from NativeHidInput so the keyboard/consumer/digitizer device is untouched.
// One input report (ThorPad.h thor_pad_hid_descriptor / thor_pad_hid_report): a GD Game Pad application collection with buttons 1-16
// (7/8 as 8-bit triggers), the four DPad usages, X/Y/Z/Rz and Consumer AC Home. IOHIDEventDriver treats such a device as an extended
// game controller (buttons 1-8 + DPad + X/Y/Z/Rz) and dispatches only when AC Home is declared and buttons 1-8 and the DPad are all
// present (IOHIDEventDriver.cpp :1019-1021, :2143-2146, :3280). IOGameControllerFamily's dynamic probe matches any IOHIDDevice whose
// DeviceUsagePairs hold GD 5 (Game Pad). Vendor/product are rsinput's DT values (gamepad-vid 0x2020, gamepad-pid 0x3001).
#include <IOKit/hid/IOHIDDevice.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOCommandGate.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#define THOR_PAD_HID_DESCRIPTOR 1
#include "ThorPad.h"
// T56: the same class is the bottom touch screen's digitizer (thor-btm=4; ThorBtm.cpp creates it with thor_touch_hid_allocate): one more
// IOHIDDevice of the class already registered and bound, no new class or vtable. Descriptor and report: ThorBtm.h (5 fingers of
// UniXNU/ShengHidInput 1140614 NativeHidInput.cpp:52-65); properties: NativeHidInput.cpp:427-468 with the second display's UUID.
#define THOR_BTM_HID_DESCRIPTOR 1
#include "ThorBtm.h"
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSIterator.h>
#include <libkern/c++/OSSerialize.h>
#include <IOKit/IOUserClient.h>

extern "C" int thor_pad_output(const uint8_t *bytes, uint32_t length);   // ThorPad.cpp: rumble (trum=1), 1 when taken

class ThorGamepadHid : public IOHIDDevice {
    OSDeclareDefaultStructors(ThorGamepadHid)
    IOWorkLoop *inputLoop = nullptr;
    IOCommandGate *gate = nullptr;
    bool touch = false;                  // T56: the bottom touch screen (set before start, never changed)
    bool xbox = false;                   // thor-pad=4: an Xbox 360 wired controller (set before start, never changed)
    OSString *touchUuid = nullptr;       // the second display's IOMFBUUID (displayUUID, kUSBContainerID)

    static IOReturn submitAction(OSObject *owner, void *bytes, void *length, void *, void *) {
        ThorGamepadHid *self = OSDynamicCast(ThorGamepadHid, owner);
        if (!self) return kIOReturnBadArgument;
        IOBufferMemoryDescriptor *report = IOBufferMemoryDescriptor::withBytes(bytes, reinterpret_cast<uintptr_t>(length), kIODirectionNone);
        const IOReturn result = report ? self->handleReport(report, kIOHIDReportTypeInput, 0) : kIOReturnNoMemory;
        OSSafeReleaseNULL(report);
        return result;
    }

public:
    void setTouch(OSString *uuid) {touch = true; if (uuid) {uuid->retain(); touchUuid = uuid;}}
    void setXbox() {xbox = true;}
    IOReturn submit(const uint8_t *bytes, uint32_t length) {
        if (xbox) {
            if (!gate || !bytes || length != THOR_PAD_XBOX_LEN || bytes[0] || bytes[1] != THOR_PAD_XBOX_LEN) return kIOReturnBadArgument;
            uint8_t copy[THOR_PAD_XBOX_LEN];
            memcpy(copy, bytes, length);
            return gate->runAction(&ThorGamepadHid::submitAction, copy, reinterpret_cast<void *>(uintptr_t(length)));
        }
        if (touch) {
            if (!gate || !bytes || length != THOR_BTM_HID_LEN || bytes[0] != THOR_BTM_HID_ID) return kIOReturnBadArgument;
            uint8_t copy[THOR_BTM_HID_LEN];
            memcpy(copy, bytes, length);
            return gate->runAction(&ThorGamepadHid::submitAction, copy, reinterpret_cast<void *>(uintptr_t(length)));
        }
        if (!gate || !bytes || length != THOR_PAD_HID_LEN || bytes[0] != THOR_PAD_HID_ID) return kIOReturnBadArgument;
        uint8_t copy[THOR_PAD_HID_LEN];
        memcpy(copy, bytes, length);
        return gate->runAction(&ThorGamepadHid::submitAction, copy, reinterpret_cast<void *>(uintptr_t(length)));
    }
    IOWorkLoop *getWorkLoop() const override {return inputLoop;}
    OSString *newTransportString() const override {return OSString::withCString(touch ? "I2C" : xbox ? "USB" : "Virtual");}
    OSString *newProductString() const override {return OSString::withCString(touch ? "AYN Thor Bottom Touch Screen" : xbox ? "Controller" : "AYN Thor Gamepad");}
    OSNumber *newVendorIDNumber() const override {return OSNumber::withNumber(xbox ? THOR_PAD_XBOX_VID : 0x2020, 32);}
    OSNumber *newProductIDNumber() const override {return OSNumber::withNumber(touch ? 0x3002 : xbox ? THOR_PAD_XBOX_PID : 0x3001, 32);}
    IOReturn newReportDescriptor(IOMemoryDescriptor **out) const override {
        if (!out) return kIOReturnBadArgument;
        if (touch) {*out = IOBufferMemoryDescriptor::withBytes(thor_btm_hid_descriptor, sizeof thor_btm_hid_descriptor, kIODirectionNone); return *out ? kIOReturnSuccess : kIOReturnNoMemory;}
        if (xbox) {*out = IOBufferMemoryDescriptor::withBytes(thor_pad_xbox_descriptor, sizeof thor_pad_xbox_descriptor, kIODirectionNone); return *out ? kIOReturnSuccess : kIOReturnNoMemory;}
        *out = IOBufferMemoryDescriptor::withBytes(thor_pad_hid_descriptor, sizeof thor_pad_hid_descriptor, kIODirectionNone);
        return *out ? kIOReturnSuccess : kIOReturnNoMemory;
    }
    // IOHIDDevice's own setReport returns kIOReturnUnsupported; so does this one for all but a rumble report with trum=1.
    IOReturn setReport(IOMemoryDescriptor *report, IOHIDReportType type, IOOptionBits options = 0) override {
        uint8_t bytes[THOR_PAD_RUMBLE_LEN];
        if (!xbox || !report || type != kIOHIDReportTypeOutput || (options & 0xffu) || report->getLength() != sizeof bytes) return kIOReturnUnsupported;
        if (report->readBytes(0, bytes, sizeof bytes) != sizeof bytes) return kIOReturnUnsupported;
        return thor_pad_output(bytes, sizeof bytes) ? kIOReturnSuccess : kIOReturnUnsupported;
    }
    bool start(IOService *provider) override {
        inputLoop = IOWorkLoop::workLoop();
        if (!inputLoop) return false;
        gate = IOCommandGate::commandGate(this);
        if (!gate || inputLoop->addEventSource(gate) != kIOReturnSuccess) {OSSafeReleaseNULL(gate); return false;}
        if (!setProperty("HIDDefaultBehavior", true)) return false;
        if (!xbox) setProperty("Built-In", true);
        if (touch) {
            // NativeHidInput.cpp:464-468: a touch screen of a display (DisplayIntegrated), each report's fingers as one collection
            // (DigitizerCollectionDispatch), bound by WindowServer to the display whose UUID is displayUUID / kUSBContainerID.
            if (!touchUuid) {inputLoop->removeEventSource(gate); OSSafeReleaseNULL(gate); return false;}
            setProperty("DisplayIntegrated", true);
            setProperty("DigitizerCollectionDispatch", true);
            setProperty("kUSBContainerID", touchUuid);
            setProperty("displayUUID", touchUuid);
        }
        if (!IOHIDDevice::start(provider)) {inputLoop->removeEventSource(gate); OSSafeReleaseNULL(gate); return false;}
        return true;
    }
    void stop(IOService *provider) override {
        if (gate) {inputLoop->removeEventSource(gate); OSSafeReleaseNULL(gate);}
        IOHIDDevice::stop(provider);
    }
    void free() override {
        OSSafeReleaseNULL(touchUuid);
        OSSafeReleaseNULL(gate);
        OSSafeReleaseNULL(inputLoop);
        IOHIDDevice::free();
    }
};
OSDefineMetaClassAndStructors(ThorGamepadHid, IOHIDDevice)

extern "C" IOService *thor_gamepad_hid_allocate(void) {return new ThorGamepadHid;}
extern "C" IOService *thor_gamepad_xbox_allocate(void) {
    ThorGamepadHid *d = new ThorGamepadHid;
    if (d) d->setXbox();
    return d;
}
// T56: the bottom touch screen's device (thor-btm=4), bound to the display whose IOMFBUUID is uuid.
extern "C" IOService *thor_touch_hid_allocate(OSString *uuid) {
    ThorGamepadHid *d = uuid ? new ThorGamepadHid : nullptr;
    if (d) d->setTouch(uuid);
    return d;
}
extern "C" int thor_touch_hid_submit(IOService *device, const uint8_t *report, uint32_t length) {
    ThorGamepadHid *t = OSDynamicCast(ThorGamepadHid, device);
    return t ? static_cast<int>(t->submit(report, length)) : static_cast<int>(kIOReturnBadArgument);
}
// T58: the registry chain below the touch screen's device, into THOR_BTM_G_WORDS words (THOR_BTM_G_*). Registry reads only, plus, while
// publish is set and the event service does not carry it yet, displayUUID / DisplayIntegrated on that service and its interface. count:
// also read the clients' DebugState (what ioreg prints). display: the bottom NativeLegacyDisplay. Returns 1 once an event service exists.
static IOService *touchChild(IOService *parent, const char *kind, unsigned depth) {   // retained
    OSIterator *it = parent->getClientIterator();
    IOService *found = nullptr;
    while (OSObject *o = it && !found ? it->getNextObject() : nullptr) {
        IOService *s = OSDynamicCast(IOService, o);
        if (!s) continue;
        if (s->metaCast(kind)) {s->retain(); found = s;}
        else if (depth) found = touchChild(s, kind, depth - 1u);
    }
    OSSafeReleaseNULL(it);
    return found;
}
static uint32_t touchFlag(IOService *s, const char *key) {
    OSObject *o = s->copyProperty(key);
    const uint32_t v = !o ? ~0u : o == kOSBooleanTrue ? 1u : 0u;
    OSSafeReleaseNULL(o);
    return v;
}
static uint32_t touchNumber(IOService *s, const char *key) {
    OSObject *o = s->copyProperty(key);
    const OSNumber *n = OSDynamicCast(OSNumber, o);
    const uint32_t v = n ? n->unsigned32BitValue() : 0u;
    OSSafeReleaseNULL(o);
    return v;
}
static void touchText(IOService *s, const char *key, uint32_t *w, unsigned n) {
    OSObject *o = s->copyProperty(key);
    const OSString *t = OSDynamicCast(OSString, o);
    thor_btm_g_text(w, n, t ? t->getCStringNoCopy() : nullptr);
    OSSafeReleaseNULL(o);
}
extern "C" int thor_touch_hid_observe(IOService *device, IOService *display, int publish, int count, uint32_t *w) {
    if (!device || !w) return 0;
    if (display) {
        touchText(display, "IOMFBUUID", w + THOR_BTM_G_DSP, 2);
        OSObject *a = display->copyProperty("ParavirtDisplayPrefs"), *b = display->copyProperty("IOClassNameOverride");
        w[THOR_BTM_G_PV] = (a ? 1u : 0u) | (b ? 2u : 0u);
        OSSafeReleaseNULL(a); OSSafeReleaseNULL(b);
    }
    IOService *interface = touchChild(device, "IOHIDInterface", 0);
    IOService *event = touchChild(device, "IOHIDEventService", 3);
    if (interface) {
        thor_btm_g_text(w + THOR_BTM_G_IF, 7, interface->getMetaClass()->getClassName());
        w[THOR_BTM_G_IF_ST] = static_cast<uint32_t>(interface->getState());
    }
    if (event) {
        OSObject *uuid = publish ? device->copyProperty("displayUUID") : nullptr;
        OSObject *have = uuid ? event->copyProperty("displayUUID") : nullptr;
        if (uuid && !have) {
            IOService *const on[2] = {interface, event};
            for (IOService *s : on) if (s) {s->setProperty("DisplayIntegrated", kOSBooleanTrue); s->setProperty("displayUUID", uuid);}
        }
        OSSafeReleaseNULL(have); OSSafeReleaseNULL(uuid);
        thor_btm_g_text(w + THOR_BTM_G_EV, 7, event->getMetaClass()->getClassName());
        w[THOR_BTM_G_EV_ST] = static_cast<uint32_t>(event->getState());
        w[THOR_BTM_G_BI] = touchFlag(event, "Built-In"); w[THOR_BTM_G_DI] = touchFlag(event, "DisplayIntegrated");
        w[THOR_BTM_G_PP] = touchNumber(event, "PrimaryUsagePage"); w[THOR_BTM_G_PU] = touchNumber(event, "PrimaryUsage");
        touchText(event, "displayUUID", w + THOR_BTM_G_DU, 2);
        uint32_t clients = 0, queued = 0;
        OSIterator *it = event->getClientIterator();
        while (OSObject *o = it ? it->getNextObject() : nullptr) {
            IOUserClient *c = OSDynamicCast(IOUserClient, o);
            if (!c) continue;
            ++clients;
            touchText(c, "IOUserClientCreator", w + THOR_BTM_G_WHO, 7);
            OSObject *debug = count ? c->copyProperty("DebugState") : nullptr;
            OSSerialize *text = debug ? OSSerialize::withCapacity(4096) : nullptr;
            if (text && debug->serialize(text)) queued += thor_btm_enq_of(text->text());
            OSSafeReleaseNULL(text); OSSafeReleaseNULL(debug);
        }
        OSSafeReleaseNULL(it);
        w[THOR_BTM_G_UC] = clients;
        if (count) w[THOR_BTM_G_ENQ] = queued;
    }
    const int seen = event != nullptr;
    OSSafeReleaseNULL(event); OSSafeReleaseNULL(interface);
    return seen;
}
extern "C" int thor_gamepad_hid_submit(IOService *device, const uint8_t *report, uint32_t length) {
    ThorGamepadHid *pad = OSDynamicCast(ThorGamepadHid, device);
    return pad ? static_cast<int>(pad->submit(report, length)) : static_cast<int>(kIOReturnBadArgument);
}
