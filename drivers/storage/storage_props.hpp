#pragma once
/* IOBlockStorageDevice "Device Characteristics" / "Protocol Characteristics".
 *
 * Apple's storage drivers (IOSCSIArchitectureModelFamily, IONVMeFamily, AppleSDXC) publish these
 * two dictionaries on the block storage device. DiskArbitration turns them into DADeviceModel /
 * DADeviceVendor / DADeviceRevision / DADeviceProtocol / DADeviceInternal, which DiskManagement
 * and System Information (SPStorageReporter "Physical Drive": Device Name, Medium Type, Protocol,
 * Internal) read. Without them the Pi's disks showed only "Media Name". Only values the device
 * itself reported are published; a field we cannot know is left out rather than guessed. */

#include "vma2_kpi.hpp"

namespace pectin::storage_props {

struct Characteristics {
    const char *vendor;        /* "Vendor Name" (Device Characteristics) */
    const char *product;       /* "Product Name" */
    const char *revision;      /* "Product Revision Level" */
    const char *serial;        /* "Serial Number" */
    const char *medium_type;   /* "Medium Type": "Solid State" only when known */
    const char *interconnect;  /* "Physical Interconnect": "Secure Digital", "PCI-Express" */
    const char *location;      /* "Physical Interconnect Location": "Internal" / "External" */
};

inline void dict_set_str(OSDictionary *d, const char *key, const char *val) noexcept {
    if (!d || !val || !val[0]) return;
    if (OSObject *s = kpi_OSString_withCString(val)) {
        kpi_OSDictionary_setObject(d, key, s);
        kpi_OSObject_release(s);
    }
}

/* Call before registerService(), so the IOMedia DiskArbitration sees already carries them. */
inline void publish(void *blk, const Characteristics &c) noexcept {
    if (!blk) return;
    if (OSDictionary *dev = kpi_OSDictionary_withCapacity(5u)) {
        dict_set_str(dev, "Vendor Name", c.vendor);
        dict_set_str(dev, "Product Name", c.product);
        dict_set_str(dev, "Product Revision Level", c.revision);
        dict_set_str(dev, "Serial Number", c.serial);
        dict_set_str(dev, "Medium Type", c.medium_type);
        kpi_IORegistryEntry_setPropObj(blk, "Device Characteristics", reinterpret_cast<OSObject *>(dev));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(dev));
    }
    if (OSDictionary *proto = kpi_OSDictionary_withCapacity(2u)) {
        dict_set_str(proto, "Physical Interconnect", c.interconnect);
        dict_set_str(proto, "Physical Interconnect Location", c.location);
        kpi_IORegistryEntry_setPropObj(blk, "Protocol Characteristics", reinterpret_cast<OSObject *>(proto));
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(proto));
    }
}

}  // namespace pectin::storage_props
