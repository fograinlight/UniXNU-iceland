// SPDX-License-Identifier: BSD-2-Clause-Patent
// Board hooks for MinimalAppleACM deferred OSMetaClass registration (avoids unresolved weak_import in static Mach-O prelink).
#include <libkern/c++/OSMetaClass.h>

extern "C" void *minimal_acm_class_begin(const char *identifier) {
    return OSMetaClass::preModLoad(identifier);
}

extern "C" OSReturn minimal_acm_class_end(void *handle) {
    return OSMetaClass::postModLoad(handle);
}
