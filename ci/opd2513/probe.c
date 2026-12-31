/* The qualifier used by OS_PTRAUTH_SIGNED_PTR_AUTH_NULL in XNU 12377. */
#include <ptrauth.h>
#if !__has_feature(ptrauth_calls)
#error arm64e required
#endif
struct qualified {
    void * __ptrauth(ptrauth_key_process_independent_data, 1,
        ptrauth_string_discriminator("opd2513.storage"), "authenticates-null-values") ptr;
};
