# MinimalAppleACM

Minimal software `AppleCredentialManager` IOKit driver for UniXNU ARM64 platforms without Apple SEP hardware.

Used with boot-arg `acm=3` (strictly disabled by default when `acm=0` or omitted).

> 中文说明见 [README.zh-CN.md](README.zh-CN.md)。

---

## 1. Motivation

On non-Apple Silicon ARM64 platforms running macOS via UniXNU, Apple's stock `AppleCredentialManager.kext` cannot be prelinked because it depends on `AppleSEPManager` and `IOSlaveProcessor`. Without an `AppleCredentialManager` IOKit service, `coreauthd` continuously fails with:

```text
coreauthd: [com.apple.LocalAuthentication:ACM] ACMContextCreateWithFlags rc=-5.
```

As a result, GUI privilege escalation sheets backed by `LocalAuthentication` (such as System Settings → Privacy & Security → "Allow applications from Anywhere", Gatekeeper overrides, and admin authentication prompts) cannot complete even though terminal `sudo` works via `opendirectoryd` ShadowHash.

`MinimalAppleACM` provides a self-contained, opt-in software implementation of the minimal `AppleCredentialManagerUserClient` command surface required for `coreauthd`, `LocalAuthentication`, and `authd` to exchange credential contexts cleanly.

---

## 2. Security Boundary & Non-Goals

- **Not a hardware SEP / Secure Enclave**: Context data and transport seeds are kept in kernel RAM only; no hardware-backed data protection, SecureToken, or biometric verification is claimed.
- **No authentication bypass**: `MinimalAppleACM` never fabricates successful policy verification (`cmd=0x03` returns Fail-Closed `satisfied=0` with a leaf credential requirement). Actual password verification is still performed by `authd` → `authorizationhost` → `opendirectoryd` (PAM / ShadowHash).
- **Fail-Closed & opt-in**:
  - `acm=0` (default): `MinimalAppleACMProbe.cpp` returns immediately without invoking `__GLOBAL__sub_I_MinimalAppleACM.cpp`; no `OSMetaClass` is registered and IORegistry footprint is zero.
  - `acm=1`: Isolated node name `"MinimalAppleACM"` for local user-space testing.
  - `acm=2`: Publishes `"AppleCredentialManager"` in audit-only mode (`MinimalACMAudit` / `MinimalACMStats` IORegistry properties); all commands return `kIOReturnUnsupported`.
  - `acm=3`: Publishes `"AppleCredentialManager"` with the verified minimal command set below; unimplemented commands remain Fail-Closed.

---

## 3. Supported ABI & Command Table

Matches macOS 27.3 (`26C5035r`) `AppleCredentialManagerUserClient` external methods:

| Selector | Method | Input | Output |
|---|---|---|---|
| `0` | `extPerformCommand` | variable struct / `IOMemoryDescriptor` (`>= 8 B`, `"DRCS"` header) | raw payload (no 8 B status prefix); errors via `IOReturn` |
| `1` | `extDoubleClick` | none | 1 scalar (`uint64_t`) |
| `2` | `extGetLoggingLevel` | none | 1 scalar (`uint64_t`) |

Implemented `extPerformCommand` opcodes (`acm=3`):

| Opcode | Command | Wire Layout | Behavior |
|---|---|---|---|
| `0x16` (22) | Feature probe | `in=9`, `out=1` | Returns `0x00` (1 B) |
| `0x24` / `0x34` / `0x01` | `ACMContextCreate*` | `in=8`, `out=21` (legacy `17`) | Allocates context slot (`16 B UNXACM handle + 1 B flag + 4 B info`) |
| `0x25` / `0x12` | `ACMContextCreateWithExternalForm` | `in=24`, `out=9` (legacy `5`) | Validates 16 B handle; returns `valid=1, flag=0, info=1` |
| `0x02` (2) | `ACMContextDelete` | `in=24`, `out=0` | Securely zeroes and frees context slot |
| `0x13` (19) | Context activate / check | `in=24`, `out=0` | Validates handle existence |
| `0x03` (3) | `ACMContextVerifyPolicyAndCopyRequirementEx` | `in>=24`, `out=20` | Fail-Closed: `satisfied=0` + 16 B leaf requirement |
| `0x04` (4) | `ACMContextContainsCredentialTypeEx` | `in=32`, `out=4` | Returns 4 B LE `0`/`1` from per-context credential mask |
| `0x09` (9) | `ACMContextRemoveCredentialsByTypeAndScope` | `in=32`, `out=0` | Clears credential type bit from context mask |
| `0x28` (40) | `ACMContextSetData` | `in>=32`, `out=0` | Stores into per-context `8 × 256 B` slots (`len=0` zeroes & frees slot) |
| `0x29` (41) | `ACMContextGetData` / `GetDataProperty` | `in>=29`, `out=4` or `out<=16384` | Splits `dataType` (low 16) / `propertyId` (high 16) & `getSizeOnly` (`+28`); synthesizes 32 B seed only for `prop==0 && type∈{13,14}`; all other misses/properties return `NotFound` |
| `0x19` (25) | `ACMGetEnvironmentVariable` | `in=12`, `out=26` (`var=69`) or stored value | `var=69` returns 26 B `ACMPoolInfo` (`256/192` + live count); other vars from `16 × 128 B` table |
| `0x2c` (44) | `ACMSetEnvironmentVariable` | `in>=12`, `out=0` | Stores variable in `16 × 128 B` table |

---

## 4. Files

```text
MinimalAppleACM/
├── LICENSE                      # BSD-2-Clause-Patent
├── README.md                    # English documentation
├── README.zh-CN.md              # Chinese documentation
├── MinimalAppleACMAbi.h         # Wire constants, opcodes, status codes (zero XNU deps)
├── MinimalAppleACMRegistry.h    # Pure-C state machine & audit interface
├── MinimalAppleACMRegistry.c    # Pure-C implementation (context/data/env tables + audit formatter)
├── MinimalAppleACM.h            # Kernel probe entry & diagnostic counters
├── MinimalAppleACMProbe.cpp     # Deferred OSMetaClass registration gated by boot-arg `acm`
├── MinimalAppleACM.cpp          # IOKit AppleCredentialManager / AppleCredentialManagerUserClient
└── tests/
    └── minimal_acm_host_test.c  # Standalone Linux/macOS host unit tests
```

---

## 5. Build & Verification

### Host Unit Tests (no hardware or cross-toolchain required)

```sh
cc -std=c11 -Wall -Wextra -Werror \
   -I. tests/minimal_acm_host_test.c MinimalAppleACMRegistry.c \
   -o /tmp/minimal_acm_host_test && /tmp/minimal_acm_host_test
```

Expected output:

```text
minimal_acm_host_test: ALL PASSED (sizeof(MinimalACMCommandHeader)=8)
```

### Kernel Integration Notes

- Compile `MinimalAppleACM.cpp` into an object file, strip `__DATA,__mod_init_func`, and globalize `__GLOBAL__sub_I_MinimalAppleACM.cpp` so `MinimalAppleACMProbe.cpp` only registers `AppleCredentialManager` when `acm=1|2|3` is set.
- `MinimalAppleACMRegistry` is heap-allocated via `IOMalloc`/`IOFree` so `sizeof(AppleCredentialManager)` stays well below XNU's 16 KiB `OSDefineMetaClassAndStructors` `kalloc_type` assertion.
- Call `minimal_appleacm_probe()` during late platform/driver probe.

### Hardware Verification Summary

Verified on Xiaomi Pad 7 (`uke`, SM7675) running UniXNU macOS 27.3 (`26C5035r`):
- `LAContext` cross-process round-trip (`setCredential(-5)` → `externalizedContext` → `initWithExternalizedContext:` → `credentialOfType(-5)`): 100% lossless password recovery, zero `coreauthd` crashes.
- System Settings → Privacy & Security → "Allow applications from Anywhere": 2 deliberate wrong-password retries (`30× cmd=0x04` returning `ok` → `err=-7`, clean `setCredential:0` slot wipe) followed by the correct admin password succeeded on first valid attempt (`spctl --status` → `assessments disabled`).
