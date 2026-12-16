# Firmware host strict-warning baseline (#298)

Host build record for audit finding 26 (2026-11-16 audit). It covers compiler
diagnostics of the independent firmware host tests only. Nothing here is
hardware validation.

## Compilers

- GCC 15.2.0 (Ubuntu 15.2.0-16ubuntu1)
- Clang 21.1.8 (Ubuntu 21.1.8-6ubuntu1)
- GoogleTest 1.17.0 (pinned download)
- MSVC: not available on this machine, so not run. `/W4` is unchanged.

## Baseline

The host tests at commit `f6736d7` (#297 branch), built with
`-Wshadow -Wconversion -Wsign-conversion` added to the existing
`-Wall -Wextra -Wpedantic`:

| Compiler | Warnings (all translation units) | Distinct sites |
| --- | --- | --- |
| GCC 15.2 | 42 (15 `-Wshadow`, 26 `-Wsign-conversion`, 1 `-Wconversion`) | 7 |
| Clang 21.1 | 28 (26 `-Wsign-conversion`, 1 `-Wshorten-64-to-32`, 1 `-Wcharacter-conversion`) | 6 |

| Site | Warning | Fix |
| --- | --- | --- |
| `include/provisioning/MaintenanceConsole.hpp:55` (production header) | `ConfigField::RobotId` shadows the `RobotId` type (GCC only) | Enumerator renamed to `ConfigField::RobotIdentifier`; the console field name `robot_id` and every maintenance command are unchanged |
| `tests/FirmwareRuntimeTest.cpp:166` | Name-generator lambda parameter `info` shadows the GoogleTest macro's parameter (GCC only) | Renamed to `paramInfo` |
| `tests/ProvisioningFakes.hpp:77, 108` (24 of the warnings) | Unsigned size added to a span iterator | Torn writes copy `span.first(n)` instead of using iterator arithmetic |
| `tests/ProvisioningRuntimeTest.cpp:104` | `int` loop index used as a vector index | `std::size_t` loop index |
| `tests/TelemetryPublicationTest.cpp:400` | Difference of the `int` test-rig counter used as a vector index | Explicit `std::size_t` conversion at that line; the rig counter stays `int` |
| `tests/ProtocolFuzzTest.cpp:266` | `std::mt19937::result_type` narrowed to `std::uint32_t` | Explicit conversion; mt19937 yields 32-bit values by definition |
| GoogleTest `gtest-printers.h:528` (Clang only) | `char8_t` to `char32_t` conversion inside GoogleTest | Third-party: a fetched GoogleTest is exempt from warnings-as-errors and its headers are system headers |

## After the fixes

Same compilers, with `-DCMAKE_COMPILE_WARNING_AS_ERROR=ON` as CI uses:

- GCC: 0 warnings; 351/351 host tests passed.
- Clang: 0 warnings in project code (the remaining one is in GoogleTest's own
  `gtest-all.cc`); 351/351 host tests passed.

The policy is in the
[firmware README](../../firmware/codecell-c6/README.md#host-warning-policy).
