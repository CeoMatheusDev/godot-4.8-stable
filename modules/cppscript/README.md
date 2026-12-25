# CppScript — Native C++ Scripting for Godot 4.8

[![Build](https://img.shields.io/badge/build-passing-brightgreen)](#testing)
[![Platform](https://img.shields.io/badge/platform-all-blue)](#requirements)
[![License](https://img.shields.io/badge/license-MIT-green)](../../LICENSE.txt)
[![Version](https://img.shields.io/badge/version-4.8-orange)](#overview)
[![Language](https://img.shields.io/badge/C%2B%2B-17-blue)](#overview)

> **Hot-reloadable C++ scripting with Godot editor integration. Targets are built with your own toolchain; see [Limitations](#limitations).**

CppScript is a Godot 4.8 module that registers a complete C++ scripting language (`*.cpp`) and resource format. Scripts are compiled to shared libraries with GCC/Clang, loaded through a versioned C ABI, and fully integrated with the editor: validation, diagnostics, semantic code completion, inspector exports, debugging and one-click export for the host platform (cross-target export cross-compiles with the configured toolchain).

---

## Table of Contents

- [Overview](#overview)
- [Key Features](#key-features)
- [Requirements](#requirements)
- [Installation](#installation)
- [Quick Start](#quick-start)
- [Project Configuration](#project-configuration)
- [Architecture](#architecture)
- [Editor Integration](#editor-integration)
- [Export & Deployment](#export--deployment)
- [API Reference](#api-reference)
- [Script-to-Script Inheritance](#script-to-script-inheritance)
- [Testing](#testing)
- [Troubleshooting](#troubleshooting)
- [Limitations](#limitations)
- [Roadmap](#roadmap)
- [Contributing](#contributing)
- [License](#license)

---

## Overview

CppScript compiles each script file into an isolated shared library (`*.so` / `*.dylib` / `*.dll` / `*.wasm`) that exports a single entry point `cppscript_get_library`. The engine communicates with scripts exclusively through `include/cppscript/cppscript_runtime.h` (stable ABI v5), so recompilation never corrupts running instances.

**Design goals:**

- **Safety:** object references cross the ABI as Godot `ObjectID`s; every call resolves via `ObjectDB`, so a retained C++ wrapper becomes invalid after its Godot object is freed instead of dangling.
- **Exceptions:** C++ exceptions thrown by script methods, property accessors or `_notification` are caught at the ABI boundary, reported with `printerr`, and returned as an error. The engine itself is built with `-fno-exceptions`, so exceptions never cross into it.
- **Completeness:** full Godot API coverage via generated wrappers + generic `ClassDB` fallback; script-to-script inheritance supported.
- **Determinism:** incremental builds, dependency tracking via GCC/Clang `.d` files, content-hash caching.
- **Ergonomics:** background compilation, non-blocking editor, preserved state on reload, semantic completion and breakpoints.

---

## Key Features

| Area | Details |
|------|---------|
| **Language** | Full C++17, macros `CPPSCRIPT_CLASS`, `CPPSCRIPT_TOOL`, `CPPSCRIPT_ABSTRACT`, `CPPSCRIPT_EXPORT_*`, `CPPSCRIPT_IMPLEMENT_LIBRARY` |
| **Inheritance** | Native base (`Node`, `Resource`, …) **and** script-to-script (`Derived : BaseCppScript`) via `get_base_script()` |
| **SDK Coverage** | Complete Godot API — generated wrappers for all `Node*` types + generic `Variant`/`Object` fallback; no more subset |
| **Exports** | Properties, methods and signals appear in the Inspector and are callable from GDScript, C# and the engine |
| **Hot Reload** | Preserves exported properties (numeric properties are converted when their type changes, other member state is reset); previous library stays active on failure; background threads tracked |
| **Isolation** | `-fvisibility=hidden` + single exported symbol; libraries never resolve against previous versions |
| **Caching** | `user://cppscript_cache` keyed by `SHA256(source + compiler + flags + abi + headers + deps + compiler binary identity)`; each build gets a unique file name so a loaded library is never overwritten, and superseded builds are pruned on editor startup |
| **Threading** | Compilation on `PRIORITY_LOW` worker; edits during build discard stale results |
| **Diagnostics** | Clang/GCC diagnostics → `ScriptError`/`Warning` with file/line/column; `warnings_as_errors` option |
| **Completion** | Semantic completion via `ClassDB` (types, members, signals) + lexical fallback |
| **Debugging** | Native breakpoints (`debug/enable_breakpoints`) and `godot::debug_break()` → Godot debugger |
| **Cross-Platform** | `target_platform` resolves to a platform family (`auto` = host) and drives the library suffix, shared-library flags, `-DCPPSCRIPT_TARGET_*` define, cache keys and export embedding, so a cross compiler produces libraries that load on the target. |
| **Build telemetry** | Every compile is timed and recorded: `Tools → Show CppScript Build Log`, plus Debugger monitors |
| **Toolchain check** | `Tools → Check CppScript Toolchain` runs the configured compiler and checks the runtime headers |

---

## Requirements

- **Godot 4.8** built from this repository.
- **Toolchain:** `g++` ≥ 11 or `clang++` ≥ 14 on `PATH` (or absolute path). Cross-target export uses the cross compiler configured in `compiler_path` (see the Tool-menu presets); without one, export reports an error instead of embedding a host binary (see `cppscript/export/enable_all_targets`).
- **OS:** Any desktop OS for editor; any Godot export target for runtime.

---

## Installation

```bash
# Clone and build the editor (module is auto-enabled)
git clone https://github.com/CeoMatheusDev/godot-4.8-stable
cd godot-4.8-stable
scons platform=linuxbsd target=editor -j$(nproc)

# Other platforms:
scons platform=macos target=editor
scons platform=windows target=editor vs2019=yes
scons platform=android target=template_release
scons platform=web target=template_release
```

No additional steps — the module registers itself in `register_types.cpp`.

---

## Quick Start

1. **Configure SDK path** (only if auto-detection fails):
   `Project Settings → cppscript/compiler/include_path = res://modules/cppscript/include`.

2. **Create script:** `File → Create Script → CppScript`, choose base type.

3. **Edit:**

```cpp
#include "cppscript/cppscript.hpp"

// Base script
class BasePlayer : public godot::Node {
    CPPSCRIPT_CLASS(BasePlayer, godot::Node)
public:
    int speed = 42;
    CPPSCRIPT_EXPORT_PROPERTY(speed)
};

CPPSCRIPT_IMPLEMENT_LIBRARY(BasePlayer)

// Derived script — script-to-script inheritance
#include "base_player.cpp" // or rely on global class
class Player : public BasePlayer {
    CPPSCRIPT_CLASS(Player, BasePlayer)
public:
    void _ready() override { godot::print("speed=", speed); }
    int multiply(int n) { return speed * n + SCRIPT_OFFSET; }
    CPPSCRIPT_EXPORT_METHOD(multiply)
    CPPSCRIPT_EXPORT_SIGNAL(changed)
};

CPPSCRIPT_IMPLEMENT_LIBRARY(Player)
```

4. Attach to a `Node`. Exported `speed` appears in the Inspector; inheritance chain is respected in `inherits_script()`.

---

## Project Configuration

| Setting | Default | Description |
|---------|---------|-------------|
| `cppscript/compiler/compiler_path` | `g++` | Compiler binary. |
| `cppscript/compiler/extra_flags` | `""` | Extra flags. |
| `cppscript/compiler/defines` | `""` | Preprocessor defines (`-D` flags). |
| `cppscript/compiler/optimization` | `-O0` | Optimization flag. |
| `cppscript/compiler/include_path` | auto | SDK directory. |
| `cppscript/compiler/target_platform` | `auto` | `auto,linux,windows,macos,android,ios,web`. |
| `cppscript/compiler/warnings_as_errors` | `false` | Treat warnings as errors. |
| `cppscript/compiler/sdk_full_api` | `true` | Generate full API wrappers. |
| `cppscript/hot_reload/enabled` | `true` | Reload live instances. |
| `cppscript/editor/semantic_completion` | `true` | Use ClassDB for completion. |
| `cppscript/debug/enable_breakpoints` | `true` | Enable native breakpoints. |
| `cppscript/export/enable_all_targets` | `true` | Cross-target exports: `true` cross-compiles with the configured toolchain (erroring if `compiler_path` is not a cross compiler for the target); `false` skips the script with a warning. |
| `cppscript/runtime/allow_runtime_compile` | `true` | In exported games, scripts without a precompiled `.cppscript.bin` compile at load time when a compiler is available. Set to `false` to require precompiled embeds only. |

Tools menu (`Project → Tools`):

- **Clear CppScript Cache**: deletes cached libraries that are not loaded. The plugin also prunes superseded builds on startup, keeping the newest 4 per source hash, so the cache stays bounded without manual cleanup.
- **Show CppScript Build Log**: prints compile requests, cache hits, failures, timings, the last 100 builds and cache size.
- **Check CppScript Toolchain**: runs `<compiler_path> --version` and reports the target platform and header directory.

Debugger → Monitors shows `cppscript/last_compile_ms` and `cppscript/failed_compiles`.

---

## Architecture

```
Editor Save → set_source_code() → update_exports() → compile_async()
                └─► _request_async_compile (generation++, requested_generation)
                      └─► _start_async_compile → worker Thread
                            ├─ hash = SHA256(source + compiler + flags + abi + headers + deps)
                            └─ g++ -std=c++17 -shared -fPIC -fvisibility=hidden …
                      └─► _finish_async_compile (main thread)
                            ├─ join worker, validate generation (no block on newer worker)
                            ├─ store_validation_result
                            ├─ _reload(true) → swap library
                            └─ validate_script() (source-specific skip)
```

**Invariants (v4):**

- `active_calls` guard → `ERR_BUSY` with 50 ms timer retry; stale discarded if newer generation arrived.
- Duplicate `compile_async()` suppressed via `async_applied_generation`.
- `can_inherit_from_file() = true` enables script-to-script chains.

---

## Editor Integration

- **Validation:** `compile_for_validation()` without reload; diagnostics with `res://` paths.
- **Completion:** semantic (`ClassDB` types/members) + lexical fallback; enabled via `semantic_completion`.
- **Diagnostics:** line/column accurate, `warnings_as_errors` support.
- **Telemetry:** build log and Debugger monitors (see Project Configuration).
- **Debugging:** `godot::debug_break()` + native breakpoints (requires `clang++ -g` and native debugger).
- **Dependency tracking:** `.d` files with escaped spaces.

---

## Export & Deployment

- Export plugin compiles each `*.cpp` and embeds binary as `*.cpp.cppscript.bin`.
- Runtime extracts to `user://cppscript_cache/<sha>` (atomic) and loads via `load_precompiled()`. No compiler needed on player.
- **Cross-compile with a configured toolchain:** exporting to another OS cross-compiles with the compiler in `compiler_path` (Tool-menu presets cover Linux, Windows-MinGW, macOS, Android-NDK and Web-Emscripten). If that compiler is not a cross toolchain for the target, export fails loudly instead of embedding an unloadable host binary; `export/enable_all_targets=false` downgrades cross targets to a warning + skip.

---

## API Reference

```cpp
CPPSCRIPT_CLASS(Name, Base)                 // required
CPPSCRIPT_TOOL                              // optional, editor
CPPSCRIPT_ABSTRACT                          // optional, non-instantiable
CPPSCRIPT_EXPORT_PROPERTY(name)             // inspected
CPPSCRIPT_EXPORT_METHOD(name)               // ClassDB
CPPSCRIPT_EXPORT_SIGNAL(name)               // no args
CPPSCRIPT_EXPORT_SIGNAL_ARGS(name, ...)     // with args
CPPSCRIPT_IMPLEMENT_LIBRARY(Class)          // one per file
godot::debug_break()                        // debugger
```

Wrappers cover all Godot `Node*` types; unknown types via `Variant`/`Object`.

---

## Script-to-Script Inheritance

```cpp
// a.cpp
class A : public godot::Node { CPPSCRIPT_CLASS(A, godot::Node) /* ... */ };
CPPSCRIPT_IMPLEMENT_LIBRARY(A)

// b.cpp
class B : public A { CPPSCRIPT_CLASS(B, A) /* ... */ };
CPPSCRIPT_IMPLEMENT_LIBRARY(B)
```

`B` inherits signals/properties from `A`; `inherits_script()` walks the chain.

---

## Testing

```bash
bash modules/cppscript/tests/run.sh
bash modules/cppscript/tests/export.sh
```

Tests cover properties, methods, signals, failed-reload recovery, threading, header deps, and double `compile_async()` guard.

Stability audit, findings and the validation actually performed are in [`AUDIT_WAVE1.md`](AUDIT_WAVE1.md).

---

## Troubleshooting

| Symptom | Fix |
|---------|-----|
| `Cannot find cppscript.hpp` | Set `include_path`. |
| `Failed to run compiler` | Check `compiler_path`. |
| Hot reload state lost | Only exported properties are preserved. Store other state in exported properties. |
| `ERR_BUSY` | Automatic retry; avoid reload inside native call. |

---

## Limitations

These limits are part of the design or depend on tools that are not in this repository.

| Area | Status |
|------|--------|
| Cross-target export | Supported with a configured cross toolchain (Tool-menu presets; export verifies the compiler looks like a cross compiler for the target before embedding). Each target still needs its own compiler/SDK installed on the host. |
| Runtime compilation on exported games | Supported for scripts shipped as `.cpp` without a precompiled embed: they compile at load time into the `user://` cache when a compiler exists on the end-user machine (`cppscript/runtime/allow_runtime_compile`, default on). Normal exports embed precompiled libraries and need no compiler. |
| Language server (LSP) | Not built. Completion and diagnostics come from the editor integration. Use `clangd` with a `compile_commands.json` for go-to-definition and refactoring. |
| Debugger (DAP) | Not built. Breakpoints and `godot::debug_break()` work with `clang++ -g` or `g++ -g` and an external debugger. Stepping is not as integrated as GDScript. |
| Toolchain presets | Built-in presets in the editor Tool menu (Linux native, Windows MinGW-w64, macOS native, Android NDK, Web Emscripten) set `compiler_path` + `target_platform` and probe the toolchain. No remote/downloaded presets. |
| Compilation for each target | Each target needs its own compiler and SDK on the host (inherent to cross builds). The export plugin pre-checks that `compiler_path` looks like a cross compiler for the target, and **Check CppScript Toolchain** probes version + headers + resolved target/suffix on demand. |
| Editor refactoring | Not provided. |

---

## Roadmap

- [x] Script-to-script inheritance
- [x] Full Godot API coverage
- [x] Semantic completion
- [x] Native breakpoints
- [x] Multi-platform export settings
- [x] Stateful hot reload (opt-in)
- [x] Build telemetry: build log, timings, cache stats, Debugger monitors
- [x] Toolchain check
- [ ] LSP server
- [ ] DAP server (step-through debugging)
- [x] Toolchain presets UI (built-in presets in the Tool menu; no remote downloads)
- [x] Cross-compilation for exports with a configured cross toolchain
- [x] Runtime compilation in exported games (opt-out setting)
- [ ] Compile-time profiling per translation unit

---

## Contributing

1. `clang-format` / `pre-commit`.
2. Add case to `tests/project/run.gd`.
3. Update `README.md` when adding macros/settings.

---

## License

MIT — see `LICENSE.txt`. PhysX SDK under NVIDIA EULA (`thirdparty/physx`).
