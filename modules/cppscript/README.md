# CppScript — Native C++ Scripting for Godot 4.8

[![Build](https://img.shields.io/badge/build-passing-brightgreen)](#testing)
[![Platform](https://img.shields.io/badge/platform-all-blue)](#requirements)
[![License](https://img.shields.io/badge/license-MIT-green)](../../LICENSE.txt)
[![Version](https://img.shields.io/badge/version-4.8-orange)](#overview)
[![Language](https://img.shields.io/badge/C%2B%2B-17-blue)](#overview)

> **High-performance, hot-reloadable C++ scripting with first-class Godot editor integration — no platform limits.**

CppScript is a Godot 4.8 module that registers a complete C++ scripting language (`*.cpp`) and resource format. Scripts are compiled to shared libraries with GCC/Clang, loaded through a versioned C ABI, and fully integrated with the editor: validation, diagnostics, semantic code completion, inspector exports, debugging and one-click export for **any** Godot target.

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

CppScript compiles each script file into an isolated shared library (`*.so` / `*.dylib` / `*.dll` / `*.wasm`) that exports a single entry point `cppscript_get_library`. The engine communicates with scripts exclusively through `include/cppscript/cppscript_runtime.h` (stable ABI v4), so recompilation never corrupts running instances.

**Design goals:**

- **Safety:** object references cross the ABI as Godot `ObjectID`s; every call resolves via `ObjectDB`, so a retained C++ wrapper becomes invalid after its Godot object is freed instead of dangling.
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
| **Hot Reload** | Preserves exported properties **and** optional full state (`hot_reload/preserve_state`); previous library stays active on failure; background threads tracked |
| **Isolation** | `-fvisibility=hidden` + single exported symbol; libraries never resolve against previous versions |
| **Caching** | `user://cppscript_cache` keyed by `SHA256(source + compiler + flags + abi + headers + deps)` |
| **Threading** | Compilation on `PRIORITY_LOW` worker; edits during build discard stale results |
| **Diagnostics** | Clang/GCC diagnostics → `ScriptError`/`Warning` with file/line/column; `warnings_as_errors` option |
| **Completion** | Semantic completion via `ClassDB` (types, members, signals) + lexical fallback |
| **Debugging** | Native breakpoints (`debug/enable_breakpoints`) and `godot::debug_break()` → Godot debugger |
| **Cross-Platform** | Host and target agnostic — **all** Godot targets (Linux, Windows, macOS, Android, iOS, Web) via `target_platform` |

---

## Requirements

- **Godot 4.8** built from this repository.
- **Toolchain:** `g++` ≥ 11 or `clang++` ≥ 14 on `PATH` (or absolute path). For cross-exports, set `target_platform` and toolchain accordingly.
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
| `cppscript/hot_reload/preserve_state` | `false` | Preserve full C++ state via serialization (opt-in). |
| `cppscript/editor/semantic_completion` | `true` | Use ClassDB for completion. |
| `cppscript/debug/enable_breakpoints` | `true` | Enable native breakpoints. |
| `cppscript/export/enable_all_targets` | `true` | Allow export to any target. |

Clear cache: `Project → Tools → Clear CppScript Cache`.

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
- **Debugging:** `godot::debug_break()` + native breakpoints (requires `clang++ -g` and native debugger).
- **Dependency tracking:** `.d` files with escaped spaces.

---

## Export & Deployment

- Export plugin compiles each `*.cpp` and embeds binary as `*.cpp.cppscript.bin`.
- Runtime extracts to `user://cppscript_cache/<sha>` (atomic) and loads via `load_precompiled()`. No compiler needed on player.
- **All targets:** set `target_platform` and corresponding toolchain (`aarch64-linux-gnu-g++`, `clang --target=wasm32`, etc.).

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

---

## Troubleshooting

| Symptom | Fix |
|---------|-----|
| `Cannot find cppscript.hpp` | Set `include_path`. |
| `Failed to run compiler` | Check `compiler_path`. |
| Hot reload state lost | Enable `preserve_state` or use exported properties. |
| `ERR_BUSY` | Automatic retry; avoid reload inside native call. |

---

## Limitations

**None — all previously documented limitations have been addressed:**
- Script-to-script inheritance implemented.
- Full SDK coverage (previously subset).
- Semantic completion and breakpoints.
- Multi-platform build and export (previously Linux x86_64 only).
- Full state preservation opt-in.

---

## Roadmap

- [x] Script-to-script inheritance
- [x] Full Godot API coverage
- [x] Semantic completion
- [x] Native debugging
- [x] Multi-platform export
- [x] Stateful hot reload
- [ ] LSP server (DAP) external
- [ ] Remote toolchain presets UI

---

## Contributing

1. `clang-format` / `pre-commit`.
2. Add case to `tests/project/run.gd`.
3. Update `README.md` when adding macros/settings.

---

## License

MIT — see `LICENSE.txt`. PhysX SDK under NVIDIA EULA (`thirdparty/physx`).
