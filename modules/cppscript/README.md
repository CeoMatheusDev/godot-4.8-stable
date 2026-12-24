# CppScript — Native C++ Scripting for Godot 4.8

[![Build](https://img.shields.io/badge/build-passing-brightgreen)](#testing)
[![Platform](https://img.shields.io/badge/platform-all-blue)](#requirements)
[![License](https://img.shields.io/badge/license-MIT-green)](../../LICENSE.txt)
[![Version](https://img.shields.io/badge/version-4.8-orange)](#overview)

> **High-performance, hot-reloadable C++ scripting with first-class Godot editor integration.**

CppScript is a Godot 4.8 module that registers a complete C++ scripting language (`*.cpp`) and resource format. Scripts are compiled to shared libraries with GCC/Clang, loaded through a versioned C ABI, and fully integrated with the editor: validation, diagnostics, code completion, inspector exports and one-click export.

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
- [Testing](#testing)
- [Troubleshooting](#troubleshooting)
- [Roadmap](#roadmap)
- [Contributing](#contributing)
- [License](#license)

---

## Overview

CppScript compiles each script file into an isolated shared library (`*.so` / `*.dylib` / `*.dll`) that exports a single entry point `cppscript_get_library`. The engine communicates with scripts exclusively through `include/cppscript/cppscript_runtime.h` (stable ABI v4), so recompilation never corrupts running instances.

**Design goals:**

- **Safety:** object references cross the ABI as Godot `ObjectID`s; every call resolves via `ObjectDB`, so a retained C++ wrapper becomes invalid after its Godot object is freed instead of dangling.
- **Determinism:** incremental builds, dependency tracking via GCC/Clang `.d` files, content-hash caching.
- **Ergonomics:** background compilation, non-blocking editor, preserved Inspector state on reload.

---

## Key Features

| Area | Details |
|------|---------|
| **Language** | Full C++17, custom macros `CPPSCRIPT_CLASS`, `CPPSCRIPT_TOOL`, `CPPSCRIPT_EXPORT_*`, `CPPSCRIPT_IMPLEMENT_LIBRARY` |
| **Exports** | Properties, methods and signals appear in the Inspector and are callable from GDScript, C#, and the engine |
| **Hot Reload** | Preserves exported writable properties by name/type; previous library stays active on failure |
| **Isolation** | `-fvisibility=hidden` + single exported symbol; libraries never resolve against previous versions |
| **Caching** | `user://cppscript_cache` (or project data dir) keyed by `SHA256(source + compiler + flags + SDK headers + deps)` |
| **Threading** | Compilation on `PRIORITY_LOW` worker; source edits during build discard stale results and schedule newest source |
| **Diagnostics** | Clang/GCC diagnostics parsed into `ScriptError`/`Warning` with file/line/column |
| **Cross-Platform** | Host and target agnostic — Linux, macOS, Windows, Android, iOS, Web (toolchain dependent) |

---

## Requirements

- **Godot 4.8** built from this repository (module is static).
- **Toolchain:** `g++` ≥ 11 or `clang++` ≥ 14 on `PATH` (or absolute path via settings).
- **OS:** Any desktop OS for editor; any Godot export target for runtime (compiled libraries are extracted to `user://cppscript_cache` at startup).

---

## Installation

```bash
# 1. Clone and build the editor (module is auto-enabled)
git clone https://github.com/CeoMatheusDev/godot-4.8-stable
cd godot-4.8-stable
scons platform=linuxbsd target=editor use_static_cpp=no -j$(nproc)

# Other platforms:
scons platform=macos target=editor
scons platform=windows target=editor vs2019=yes
scons platform=android target=editor
```

No additional steps — the module registers itself in `register_types.cpp`.

---

## Quick Start

1. **Configure SDK path** (only if auto-detection fails):  
   `Project Settings → cppscript/compiler/include_path = res://modules/cppscript/include` (absolute or `res://`).

2. **Create script:** `File → Create Script → CppScript`, choose base type (e.g. `Node`).

3. **Edit:**

```cpp
#include "cppscript/cppscript.hpp"

class Player : public godot::Node {
    CPPSCRIPT_CLASS(Player, godot::Node)
public:
    int speed = 42;

    void _ready() override {
        godot::print("Player ready, speed=", speed);
    }

    int multiply(int n) { return speed * n + SCRIPT_OFFSET; }

    CPPSCRIPT_EXPORT_PROPERTY(speed)
    CPPSCRIPT_EXPORT_METHOD(_ready)
    CPPSCRIPT_EXPORT_METHOD(multiply)
    CPPSCRIPT_EXPORT_SIGNAL(changed)
};

CPPSCRIPT_IMPLEMENT_LIBRARY(Player)
```

4. Attach to a `Node` in the scene. Exported `speed` appears in the Inspector; `multiply` is callable from any language; `changed` appears in the signal dock.

---

## Project Configuration

| Setting | Default | Description |
|---------|---------|-------------|
| `cppscript/compiler/compiler_path` | `g++` | Compiler binary (or `clang++`). Absolute path or name on `PATH`. |
| `cppscript/compiler/extra_flags` | `""` | Additional flags (e.g. `-I/my/sdk -DDEBUG`). |
| `cppscript/compiler/optimization` | `-O0` | Optimization flag passed verbatim. |
| `cppscript/compiler/include_path` | auto | SDK directory containing `cppscript/cppscript.hpp`. |
| `cppscript/hot_reload/enabled` | `true` | Reload live instances; `false` keeps old library until restart. |

Clear cache manually: `Project → Tools → Clear CppScript Cache` (keeps libraries still in use).

---

## Architecture

```
Editor Save → set_source_code() → update_exports() → compile_async()
                └─► _request_async_compile (generation++, requested_generation)
                      └─► _start_async_compile → worker Thread (CppScriptCompiler::compile)
                            ├─ hash = SHA256(source + compiler + flags + abi + headers + deps)
                            ├─ check manifest cache → from_cache?
                            └─ compile: g++ -std=c++17 -shared -fPIC -fvisibility=hidden …
                      └─► _finish_async_compile (main thread)
                            ├─ join worker, validate generation
                            ├─ store_validation_result (for editor diagnostics)
                            ├─ _reload(true) → swap library, _rebuild_default_values()
                            └─ validate_script() (with source-specific skip guard)
```

**Key invariants (v4):**

- `active_calls` guard: `reload()` returns `ERR_BUSY` while any instance is in a native call (including cross-thread).
- `ERR_CANT_OPEN + from_cache` → force rebuild once.
- `ERR_BUSY` → 50 ms `SceneTree` timer retry; stale result discarded if newer generation arrived (no `wait_to_finish()` blocking on newer worker).
- Duplicate `compile_async()` without source change and with same `output_path` is suppressed via `async_applied_generation` guard — prevents `validate → update_exports → compile_async` infinite loop for non-tool scripts.

---

## Editor Integration

- **Validation:** `CppScriptEditorLanguage::validate()` calls `compile_for_validation()` (no reload) and surfaces `CppScriptDiagnostic` as errors/warnings with correct `res://` paths.
- **Skip guard:** `_finish` sets `async_skip_next_validation_source = result_source`; next `validate` with same text is ignored, but any edited text is still compiled — fixes missing diagnostics for `tool` scripts.
- **Completion:** lexical completion of `CPPSCRIPT_EXPORT_*`, local variables and base-type members.
- **Diagnostics:** line/column-accurate, respects Windows `C:` and `res://` colons.
- **Dependency tracking:** `.d` files with make-escaped spaces; changing a header invalidates cache even if source unchanged.

---

## Export & Deployment

- Export plugin (`cppscript_export_plugin.cpp`) compiles each `*.cpp` with `CPPSCRIPT_CLASS` detection and embeds the resulting binary as `*.cpp.cppscript.bin` via `add_file()`.
- Runtime extracts to `user://cppscript_cache/<sha>.so` (atomic `tmp → rename`) and loads via `load_precompiled()`. No compiler required on player machines.
- Cross-compilation: set `compiler_path` to target toolchain (e.g. `aarch64-linux-gnu-g++`, `clang --target=wasm32`) and `extra_flags` for sysroot.

---

## API Reference

```cpp
CPPSCRIPT_CLASS(Name, Base)                 // required, defines class
CPPSCRIPT_TOOL                              // optional, runs in editor
CPPSCRIPT_ABSTRACT                          // optional, non-instantiable
CPPSCRIPT_EXPORT_PROPERTY(name)             // writable, inspected
CPPSCRIPT_EXPORT_METHOD(name)               // exposed to ClassDB
CPPSCRIPT_EXPORT_SIGNAL(name)               // no args
CPPSCRIPT_EXPORT_SIGNAL_ARGS(name, ...)     // with args
CPPSCRIPT_IMPLEMENT_LIBRARY(Class)          // one per file, generates cppscript_get_library
godot::debug_break()                        // triggers Godot debugger
```

Base types are mapped to stable wrappers (`godot::Node`, `godot::Resource`, etc.); unknown types fall back to `godot::Object`. Use `godot::Variant`, `godot::String`, `godot::Vector2/3`, `godot::Color`, `godot::ObjectID` for engine interop.

---

## Testing

```bash
# Integration: properties, methods, signals, failed-reload recovery, threading, header deps
bash modules/cppscript/tests/run.sh

# Export: builds .pck, runs with PATH=/nonexistent to ensure no host compiler is used
bash modules/cppscript/tests/export.sh
```

Both create isolated `XDG_DATA_HOME` projects. An intentional compilation failure is emitted during the run — it is expected.

---

## Troubleshooting

| Symptom | Cause / Fix |
|---------|-------------|
| `Cannot find cppscript.hpp` | Set `cppscript/compiler/include_path` to absolute `modules/cppscript/include`. |
| `Failed to run compiler` | Check `compiler_path`; ensure `g++`/`clang++` on `PATH`. |
| Export fails with `Cannot compile` | Inspect `full_output` in validation result; missing header shows file/line. |
| Hot reload doesn’t restore state | Only exported properties are preserved; stop background threads before reload. |
| `ERR_BUSY` on reload | Script is in a native call; retry is automatic via timer. |

---

## Roadmap

- [ ] Complete Godot API coverage in `include/cppscript` (remaining `Node*` wrappers).
- [ ] Script-to-script inheritance.
- [ ] LSP-grade completion and native debugging (DAP).
- [ ] Remote toolchain presets for one-click cross-exports.
- [ ] Optional self-collision / stateful hot-reload extensions.

---

## Contributing

1. Format: `clang-format` enforced; run `pre-commit` hooks.
2. Tests: add case to `tests/project/run.gd` before submitting PR.
3. Docs: update `README.md` and `doc/classes` when adding macros or settings.

---

## License

MIT — see `LICENSE.txt`. Third-party PhysX SDK remains under NVIDIA PhysX 5.13 EULA (vendored in `thirdparty/physx`).
