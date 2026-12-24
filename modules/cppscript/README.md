# CppScript

CppScript registers a C++ script language and a `.cpp` resource format with
Godot on Linux x86_64. The editor compiles each script into a shared library
using GCC or Clang. Scripts use the headers in `include/` and communicate with
the engine through a versioned C ABI.

## Build and try

Build the editor with the module enabled.

```bash
scons platform=linuxbsd target=editor use_static_cpp=no -j8
bash modules/cppscript/tests/run.sh
bash modules/cppscript/tests/export.sh
```

The tests require a C++ compiler on `PATH`. They create temporary projects and
check property and method access, signals, dependency changes, failed reload
recovery, and safe access through a wrapper after its node is freed. A
compilation error is intentionally printed during the test.
The export test runs a packed project without a compiler on `PATH`.

In the project settings, set `cppscript/compiler/include_path` to the
absolute path of `modules/cppscript/include` if the editor cannot locate the
headers. Set `cppscript/compiler/compiler_path` to `g++` or `clang++`.
Create a CppScript in the script dialog and attach it to a compatible node.

```cpp
#include "cppscript/cppscript.hpp"

class Player : public godot::Node {
    CPPSCRIPT_CLASS(Player, godot::Node)
public:
    int speed = 42;
    int multiply(int n) { return speed * n; }
    CPPSCRIPT_EXPORT_PROPERTY(speed)
    CPPSCRIPT_EXPORT_METHOD(multiply)
    CPPSCRIPT_EXPORT_SIGNAL(changed)
};
CPPSCRIPT_IMPLEMENT_LIBRARY(Player)
```

The script's exported properties appear in the Inspector. Reloading preserves
exported writable properties with matching names when their types can be
assigned. The previous library remains active when compilation fails.
Object references cross the C ABI as Godot instance IDs. Every call resolves
the ID through `ObjectDB`, so a C++ wrapper retained after its Godot object is
freed becomes invalid instead of dereferencing freed memory. This changes the
runtime ABI to version 4; scripts are rebuilt automatically when loaded.
Set `cppscript/hot_reload/enabled` to false to prevent reloading live instances.
Compiler output is cached under the project's data directory. Local header
changes invalidate the cache through GCC/Clang dependency files. In the editor,
compilation runs on a background thread. If the source changes during a build,
that result is discarded and the newest source is compiled next. Failed builds
keep the last working library active. Use **Project > Tools > Clear CppScript
Cache** to remove cached files; libraries still loaded by the project are kept.

The editor export plugin includes compiled script libraries in the project
pack. The runtime extracts and loads them from the user data directory. Export
currently requires a Linux x86_64 host and target.
Reload requests return `ERR_BUSY` while a script is executing through the
engine, including requests from another thread.

## Current limitations

- The SDK exposes a subset of Godot types and methods. Native class wrappers
  do not yet cover every Godot class or API.
- The module is currently built only for Linux x86_64.
- Script-to-script inheritance is not implemented.
- Editor completion is lexical. Native source-level stepping and arbitrary
  breakpoints require a native debugger. `godot::debug_break()` can trigger
  the Godot debugger at an explicit point in script code.
- Other export targets require target-specific toolchains and packaging.
  Runtime compilation outside an exported pack requires the compiler and SDK.
- Hot reload preserves exported values, not arbitrary C++ object state.
  Script-owned background threads are not tracked. Stop them before reloading.
