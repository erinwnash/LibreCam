# Coding standards

One page. Tools enforce most of it: `.clang-format` (Google-based, 100 columns, 2 spaces),
`.clang-tidy` (bugprone errors, performance, modernize, naming), `.editorconfig` (LF, UTF-8).

## Naming
- Types, enums: `PascalCase`. Functions, variables, parameters, members: `snake_case`.
- Private data members end with `_`. Constants and enumerators: `kPascalCase`. Namespaces: `lower_case`.
- Files: `snake_case.hpp/.cpp`. Public headers live under `include/librecam/`.

## Errors
- The core library does not throw across its public API. Fallible functions return a result type
  (`std::expected`-style; use `tl::expected` or an in-house `Result<T>` until C++23 is baseline).
- Python bindings translate results into exceptions at the boundary only.
- Programming errors (violated preconditions) use `assert`-style checks that are active in debug
  and sanitizer builds.

## Units and conventions
- Image coordinates in pixels, origin at the top-left pixel centre = (0, 0) unless a function says
  otherwise in its comment. Angles in radians. Lengths in metres, except filmback in millimetres
  (named `_mm`). Pose = camera-from-world.
- Always put the unit in the name when it is not the default (`readout_time_s`).

## Determinism and concurrency
- Anything stochastic takes an explicit seed. Same input + seed + thread count = same output.
- No global mutable state. Types are thread-safe or documented as not.

## Ownership
- Prefer value types and `std::unique_ptr`; no owning raw pointers. `std::span`/`std::string_view`
  for non-owning views. No naked `new`/`delete`.

## Tests
- Test first. Catch2. One behaviour per test case, tags `[module][topic]`.
- Numerical tests state their tolerance and why.
