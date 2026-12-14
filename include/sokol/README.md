# sokol_gfx.h

`sokol_gfx.h` from https://github.com/floooh/sokol, the one header of the modern renderer of Exudyn (compiled only with
`EXUDYN_MODERN_RENDERER`, `exudev build --modern-renderer`; the implementation in `src/Graphics/SokolImpl.cpp`).
Pinned to the commit `c5c5f3b3ed5f1bebc6cdc578e5362b34f548e5de` (2026-12-13, "Merge pull request #1679 from
floooh/sokol-gfx-required-vs-applied"); its API had breaking changes in 2025 and 2026, so an update is a deliberate
step of the revision plan, never a side effect. Only this header is vendored: no sokol_app, no sokol-shdc. License:
zlib/libpng, `LICENSE` here and in `LICENSE.txt` of the repository.
