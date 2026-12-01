# AGENTS.md

## Repo map

- `frontend/` — Three.js mechanical workbench and Cloudflare Worker site (`zenith.silkenkite.ink`).
- `services/comments/` — Comments API Cloudflare Worker.
- `runtime/` — C++20/Clang/LLVM Linux runtime for host & RK3576 LBC3 (see `runtime/AGENTS.md` and `runtime/README.md`).
- `mechanical/` — CAD assemblies and geometric verification (`hero_head/`, `camera_lbc3_study/`, `lbc3_hat/`, `lbc3_case_v1/`).
- `scripts/arm_design_study/` — Reusable 6R kinematic/IK/collision Python helpers (m, rad).
- `sdk/`, `docs/`, `tools/`, `references/` — LBC3 SDK patches, bringup docs, board helpers, and rule/hardware PDFs.

## Verify

- **Frontend**: `cd frontend && npm test` (`npm run build` requires LFS downloads via `git lfs pull --include='frontend/public/downloads/*.FCStd'`).
- **Comments**: `cd services/comments && npm test`.
- **Runtime (native)**: `./tools/runtime-build native` (builds and runs `ctest --test-dir out/runtime/native/build-llvm --output-on-failure`).
- **Runtime (LBC3 AArch64)**: `./tools/runtime-build lbc3` — cross binaries must not be executed on host; inspect ELF or test on board.
- **Arm kinematics**: `.venv/bin/python -m pytest -q scripts/arm_design_study/tests` (run from repo root).

## Conventions

- Documentation (`README*.md`, `docs/`) is written in Chinese; code comments and docstrings are in English.
- Keep build outputs and scratch artifacts under `out/` (gitignored).
- `runtime/` expects sibling checkout `../rpshm` unless `RPSHM_SOURCE_DIR` is set.
- Git LFS tracks large binaries defined in `.gitattributes` (PDFs, CAD/GLB downloads, `runtime/toolchains/lbc3/sdk.tar.gz`, `runtime/third_party/sources/*.tar.xz`).
