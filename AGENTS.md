# AGENTS.md

Engineering contract for AI coding agents working in this repository. Keep it specific to this
project; generic coding knowledge does not belong here.

Companion files, to avoid duplication:
- `CLAUDE.md` — system technical reference (architecture details, config hierarchy, debugging, rosbags, diagnostics) and the Claude Code entry point.
- `CONTRIBUTING.md` — human contributor guide; the delivery workflow there matches this file.
- `docs/README.md` — full documentation index. Load on demand by area, not at startup.
- `docs/agents/` — agent tooling configs (issue tracker, triage labels, domain docs).

If rules ever disagree between these files, this file governs agent behavior.

## Project Snapshot

ROS Noetic `catkin` workspace (FSD HUAT autonomous racing). Source in `src/`; `build/`, `devel/`,
`log/` are generated — never edit or commit them.

Build tooling is `catkin_tools` (`catkin build`), **not `catkin_make`** — mixing them corrupts
the workspace. If a build behaves inexplicably, `catkin clean -y` and rebuild. Always
`source /opt/ros/noetic/setup.bash` first, and `source devel/setup.bash` after building.

## Repository Map

| Location | Role |
| --- | --- |
| `src/*_core/` | Pure algorithm packages — **no ROS dependencies** (PCL, Eigen only) |
| `src/*_ros/` | ROS wrappers: topics, services, params, per-package `config/` |
| `src/autodrive_msgs/` | Message definitions only (`HUAT_ConeDetections`, `HUAT_CarState`, `HUAT_PathLimits`, `HUAT_VehicleCmd`, `DiagnosticsHelper`) |
| `src/fsd_common/` | Shared constants, geometry, cone types, `topic_contract.hpp` |
| `src/fsd_launch/` | Mission/subsystem launch composition, `config/missions/`, `config/vehicles/` |
| `src/fsd_visualization/` | RViz config and visualization nodes |
| `src/ins/` | INS message compatibility bridge |
| `scripts/` | `ci/`, `validation/`, `dev/`, `vehicle/`, `benchmarks/`, `tools/` |
| `docs/` | Design docs, contracts, guides — indexed by `docs/README.md` |
| `perf_reports/` | Performance regression benchmarking and reporting |

Architectural hard rules (violations fail the `architecture-contract` CI job):
- `*_core` packages must not depend on ROS.
- `autodrive_msgs` contains message definitions only.
- New algorithm work goes into the matching `*_core` package with unit tests; `*_ros` wrappers
  stay thin.

## Build / Test / Lint

```bash
catkin build --no-status --summarize        # full build
catkin build <package>                      # single package
catkin run_tests <package> --no-status      # package tests
catkin_test_results build/<package>

# Single test binary / filtered case (after building with tests)
./build/<package>/test/test_<name> --gtest_filter="*Pattern*"

# Full-stack replay validation
roslaunch fsd_launch trackdrive.launch simulation:=true bag:=/path/to.bag
```

Style and lint are enforced by tooling — `.clang-format`, `.flake8`, `.clang-tidy`,
`.pre-commit-config.yaml` (clang-format, black, isort, flake8, bandit). Run
`pre-commit run --files <changed files>` before committing. Do not hand-apply style rules the
tools already own; do not reformat untouched code.

## Project Contracts

- **Topics & frames**: canonical names are defined in code —
  `src/fsd_common/include/fsd_common/topic_contract.hpp` (`world`, `base_link`, `velodyne`,
  `imu`; subsystem topics). Use the constants; legacy names are grandfathered, don't add new
  non-conforming ones. Naming draft: `docs/system_specifications/06_topic_frame_param_contract_v1_draft.md`.
- **Config layering** (later overrides earlier): `*_ros/config/<subsystem>_base.yaml` →
  `<subsystem>_<mode>.yaml` → `fsd_launch/config/missions/<mission>/…` →
  `fsd_launch/config/vehicles/<vehicle>/…` → `*.local.yaml` (gitignored). Change behavior via
  the right layer; don't fork base config when a mission/vehicle override exists.
- **PathLimits timestamps**: `HUAT_PathLimits` carries `header.stamp` (original sensor/LiDAR
  time) and `stamp` (planning publish time, for e2e latency). Always construct it with
  `FinalizePathLimitsMessage(msg, input_stamp, frame_id)` — see `planning_ros/contract_utils.hpp`.
- **Safety-critical surfaces**: control command paths, vehicle interface/CAN bridge, EBS,
  braking, command timeouts. Treat changes conservatively: targeted tests + replay validation,
  with explicit owner authorization and the existing safety acceptance requirements. A PR is optional.
- **Cone color semantics and perception/localization regression baselines** are guarded by
  dedicated CI + `scripts/ci/` scripts; don't loosen thresholds to make a run green.

## Validation Strategy

Match validation depth to change scope — no ritual re-runs, no skipped gates.

| Change | Minimum validation |
| --- | --- |
| `*_core` algorithm | Unit tests (`catkin run_tests <pkg>`); plus the covering script in `scripts/ci/` or `scripts/validation/` if one exists for that area |
| `*_ros` wrapper / launch | Build + `roslaunch <mission>.launch simulation:=true bag:=…` smoke |
| Config / params | Mission replay + the matching check script (e.g. `scripts/ci/verify_geometry_config.sh`) |
| Bug fix | A regression test that fails without the fix |
| Docs / agent specs | Self-review only — CI skips `docs/**` and `**.md` |

CI runs on push to `main` (code paths only): `architecture-contract` (full build + all tests +
topic/deprecation/perf-stats/runtime-smoke contract checks), `code-style`, `static-analysis`,
`code-coverage` (+ daily cron). `perception_color_semantics_ci` is a self-gate — it runs on push
and PR alike, but only when its own assets change (check scripts, thresholds, metrics evaluator).
The one genuine asymmetry: `localization_regression_ci` runs **only on PR or manual dispatch**
(its content is localization validation-tooling smoke tests, not bag replays). For direct-push
changes to `src/localization_*/**` or `perf_reports/scripts/**`, run the local counterparts
(`scripts/validation/run_fg_validation.sh`, `validate_localization_fg_mainline_replay.sh`) or
dispatch it with `gh workflow run localization-regression-ci.yaml` — don't open a PR just to
trigger CI.

Report verification honestly and at the right level: locally verified → CI verified →
replay/bag verified → on-vehicle verified. Never fabricate results, trim failure output, or
call something done that wasn't run.

## Delivery Workflow

For this personally maintained repository, `main` is the default delivery branch. Authorized
maintainers self-review and pass the applicable local/CI gates before pushing directly to `main`.
A PR is optional for review, coordination, or CI evidence; external or independent review is not a
workflow prerequisite. Existing GitHub protections must not be bypassed.

- Do not skip applicable compilation, tests, security scanning, architecture gates, or safety
  acceptance. Do not change the version, publish a release, or create a formal tag without explicit
  authorization. A clean build or CI run is not evidence of real-world validation.
- A PR, when used, must have passing applicable checks and no conflicts before merge.
- **Issues reserved for** problems that need sustained tracking — not for recording routine
  work. Manage via `gh` CLI per `docs/agents/issue-tracker.md`; labels per
  `docs/agents/triage-labels.md`.
- **Commits**: Conventional Commits — `<type>(<scope>): <description>` with `feat`, `fix`,
  `chore`, `docs`, `refactor`, `test`. One complete logical change per commit; no mechanical
  splitting. Push in batches of complete changes — every code push re-triggers CI.
- Run the applicable existing gates and self-review before a consolidated push. Push earlier
  only for required remote validation, blockers, or handoff, and record why. Do not skip gates.
- In an existing PR, consolidate related fixes and comment on material decisions, blockers,
  delivery evidence, and acceptance. Preserve required handoff, negative-test, and safety records.
- Prefer squash only where project policy permits it and audit or rollback history does not
  need to be preserved. Keep existing merge, issue, and shared-branch authorization rules.
- Don't create plan/report/log/handoff files for ordinary tasks. `docs/reports/` holds the
  historical audit and migration records; `docs/plans/` for genuine long-running initiatives.
  Link existing records instead of restating them.

## Autonomy Boundaries

Act autonomously inside the assigned task. Don't expand scope, bundle unrelated edits, or
"improve" adjacent code. Never fold pre-existing uncommitted changes or untracked files into
your commits without explicit confirmation — they may be the user's work in progress. Stop and
confirm with a human before:

- architecture decisions that cut across module boundaries or change public interfaces,
- destructive git operations (`reset --hard`, `push --force`, `branch -D`, `clean` on shared work),
- changes to CI workflows, branch protection, deployment, or vehicle startup scripts,
- new third-party dependencies,
- safety-critical changes beyond the explicitly authorized scope.

Delivery message: what actually changed, validation evidence (commands + results), remaining
risks and blockers — concise, no filler. Placeholder completion (TODO stubs, `test.skip`,
unimplemented branches presented as done) is a blocker, not a deliverable.

## OpenWiki

No generated `openwiki/` index and no refresh workflow are committed today. If one appears,
treat it as optional just-in-time context: source code and tests stay authoritative, and a
brief's unknowns are verification gaps, not requirements.
