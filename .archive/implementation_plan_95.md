# Implementation Plan

## Task summary

Update the irurueta compile dependencies declared in `pom.xml`, as issue #95 requests:

- `irurueta-statistics` 1.4.1 → 1.4.2 (released on Maven Central)
- `irurueta-sorting` 1.4.1 → 1.4.2 (released on Maven Central)
- `irurueta-algebra` 1.5.0 → 1.7.0 (released on Maven Central)
- `irurueta-numerical` 1.7.2 → 1.9.0-SNAPSHOT. The ticket uses a snapshot because the 1.8.0 release couldn't be
  published (Maven Central limit reached).

When this plan was written (2026-12-14), `irurueta-numerical:1.9.0-SNAPSHOT` was **not published**. The Central
snapshots repository (`https://central.sonatype.com/repository/maven-snapshots/`) only has `1.7.0-SNAPSHOT` and
`1.8.0-SNAPSHOT`; the latest `1.8.0-SNAPSHOT` is build #14, published 2026-12-14 15:51 UTC. The `develop` branch of
irurueta-numerical is still at `1.8.0-SNAPSHOT`, and `1.8.0` isn't on Maven Central. The version to use is therefore
a decision for the user, who chose **`1.8.0-SNAPSHOT`** (already published, so the build passes now). Moving to
`1.9.0-SNAPSHOT` or a released version is left for a later ticket.

Approach chosen (no user decision needed):

- Consuming any SNAPSHOT needs a snapshot repository. `pom.xml` declares none, and the CI workflows (`develop.yml`,
  `master.yml`, `manual_develop.yml`) run plain `mvn` with no settings that add one. So `pom.xml` gets a
  `<repositories>` entry for the Central snapshots repository: snapshots enabled, releases disabled, so release
  artifacts still come only from Maven Central. This is a project-level change, which is better than a per-machine
  `settings.xml` because CI needs it too.
- Behaviour must not change. Algebra 1.7.0 only adds classes (`InPlaceLU`, `RobustPredicates`, `ToeplitzSolver`) and
  removes none, and numerical's class set is unchanged. Compatibility is still proved by the full build.
- The Antora pages that name the versions values were checked against (`pinhole-camera.adoc`, `estimators.adoc`,
  `conics-quadrics.adoc`, `point-line-plane-estimators.adoc`) record where those values came from, so they are left
  as they are.
- Out of scope: adopting algebra 1.7.0's new `RobustPredicates` in the Delaunay/Voronoi code. That is a possible
  follow-up ticket.
- Release caveat (for the next `/iru-release`, not this ticket): a release of irurueta-geometry that depends on a
  SNAPSHOT isn't reproducible, so numerical should be moved to a released version before releasing.

Source: GitHub issue #95
Base branch: develop
Evidence: none

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "irurueta-statistics: 1.4.2" | `mvn dependency:tree` shows the version; full build | Task 1.1, Task 3 | text |
| 2 | "irurueta-sorting: 1.4.2" | `mvn dependency:tree` shows the version; full build | Task 1.1, Task 3 | text |
| 3 | "irurueta-algebra: 1.7.0" | `mvn dependency:tree` shows the version; full build | Task 1.1, Task 3 | text |
| 4 | "irurueta-numerical: 1.9.0-SNAPSHOT (... snapshot version will be used)" — by user decision, 1.8.0-SNAPSHOT, since 1.9.0-SNAPSHOT is not published | `mvn dependency:tree` resolves it from the Central snapshots repository | Task 1.1, Task 1.2, Task 3 | text |
| 5 | derived: the existing unit tests and quality gates (Checkstyle, PMD, CPD, SpotBugs) still pass with the new dependencies | full `mvn clean install` | Task 3 | text |
| 6 | derived: the change is recorded in `CHANGELOG.md` under `[Unreleased]` → `### Changed` | review of the diff | Task 2 | none |

## Current code state

- `pom.xml` (lines 36-67): `<dependencies>` declares JUnit 5.13.4 (test) and the four irurueta artifacts (`compile`
  scope) with literal versions: statistics `1.4.1`, sorting `1.4.1`, algebra `1.5.0`, numerical `1.7.2`. Some of those
  lines have trailing whitespace after `</dependency>`; leave it unless the line is edited anyway. The project
  version is `1.7.0-SNAPSHOT`. There's no `<repositories>` element. `central-publishing-maven-plugin` deploys the
  project's own snapshots (around line 365), which doesn't affect resolving dependencies.
- `mvnsettings.xml` is only used by the `mvn deploy` steps (server credentials and GPG), never for resolving.
- `CHANGELOG.md`: Keep a Changelog. `## [Unreleased]` (line 8) already has a `### Changed` section (around line 52).
  Earlier bumps are worded like "Updated the `irurueta-numerical` compile dependency from 1.6.1 to 1.7.1." (lines 138
  and 144).
- Precedent: commit `fbc00af4` (algebra 1.5.0, numerical 1.7.2) changed only `pom.xml`; `.archive/implementation_plan_44.md`.
- Build: Maven 3.9 (no wrapper), Java 21. `mvn clean install` runs the tests and, at `verify`,
  Checkstyle/PMD/CPD/SpotBugs. It regenerates `src/main/resources/com/irurueta/geometry/build-info.properties`,
  which must not be committed.

## Implementation steps

### Group 1 — Parallelizable: yes (Task 1 edits only `pom.xml`, Task 2 only `CHANGELOG.md`)

- [x] Task 1. Update the irurueta dependency versions in `pom.xml` _(java)_
  - Note: pom.xml only; no tests needed; test-compile with -Dquality.skip=true passes; full gates deferred to Group 3.
  Decision (user, 2026-12-14): use `irurueta-numerical` **1.8.0-SNAPSHOT**, the snapshot already published (build #14,
  2026-12-14 15:51 UTC), so the build passes now. Moving to 1.9.0-SNAPSHOT or a release is left for a later ticket.
  - [x] Task 1.1. Set `irurueta-statistics` to `1.4.2`, `irurueta-sorting` to `1.4.2`, `irurueta-algebra` to
    `1.7.0` and `irurueta-numerical` to `1.8.0-SNAPSHOT`. Keep `compile` scope.
  - [x] Task 1.2. Add a `<repositories>` element after
    `</dependencies>` (before `<properties>`):
    ```xml
    <repositories>
        <!-- Maven Central snapshots, needed while irurueta-numerical is consumed as a SNAPSHOT (#95) -->
        <repository>
            <id>central-portal-snapshots</id>
            <name>Central Portal Snapshots</name>
            <url>https://central.sonatype.com/repository/maven-snapshots/</url>
            <releases>
                <enabled>false</enabled>
            </releases>
            <snapshots>
                <enabled>true</enabled>
            </snapshots>
        </repository>
    </repositories>
    ```
  - [x] Task 1.3. Check resolution with `mvn -q dependency:tree -Dincludes=com.irurueta -U` (`-U` forces a fresh
    snapshot lookup). All four artifacts must appear with the new versions. If the numerical snapshot can't be
    resolved, stop and report it as a blocker; don't fall back to another version silently.
- [x] Task 2. Record the change in `CHANGELOG.md` _(untagged: docs-only)_
  - [x] Task 2.1. Under `## [Unreleased]` → `### Changed`, append:
    `- Updated compile-scope dependencies: \`irurueta-statistics\` and \`irurueta-sorting\` from 1.4.1 to 1.4.2,
    \`irurueta-algebra\` from 1.5.0 to 1.7.0, and \`irurueta-numerical\` from 1.7.2 to 1.8.0-SNAPSHOT, resolved
    from the Maven Central snapshots repository (#95).`
    Wrap at about 120 columns like the surrounding entries.

### Group 2 — Parallelizable: yes (single task; depends on Group 1)

- [x] Task 3. Run the full build and quality gates _(java)_
  - [x] Task 3.1. Delegate a full `mvn clean install` (tests, Checkstyle, PMD, CPD, SpotBugs) to the
    `iru-gate-runner` agent, e.g. `Agent({description: "Full build with new dependencies", subagent_type:
    "iru-gate-runner", prompt: "Run mvn clean install in the repository root and report BUILD SUCCESS/FAILURE, test
    counts, failing tests and any quality-gate violations"})`. Any failure caused by an API or behaviour change in
    the new dependency versions is fixed in the affected class and its test, keeping public behaviour unchanged.
    If a fix changes behaviour, report it as a blocker instead.
  - [x] Task 3.2. Compare the compiler output for new deprecation warnings that point at `com.irurueta.algebra` or
    `com.irurueta.numerical` APIs, and list them in the progress note (don't fix them here unless trivial).
  - [x] Task 3.3. Restore the generated file:
    `git checkout -- src/main/resources/com/irurueta/geometry/build-info.properties`.
  - [x] Task 3.4. Report any missing or limited dependency features found (per `CLAUDE.md`), or "none".
  - Note: mvn clean install BUILD SUCCESS, 6451 tests, 0 failures; Checkstyle/PMD/CPD/SpotBugs clean; no deprecation warnings on algebra/numerical APIs; build-info.properties restored; no missing dependency features.
