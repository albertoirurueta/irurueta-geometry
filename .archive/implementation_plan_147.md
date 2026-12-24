# Implementation Plan

## Task summary

Make the build fail when the project version is a release and any dependency is a SNAPSHOT, because a published release
must not depend on artifacts that can change or disappear. Development (`-SNAPSHOT`) builds keep working with SNAPSHOT
dependencies.

Approach:

- Add `maven-enforcer-plugin` 3.7.0 (the latest version) with `requireReleaseDeps` and `onlyWhenRelease=true`, exactly
  as the issue proposes and as irurueta-numerical already does.
- Declare it as the **first** plugin of `<build><plugins>`. It runs at `validate`, the same phase as
  `groovy-maven-plugin`, and Maven runs same-phase plugins in POM order, so a rejected release fails before
  `build-info.properties` is rewritten.
- `-Dquality.skip=true` does not skip the rule: it protects releases and is not a code quality check.
- No workflow changes: `develop.yml`, `manual_develop.yml` and `master.yml` run `mvn clean ... install` and `mvn deploy`,
  which include `validate`.

Out of scope: replacing `irurueta-numerical` 1.8.0-SNAPSHOT. The issue says 1.8.0 is already released, but on 2026-12-24
it only has a GitHub release and tag: Maven Central returns 404 for it (latest there: 1.7.2). Until it is published, the
rule will correctly block the 1.7.0 release of this library.

Source: GitHub issue #147
Base branch: develop
Evidence: none

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "With the current `-SNAPSHOT` project version, the build passes, even with a SNAPSHOT dependency." | `mvn clean install` on the real POM | Task 1, Task 4.1 | cli |
| 2 | "With the project version set to `1.7.0` and a SNAPSHOT dependency, the build fails and names that dependency." | `mvn validate` on a scratch copy of the POM; output names `irurueta-numerical:jar:1.8.0-SNAPSHOT` | Task 1, Task 4.2 | cli |
| 3 | "With the project version set to `1.7.0` and only released dependencies, the build passes." | `mvn validate` on a scratch copy of the POM with `irurueta-numerical` 1.7.2 | Task 1, Task 4.3 | cli |
| 4 | "`CHANGELOG.md` and `CLAUDE.md` mention the rule." | review of the diff | Task 2, Task 3 | text |

Criterion 3 is checked at `validate`, the phase where the rule runs, and not with a full build: the sources need
`irurueta-numerical` 1.8.0 (`setSeed`, #139), which is not on Maven Central, so they do not compile against 1.7.2.

## Current code state

- `pom.xml`: version `1.7.0-SNAPSHOT`; `<build><plugins>` starts with the comment `<!-- unit tests plugins -->` followed
  by `maven-surefire-plugin`. There is no `maven-enforcer-plugin`. The only SNAPSHOT dependency is `irurueta-numerical`
  1.8.0-SNAPSHOT.
- `CHANGELOG.md`: Keep a Changelog; `## [Unreleased]` has a `### Changed` section with an entry about the code quality
  tools failing the build.
- `CLAUDE.md`: section `## Build and quality gates` lists the checks that fail the build.
- Unrelated uncommitted changes exist in `.secrets.baseline` and `docs/package-lock.json`: they belong to the user. Do
  not revert them or include them in any commit.
- The approach was prototyped on scratch copies of the POM: the three version combinations behaved as required.

## Implementation steps

### Group 1 — Parallelizable: yes (each task edits a different file)

- [x] Task 1. (implemented in `pom.xml`, no tests applicable; validated: `mvn clean test` passed (9337 tests), no classes changed so coverage and code quality do not apply, no license header needed) Add the enforcer rule to `pom.xml`, as the first entry of `<build><plugins>`, before
  `<!-- unit tests plugins -->`:
  ```xml
  <!-- fails the build of a release version that depends on SNAPSHOT versions -->
  <plugin>
      <groupId>org.apache.maven.plugins</groupId>
      <artifactId>maven-enforcer-plugin</artifactId>
      <version>3.7.0</version>
      <executions>
          <execution>
              <id>enforce-release-dependencies</id>
              <goals>
                  <goal>enforce</goal>
              </goals>
              <configuration>
                  <rules>
                      <requireReleaseDeps>
                          <onlyWhenRelease>true</onlyWhenRelease>
                          <message>A release version must not depend on SNAPSHOT versions.</message>
                      </requireReleaseDeps>
                  </rules>
              </configuration>
          </execution>
      </executions>
  </plugin>
  ```
- [x] Task 2. (implemented in `CHANGELOG.md`, no tests applicable; validated: `mvn clean test` passed (9337 tests), no classes changed so coverage and code quality do not apply, no license header needed) Add an entry to `CHANGELOG.md`, under `## [Unreleased]` → `### Changed`: the build of a release version now
  fails if it depends on SNAPSHOT versions (`maven-enforcer-plugin`), and development builds are not affected (#147)
- [x] Task 3. Add a bullet to `CLAUDE.md`, in `## Build and quality gates`: `maven-enforcer-plugin`
  (`requireReleaseDeps`) fails the build at `validate` when the project version is a release and any dependency,
  transitive ones included, is a SNAPSHOT; `-SNAPSHOT` builds are not affected and `-Dquality.skip=true` does not skip it — implemented (`CLAUDE.md`), no tests applicable; validated: `mvn clean test` passed (9337 tests), no classes changed so coverage and code quality do not apply, no license header needed.

### Group 2 — Parallelizable: no — both runs of Maven and the clean-up share the working tree

- [x] Task 4. (verified: all three cases behaved as required) Verify the acceptance criteria
  - [x] Task 4.1. (passed: 9337 tests, enforcer rule passed; build-info.properties restored) Run `mvn clean install` (through the `iru-gate-runner` agent): it must pass, then restore
    `src/main/resources/com/irurueta/geometry/build-info.properties` with `git checkout --`
  - [x] Task 4.2. (1.7.0 with SNAPSHOT dependency failed, naming com.irurueta:irurueta-numerical:jar:1.8.0-SNAPSHOT) In a scratch directory outside the repository, copy `pom.xml` with the project version set to `1.7.0`
    and run `mvn -B validate` there: it must fail and name `com.irurueta:irurueta-numerical:jar:1.8.0-SNAPSHOT`
  - [x] Task 4.3. (1.7.0 with irurueta-numerical 1.7.2 passed at validate) In the same scratch directory, also set `irurueta-numerical` to `1.7.2` and run `mvn -B validate`: it
    must pass
