# Implementation plan: fail release builds that depend on SNAPSHOT versions

## Task summary

Add a `maven-enforcer-plugin` rule to `pom.xml` so that a release version of the project fails to build when any
dependency is a SNAPSHOT, while `-SNAPSHOT` builds keep working. Record the rule in `CHANGELOG.md`.

The plugin configuration is the one proposed in the issue (same as `irurueta-numerical#74`).

Source: GitHub issue #36
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "With the current `-SNAPSHOT` project version, the build passes, even with a SNAPSHOT dependency." | Task 1.2 |
| 2 | "With the project version set to `1.9.0` and a SNAPSHOT dependency, the build fails and names that dependency." | Task 1.2 |
| 3 | "With the project version set to `1.9.0` and only released dependencies, the build passes." | Task 1.2 |
| 4 | "`CHANGELOG.md` mentions the rule." | Task 2 |

## Current code state

- `pom.xml`: single-module jar, version `1.9.0-SNAPSHOT`, no enforcer plugin. All dependencies are released
  versions. The default plugins are in `<build><plugins>`.
- `.github/workflows/develop.yml` and `master.yml` run Maven on the root POM, so no workflow change is needed.
- `CHANGELOG.md`: Keep a Changelog format with an empty `## [Unreleased]` section.
- No Maven wrapper; use `mvn` (3.9.16, JDK 21).

## Implementation steps

### Group 1 — Parallelizable: yes

- [x] Task 1. **Add the release-dependency enforcer rule** _(java)_ — `pom.xml`; no unit tests (build config only), coverage and Java quality checks not applicable (no Java classes changed); `mvn clean test` passed (990 tests); three scratch scenarios behaved as expected (pass / fail naming the dependency / pass).
  - [x] Task 1.1. In `pom.xml`, add to `<build><plugins>`:
    `org.apache.maven.plugins:maven-enforcer-plugin:3.7.0`, execution `enforce-release-dependencies`, goal
    `enforce`, rule `requireReleaseDeps` with `<onlyWhenRelease>true</onlyWhenRelease>` and message
    `A release version must not depend on SNAPSHOT versions.`, preceded by the comment
    `<!-- fails the build of a release version that depends on SNAPSHOT versions -->`.
  - [x] Task 1.2. Verify the three build scenarios with `mvn validate` on a copy of `pom.xml` in the session
    scratchpad (the repository's version stays `1.9.0-SNAPSHOT`): a dummy `1.0-SNAPSHOT` artifact installed in a
    scratch local repository (with `~/.m2/repository` as `maven.repo.local.tail`) gives the SNAPSHOT dependency.
    Expected: snapshot version + snapshot dependency passes; `1.9.0` + snapshot dependency fails and names it;
    `1.9.0` + released dependencies passes. No unit test is added: this is build configuration only.
- [x] Task 2. **Mention the rule in `CHANGELOG.md`** — `CHANGELOG.md`; documentation only, no tests, coverage or quality checks apply.
  - [x] Task 2.1. Under `## [Unreleased]`, add a `### Added` entry: release builds now fail if any dependency is
    a SNAPSHOT version.
