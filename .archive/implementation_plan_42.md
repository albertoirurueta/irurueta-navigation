# Implementation Plan

## Task summary

Source: GitHub issue #42
Base branch: develop
Evidence: none

Create a `CLAUDE.md` at the root of the repository that tells Claude Code to consult the source code of the
`com.irurueta` dependencies and reuse their classes whenever possible instead of reimplementing them, in line with
albertoirurueta/irurueta-geometry#49.

Choices made without asking:

- **Scope limited to the issue**: a short library description plus the `## irurueta dependencies` section. Build, quality
  gate and coding convention sections, which `irurueta-geometry` also has, are not requested here.
- **No `CHANGELOG.md` nor Antora changes**: `CLAUDE.md` is contributor tooling and does not affect library users. The
  equivalent change in `irurueta-geometry` (commit `d59ddc88`) only touched `CLAUDE.md`.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "`CLAUDE.md` exists at the root of the repository and has a section about irurueta dependencies instructing to consult their source code and reuse existing classes whenever possible instead of reimplementing them." | manual: read `CLAUDE.md` | Task 1.1, Task 1.2 | none |
| 2 | "The section says when an own implementation is acceptable, that the reason must be justified in a comment/Javadoc, and that missing or limited dependency features must be reported to the user." | manual: read `CLAUDE.md` | Task 1.2 | none |
| 3 | "The section says the sources are available in Maven Central (and in the Central Portal snapshots repository for `SNAPSHOT` versions) and how to obtain them, with the GitHub repositories as a fallback." | run the documented Maven commands and check the `-sources.jar` files exist | Task 1.3, Task 2.1 | text |
| 4 | "The section lists the irurueta dependencies currently declared in `pom.xml` (`irurueta-algebra`, `irurueta-geometry`, `irurueta-numerical`, `irurueta-units`) and the transitive ones (`irurueta-statistics`, `irurueta-sorting`), with their scope and what each provides." | `mvn dependency:tree -Dincludes=com.irurueta` and class names looked up in the source jars | Task 1.4, Task 2.2 | text |

## Current code state

- Java 21 library, Maven single module (no wrapper), version `1.9.0-SNAPSHOT`. No `CLAUDE.md` exists on any branch and
  `.gitignore` does not exclude it.
- `pom.xml` declares, all with `compile` scope, `irurueta-numerical` 1.9.0-SNAPSHOT, `irurueta-geometry` 1.7.0-SNAPSHOT,
  `irurueta-units` 1.4.2 and `irurueta-algebra` 1.8.0-SNAPSHOT, plus the `central-portal-snapshots` repository.
- `irurueta-statistics` and `irurueta-sorting` (1.5.0-SNAPSHOT) are transitive with `compile` scope. The tests use
  `UniformRandomizer`, `GaussianRandomizer` and `NormalDist` from the former.
- Packages under `com.irurueta.navigation`: `frames` (and `frames.converters`), `geodesic`, `gnss`, `lateration`, `utils`.
- `CLAUDE.md` of `irurueta-geometry` has the reference wording for the section.

## Implementation steps

### Group 1 — Create `CLAUDE.md` (Parallelizable: yes)

- [x] Task 1. Create `CLAUDE.md` at the repository root, in English, with lines of at most 120 characters
  - [x] Task 1.1. Add the `# irurueta-navigation` title and a short description: Java 21 GNSS/INS library built with
    Maven, and its packages.
  - [x] Task 1.2. Add `## irurueta dependencies` with four rules: check the dependencies before writing any class,
    algorithm or utility; reuse what exists in main and test code (e.g. `Matrix`, `Point3D`, `Rotation3D`/`Quaternion`,
    `Distance`/`Speed`/`Angle`/`Time` and their converters); only write an own implementation when the dependency lacks
    it, does not fit or is measurably slower in a hot path, justified in a comment or Javadoc; report missing or limited
    dependency features to the user, naming the library.
  - [x] Task 1.3. Add `### Where to find their source code`: exact version in use (from `pom.xml`, or
    `mvn dependency:tree -Dincludes=com.irurueta` for transitive ones); Maven Central `-sources.jar` with
    `mvn dependency:sources -DincludeGroupIds=com.irurueta` or `mvn dependency:get`, and the `~/.m2` location; Central
    Portal snapshots repository for `SNAPSHOT` versions; GitHub repositories as a fallback.
  - [x] Task 1.4. Add `### Current dependencies`: the four declared and the two transitive libraries, their scope, a
    summary of what each provides, and the instruction to keep the list up to date. Do not duplicate versions.
  - Note: files touched: `CLAUDE.md` (new). No tests or coverage apply (Markdown only); no code-quality tool covers
    it. License header skipped (Markdown). Content verification against dependency sources is Group 2.

### Group 2 — Verify the content (Parallelizable: yes)

- [x] Task 2. Verify `CLAUDE.md` against the real dependencies, fixing any mismatch
  - [x] Task 2.1. Run the documented `dependency:sources` and `dependency:tree` commands and check that the six
    `-sources.jar` files exist in `~/.m2/repository/com/irurueta/`.
  - [x] Task 2.2. Check that every class and method named in `CLAUDE.md` exists in those source jars, that the listed
    dependencies and scopes match `dependency:tree`, and that no line exceeds 120 characters.
  - Note: ran `dependency:sources` and `dependency:tree` (BUILD SUCCESS); all six `-sources.jar` files exist, and
    `dependency:get` for sources works for a release and a `SNAPSHOT` into an empty local repository. Names, features,
    scopes, test usages and URLs in `CLAUDE.md` match; no line exceeds 120 characters; no changes to `CLAUDE.md` needed.
    No tests, coverage or code-quality tools apply (Markdown only); license header skipped.
