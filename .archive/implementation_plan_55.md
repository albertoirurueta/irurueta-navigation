# Implementation Plan

## Task summary

Source: GitHub issue #55
Base branch: develop
Evidence: text; target: pr

Move `com.irurueta.navigation.geodesic.Constants` to the root package (`com.irurueta.navigation.Constants`), because
most of its users are in `frames` and `gnss` and depend on `geodesic` only to read a constant. No value changes.

Decisions taken by the user on the open questions of the issue:

1. Location: root package, `com.irurueta.navigation.Constants`.
2. `geodesic.Constants` is removed directly, without a deprecated copy (breaking, as the other 1.9.0 removals).
3. The four WGS84 constants without suffix are renamed in this change:

   | Old name | New name |
   |---|---|
   | `EARTH_ECCENTRICITY` | `EARTH_ECCENTRICITY_WGS84` |
   | `EARTH_GRAVITATIONAL_CONSTANT` | `EARTH_GRAVITATIONAL_CONSTANT_WGS84` |
   | `EARTH_SECOND_GRAVITATIONAL_CONSTANT` | `EARTH_SECOND_GRAVITATIONAL_CONSTANT_WGS84` |
   | `EARTH_ROTATION_RATE` | `EARTH_ROTATION_RATE_WGS84` |

4. The public constants with those names that `frames` and `gnss` classes re-declare (14 fields in 13 classes) are
   renamed in the same way. `SPEED_OF_LIGHT` and the already suffixed constants keep their names everywhere.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "The constants live in a class outside the `geodesic` package." | unit test `com.irurueta.navigation.ConstantsTest` | Task 1.1, Task 1.4 | text |
| 2 | "No class in `frames` or `gnss` imports anything from `geodesic` only to read a constant." | `git grep` finds no `geodesic.Constants` in `src` | Task 1.2, Task 1.5 | text |
| 3 | "Constant values are unchanged and all existing tests pass." | `ConstantsTest` with its literal values untouched; `mvn clean verify` | Task 1.4, Task 1.5 | text |
| 4 | "The Javadoc, `docs/` pages and `CHANGELOG.md` reflect the new location." | Javadoc build without broken links; review of the edited files | Task 1.3, Task 2, Task 3 | none |
| 5 | derived: the four constants and their 14 re-declarations carry the `_WGS84` suffix | `git grep` finds none of the old names in `src` | Task 1.1, Task 1.2, Task 1.5 | text |

## Current code state

- Single-module Maven library, Java 21, no wrapper (`mvn`). Checkstyle, PMD, CPD and SpotBugs run at `mvn verify`.
- `src/main/java/com/irurueta/navigation/geodesic/Constants.java`: `public final` class with eight
  `public static final double` constants and a private constructor.
- Main classes that import it, all of which re-declare the constants they use as their own public ones, e.g.
  `public static final double EARTH_ROTATION_RATE = Constants.EARTH_ROTATION_RATE;`:
  - `EARTH_ROTATION_RATE` (7): `frames/CoordinateTransformation`, `frames/converters/ECEFtoECIFrameConverter`,
    `frames/converters/ECItoECEFFrameConverter`, `gnss/GNSSKalmanEpochEstimator`,
    `gnss/GNSSLeastSquaresPositionAndVelocityEstimator`, `gnss/GNSSMeasurementsGenerator` and
    `gnss/SatelliteECEFPositionAndVelocityGenerator`.
  - `EARTH_ECCENTRICITY` (6): `ECEFtoNEDFrameConverter`, `ECEFtoNEDPositionConverter`,
    `ECEFtoNEDPositionVelocityConverter`, `NEDtoECEFFrameConverter`, `NEDtoECEFPositionConverter` and
    `NEDtoECEFPositionVelocityConverter`, in `frames/converters`.
  - `EARTH_GRAVITATIONAL_CONSTANT` (1): `gnss/SatelliteECEFPositionAndVelocityGenerator`.
- `geodesic/Geodesic.java` (`WGS84`) uses the class from the same package, without import.
- `geodesic/package-info.java:43` links to `geodesic.Constants`.
- Tests: `geodesic/ConstantsTest` checks the eight literal values; 19 test classes of `frames` and `gnss` import the
  class, and `geodesic/PolygonAreaTest` uses it from the same package. Some tests read the re-declared constants
  (`CoordinateTransformationTest`, `SatelliteECEFPositionAndVelocityGeneratorTest`...).
- Line length is limited to 120 by Checkstyle in main sources. Lines 157 and 158 of
  `SatelliteECEFPositionAndVelocityGenerator` are already 120 long and use `EARTH_ROTATION_RATE`, so they must be
  wrapped.
- No page in `docs/` names the class or its constants. `whats-new.adoc` is only written when releasing.
- Beware of names that contain the old ones: `FrameType.EARTH_CENTERED_*` is unrelated, and
  `EARTH_GRAVITATIONAL_CONSTANT` is not part of `EARTH_SECOND_GRAVITATIONAL_CONSTANT`. Match whole words.

## Implementation steps

### Group 1 — Parallelizable: yes

A single task: the move and the rename touch the same lines and the code only compiles once every use is updated.

- [x] Task 1. **Move `Constants` to the root package and add the `_WGS84` suffixes** _(java)_ — `mvn clean verify` passes (1797 tests, 0 failures); changed classes 93.1-100% line and 81.8-100% branch coverage (`Constants` has no executable code); no Checkstyle, PMD, CPD or SpotBugs issues; Javadoc builds; license headers compliant; both `git grep` checks find nothing.
  - [x] Task 1.1. `git mv` `geodesic/Constants.java` to `src/main/java/com/irurueta/navigation/Constants.java`, set
    `package com.irurueta.navigation;` and rename the four constants of the table above. Do not touch any value. Do not
    leave a class in `geodesic`.
  - [x] Task 1.2. In every main and test class that uses it, replace
    `import com.irurueta.navigation.geodesic.Constants;` by `import com.irurueta.navigation.Constants;`, placed in
    alphabetical order among the imports, and add the import to `geodesic/Geodesic.java` and
    `geodesic/PolygonAreaTest.java`. Rename every whole-word use of the four constants, the 14 re-declared fields
    included, e.g.:
    ```java
    public static final double EARTH_ROTATION_RATE_WGS84 = Constants.EARTH_ROTATION_RATE_WGS84;
    ```
    Wrap the lines that exceed 120 characters, in tests too, without changing the order of the floating point
    operations. No other change in these files.
  - [x] Task 1.3. In `geodesic/package-info.java`, remove the list item that links to `geodesic.Constants`. In the root
    `package-info.java`, mention that `{@link com.irurueta.navigation.Constants}` holds the constants (WGS84 ellipsoid,
    Earth rotation and gravitation, speed of light) shared by all the packages.
  - [x] Task 1.4. `git mv` `geodesic/ConstantsTest.java` to `src/test/java/com/irurueta/navigation/ConstantsTest.java`,
    with its package and the constant names updated and its literal values untouched.
  - [x] Task 1.5. Verify that these commands find nothing, and that `mvn clean verify` passes (run it through the
    `iru-gate-runner` agent):
    ```bash
    git grep -n 'geodesic\.Constants' -- src
    git grep -nwE 'EARTH_(ECCENTRICITY|GRAVITATIONAL_CONSTANT|SECOND_GRAVITATIONAL_CONSTANT|ROTATION_RATE)' -- src
    ```

### Group 2 — Parallelizable: yes

- [x] Task 2. **Record the breaking change in `CHANGELOG.md`** — entry added under `[Unreleased]` / `Changed`; documentation only, no tests or quality checks apply.
  - [x] Task 2.1. Under `## [Unreleased]`, `### Changed`, add an entry marked as breaking: `Constants` moved from
    `com.irurueta.navigation.geodesic` to `com.irurueta.navigation`, without a deprecated copy; the four renames; the
    classes whose public constants are renamed in the same way (listed per constant, as in "Current code state"); and
    that no value changes.
- [x] Task 3. **Update the documentation** — mention added to `docs/modules/ROOT/pages/index.adoc`; Antora build passes; 4 Mermaid diagrams pass the static and parse checks (render check skipped, puppeteer has no Chrome installed).
  - [x] Task 3.1. Run `/iru-update-docs` for the changes of this branch. Expected result: a short mention in
    `docs/modules/ROOT/pages/index.adoc`, next to the list of packages, that the constants shared by all of them are in
    `com.irurueta.navigation.Constants`. Do not edit `whats-new.adoc`.
