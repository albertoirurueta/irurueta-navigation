# Implementation Plan

## Task summary

Source: GitHub issue #41
Base branch: develop
Evidence: none

Apply the Java conventions of the coding skill (`.claude/skills/iru-java-code-one-task/reference/`) to the existing code:
member ordering by visibility, type inference, test method names, and a few small deviations. Then enforce them with
Checkstyle and document them in `CLAUDE.md`, as done in irurueta-geometry#50. The exact findings are in the body of the
issue: read it before each task (`gh issue view 41`).

Choices made without asking:

- **Ordering is strictly by visibility, and overloads are contiguous.** Geometry could not require both; here no overload
  group mixes visibilities, so both rules hold everywhere and both can be enforced.
- **Tests are only renamed.** Bodies are not split, merged or changed, except for `final` / `var` in local declarations and
  the position of listener callbacks.
- **Test names are checked on annotated methods, not on every package-private method**, unlike geometry. `setUp`, `setUpClass`
  and the helpers in `ReferencePositionFormulas` and `AllocationMeasurer` stay valid.
- **No Javadoc is added to tests.** It is out of scope in the issue, which prevails over the skill's general rule.
- **No `CHANGELOG.md` nor Antora changes**: nothing changes for library users, and no page mentions these conventions.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "Methods, constructors, fields and nested types are ordered by visibility in main and test code, and overloads are together." | Checkstyle ordering checks in `mvn verify` | Task 2, Task 3, Task 4, Task 5, Task 8, Task 9, Task 10, Task 11 | text |
| 2 | "Every local variable uses type inference except for the exceptions listed above." | review of the remaining explicitly typed locals | Task 2, Task 3, Task 4, Task 6, Task 7, Task 8, Task 9, Task 10, Task 13 | text |
| 3 | "Every test method follows `methodBeingTested_whenCondition_expectedResult`." | Checkstyle `TestMethodName` in `mvn verify` | Task 6, Task 7, Task 8, Task 9, Task 10, Task 11 | text |
| 4 | "The deviations listed in section 4 are fixed." | review of the diff against the issue | Task 2, Task 3, Task 4, Task 5, Task 6, Task 7, Task 8, Task 9, Task 10, Task 13 | text |
| 5 | "Checkstyle fails the build when member ordering, overload grouping or test names are not respected." | temporary violations make `mvn verify` fail, then they are reverted | Task 11 | text |
| 6 | "`CLAUDE.md` documents the conventions." | manual: read `CLAUDE.md` | Task 12 | none |
| 7 | "The public API is unchanged." | sorted `javap -protected` output compared with the baseline | Task 1, Task 13 | text |
| 8 | "The number of tests is unchanged, coverage does not drop, and `mvn clean install` passes (tests, Checkstyle, PMD, CPD and SpotBugs)." | `mvn clean install`, Surefire test count and JaCoCo coverage compared with the baseline | Task 1, Task 13 | text |

## Current code state

- Single-module Maven library (Java 21, JUnit 5, Mockito), no wrapper. Main code in `src/main/java/com/irurueta/navigation`:
  root, `frames`, `frames/converters`, `geodesic` (port of GeographicLib), `gnss`, `lateration`, `utils`. Tests mirror it
  in `src/test/java` (72 test classes, 1,059 test methods, 3 helper classes).
- Checkstyle, PMD, CPD and SpotBugs run at `verify` on main code only (`checkstyle.xml`, `suppressions.xml`,
  `pmd-ruleset.xml`, `cpd-exclusions.txt`, `spotbugs-exclude.xml`), and are skipped with `-Dquality.skip=true`. Checkstyle
  has `DeclarationOrder` and `InnerTypeLast`, but nothing for method visibility, overloads or method names.
- Findings: 32 methods out of order in main (all in `ECIorECEFFrame`) and 67 in 20 test classes; 35 split overloads in 12
  main files; 6 locals to infer in main and 24 in tests; 995 test methods to rename.
- Reference configuration in the sibling checkout: `../irurueta-geometry/checkstyle.xml`, `checkstyle-test.xml`, the
  `quality-checkstyle-test` execution in its `pom.xml`, and the "Coding conventions" section of its `CLAUDE.md`.

Lessons from the review of geometry's pull request:

- Moving accessors next to each other can create new CPD duplicates. Solve it by choosing another position inside the same
  visibility band (e.g. leave `hashCode()` right after `equals(Object)`), not by adding exclusions. Only if that is
  impossible, add one narrow line with its rationale to `cpd-exclusions.txt`.
- Placeholder names such as `setters_whenValid_gettersReturnSameValues` were rejected: the first part must be a real method.

Rules for every task:

- No changes in names, signatures or visibility of public and protected members, nor in behavior. Keep Javadoc, annotations
  and comments attached to the member they belong to when moving it.
- In `geodesic`, only move, infer and document. Do not restructure algorithms nor reformat code.
- Keep the explicit type for locals without initializer or set to `null`, array initializers, several variables in one
  declaration, required supertypes and right-hand sides that do not convey the type.
- Each Maven run regenerates `src/main/resources/com/irurueta/navigation/build-info.properties`: run `git checkout --` on it
  afterwards and never commit it. Never commit `.DS_Store` files.
- Run tests, coverage and quality tools through the `iru-gate-runner` agent, never inline.

## Implementation steps

### Group 1 — Baseline (Parallelizable: yes)

- [x] Task 1. Record the baseline before any change — measurement only, no source changes.
  - [x] Task 1.1. Run `mvn clean install` through `iru-gate-runner` and note in this line the number of tests, the JaCoCo line
    and branch coverage, and that the quality tools are clean. Result: build success; 1,077 tests run, 0 failures, 0 errors,
    0 skipped; line coverage 6806/6921 (98.34%), branch coverage 1456/1678 (86.77%); Checkstyle, PMD, CPD and SpotBugs
    clean (0 issues each).
  - [x] Task 1.2. Save outside the repository the `javap -protected` output of every class in `target/classes`, with the lines
    of each class sorted so that later reordering does not show up as a difference. Baseline:
    `/private/tmp/claude-501/s/526622309440/scratchpad/javap-baseline`; script (re-run as `javap-snapshot.sh target/classes <output-dir>`):
    `/private/tmp/claude-501/s/526622309440/scratchpad/javap-snapshot.sh`.

### Group 2 — Main code (Parallelizable: yes — disjoint packages)

Expected result of the group: the full suite passes, the four quality tools are clean, and no line is added to
`cpd-exclusions.txt` unless unavoidable.

- [x] Task 2. `frames` and `frames/converters` _(java)_ — implemented (7 files in `frames`, `NEDtoECEFFrameConverter`), no test changes; Group validated: `mvn clean install` 1,077 tests, 0 failures; Checkstyle/PMD/CPD/SpotBugs 0; line coverage 93.1-100% (branch below 80% in ECIorECEFFrame 77.3%, NEDFrame, NEDPosition and NEDVelocity 78.6%, pre-existing). Also moved the package-private `internalGetCoordinateTransformation`.
  - [x] Task 2.1. `ECIorECEFFrame`: move the package-private `internalSetCoordinateTransformation` and `setClazz` below all
    public and protected methods.
  - [x] Task 2.2. Place overloads together, next to the first one of the group: `CoordinateTransformation`
    (`ecefToEciMatrixFromTimeInterval`, `ecefToEciMatrixFromAngle`,
    `ecefToEciCoordinateTransformationMatrixFromTimeInterval`, `ecefToEciCoordinateTransformationMatrixFromAngle` and the 4
    equivalent `eciToEcef...`), `ECEFPosition` (`setX`, `setY`, `setZ`, `setCoordinates`), `ECEFVelocity` (`setVx`, `setVy`,
    `setVz`, `setCoordinates`), `NEDFrame` (`setPosition`, split in 3 places), `NEDPosition` and `NEDVelocity`
    (`setCoordinates`).
  - [x] Task 2.3. Use `final var other` for the casts in `equals` of `ECEFPosition`, `ECIorECEFFrame` (keep its
    `@SuppressWarnings`, if any) and `NEDFrame`. Keep `ECIorECEFFrame<?>` where the supertype is required.
  - [x] Task 2.4. Add `final` to the parameters of `ECEFPosition.equals` and `CoordinateTransformation.getMatrix`; to the
    local `other` in `NEDVelocity`, `NEDPosition` and `CoordinateTransformation`; and to `re` in
    `NEDtoECEFFrameConverter`. Remove the redundant `this.` in `m.copyFrom(this.matrix)` of `CoordinateTransformation`.
- [x] Task 3. `geodesic` _(java)_ — implemented in `Geodesic`, `GeodesicLine`, `PolygonArea`, `PolygonResult`, `Accumulator`; Group validated: `mvn clean install` 1,077 tests, 0 failures; Checkstyle/PMD/CPD/SpotBugs 0; line coverage 92.7-100% (branch below 80% in GeodesicLine 74.5% and PolygonArea 77.4%, pre-existing).
  - [x] Task 3.1. Place together the overloads of `Geodesic.direct` and `GeodesicLine.position`.
  - [x] Task 3.2. `Geodesic`: use `final var t` in the latitude swap, and add `final` to the locals that are never reassigned
    (`slam12`, `clam12`, `dnm`, and `somg1`, `comg1`, `somg2`, `comg2`, `somg12`, `comg12` in `lambda12`). Same for `u` in
    `Accumulator`. Add `final` to the parameter of `PolygonResult.setArea`.
  - [x] Task 3.3. Remove the 5 redundant `this.` in `PolygonArea` (`crossings`, `num`).
  - [x] Task 3.4. Add the missing Javadoc: in `Geodesic`, the nested types `Lambda12V`, `InverseStartV`, `LengthsV` and
    `InverseData` with their constructors, and the methods `a3f`, `c3f`, `c4f`, `a1m1f`, `c1f`, `c1pf`, `a2m1f`, `c2f`,
    `a3coeff`, `c3coeff`, `c4coeff`, `inverseInt`, `lengths`, `astroid`, `inverseStart` and `lambda12`; in `PolygonArea`,
    `transit` and `transitDirect`; in `GeodesicLine`, the protected constructor and `lineInit`. Convert the existing `//`
    descriptions of these members instead of duplicating them.
- [x] Task 4. `gnss` _(java)_ — implemented (main code only, no test changes needed); Group validated: `mvn clean install` 1,077 tests, 0 failures; Checkstyle/PMD/CPD/SpotBugs 0; line coverage 96.0-100% (branch below 80% in GNSSConfig 70.7%, GNSSKalmanConfig 65.4%, GNSSEstimation 72.2%, pre-existing).
  - [x] Task 4.1. Place overloads together: `GNSSEstimation` (`setPositionCoordinates`, `setVelocityCoordinates`,
    `setClockOffset`, `setClockDrift`), `GNSSKalmanConfig` (`setInitialPositionUncertainty`,
    `setInitialVelocityUncertainty`, `setInitialClockOffsetUncertainty`, `setInitialClockDriftUncertainty`,
    `setPseudoRangeSD`, `setRangeRateSD`) and `GNSSKalmanFilteredEstimator` (`setEpochInterval`).
  - [x] Task 4.2. Use `final var other` for the casts in `equals` of `GNSSConfig` and `GNSSEstimation`, and add `final` to the
    parameter of `GNSSConfig.equals`.
  - [x] Task 4.3. Add `final` to `numMeasurements` in `GNSSLeastSquaresPositionAndVelocityEstimator` and `covariance` in
    `GNSSKalmanInitializer`. Remove the 20 redundant `this.` in the constructor of the former.
- [x] Task 5. `lateration` and `utils` _(java)_ — implemented (12 files, no test changes); Group validated: `mvn clean install` 1,077 tests, 0 failures; Checkstyle/PMD/CPD/SpotBugs 0; line coverage 98.9-100%, branch 84.8-100%. The `Listener` classes are local to `solve()`.
  - [x] Task 5.1. Place together the overloads of `centers` and `radii` in `LaterationConversions`.
  - [x] Task 5.2. Add Javadoc to the nested `Listener` class of the 10 `{RANSAC,LMedS,MSAC,PROSAC,PROMedS}` 2D and 3D robust
    solvers.
  - [x] Task 5.3. Add `final` to `min` in `LocationUtils`.

### Group 3 — Tests (Parallelizable: yes — disjoint test files)

Each task applies the following to its files:

- Rename every test method that does not follow `methodBeingTested_whenCondition_expectedResult`, each part in
  `lowerCamelCase`. Read the body first, so that the name describes what it checks:
  - The first part is the production method exercised: `constructor` for constructors, `constants` for constant checks, and the
    setter for getter and setter tests (`setConfidence_whenValid_getConfidenceReturnsSameValue`).
  - The second part starts with `when`.
  - Names are unique within the class by adding a distinguishing condition, never a numeric suffix.
  - Names already compliant are not touched.
- Use `final var` for the inferable locals and add `final` to the locals and parameters listed.
- Move the `public` listener callbacks above the package-private methods, `setUp` included.
- Update comments that quote an old test name.

Expected result of the group: the number of tests and the coverage are the ones of Task 1.

- [x] Task 6. Tests of `frames` and `frames/converters` _(java)_ — Group validated: `mvn clean install` 1,077 tests, 0 failures; line 6806/6921, branch 1457/1678; Checkstyle/PMD/CPD/SpotBugs 0; 266 tests renamed. (17 test files in `frames` and `frames/converters`).
  - [x] Task 6.1. Rename the 216 tests of the 10 classes in `frames` and the 50 of the 7 classes in `frames/converters`,
    including the numbered ones of `FrameToLocalTangentPlaneTransformationConverterTest`.
  - [x] Task 6.2. Infer the locals of `ECEFPositionTest` (3), `NEDFrameTest` (2), `ECEFFrameTest` (2) and `ECIFrameTest` (1),
    and add `final` in `CoordinateTransformationTest` (2) and `NEDFrameTest` (1).
- [x] Task 7. Tests of the root package, `geodesic` and `utils` _(java)_ — Group validated (same run as Task 6); 127 tests renamed.
  - [x] Task 7.1. Rename the 17 tests of the 6 classes in the root package, the 104 of the 12 classes in `geodesic` and the 6
    of `LocationUtilsTest`.
  - [x] Task 7.2. Infer the locals of `GeodesicTest` (8) and `GeodesicDataTest` (1), and add `final` in `GeodesicTest` (4 locals
    and the parameter of `isNaN`) and `PolygonAreaTest` (6).
- [x] Task 8. Tests of `gnss` _(java)_ — Group validated (same run as Task 6); 214 tests renamed.
  - [x] Task 8.1. Rename the 214 tests of the 14 classes, including `setPositionCoordinatesWithDistances` in
    `GNSSMeasurementTest`.
  - [x] Task 8.2. Move the listener callbacks in `GNSSKalmanFilteredEstimatorTest` and
    `GNSSLeastSquaresPositionAndVelocityEstimatorTest`. Infer one local in `GNSSExceptionTest` and one in the latter, and
    add `final` in both estimator tests (1 and 2 locals).
- [x] Task 9. Tests of `lateration`: 2D solvers and `LaterationExceptionTest` _(java)_ — Group validated (same run as Task 6); 193 tests renamed.
  - [x] Task 9.1. Rename the tests of the `*Lateration2DSolverTest` classes and `LaterationExceptionTest`.
  - [x] Task 9.2. Move the listener callbacks in the 9 `*Lateration2DSolverTest` classes.
  - [x] Task 9.3. Infer the locals of `PROSACRobustLateration2DSolverTest` (2) and `PROMedSRobustLateration2DSolverTest` (1), and
    add `final` to the locals never reassigned (mostly `double error`) in the 5 method-specific robust solver tests and
    `HomogeneousLinearLeastSquaresLateration2DSolverTest`. Keep the `LaterationSolverListener<Point2D>` type of the mocks.
- [x] Task 10. Tests of `lateration`: 3D solvers and `LaterationConversionsTest` _(java)_ — Group validated (same run as Task 6); 195 tests renamed.
  - [x] Task 10.1. Rename the tests of the `*Lateration3DSolverTest` classes and the 3 pending ones in
    `LaterationConversionsTest`. Use the same names as in Task 9 for equivalent 2D and 3D tests where possible, following the same rules.
  - [x] Task 10.2. Move the listener callbacks in the 9 `*Lateration3DSolverTest` classes.
  - [x] Task 10.3. Infer the locals of `LMedSRobustLateration3DSolverTest` (1) and `PROMedSRobustLateration3DSolverTest` (1), and
    add `final` to the locals never reassigned in the 5 method-specific robust solver tests, and to the 2 parameters of the
    callbacks in `RANSACRobustLateration3DSolverTest`. Keep the `LaterationSolverListener<Point3D>` type of the mocks.

### Group 4 — Enforcement (Parallelizable: yes)

- [x] Task 11. Enforce the conventions with Checkstyle — `checkstyle.xml`, new `checkstyle-test.xml`,
  `pom.xml`. Temporary files (since deleted) proved MemberName, MethodName, the three visibility orders,
  OverloadMethodsDeclarationOrder, TestMethodName and TestMethodVisibility fail `mvn verify`. Group validated:
  `mvn clean install` 1,077 tests, 0 failures; line 6808/6921, branch 1457/1678; Checkstyle main and test, PMD, CPD and
  SpotBugs 0.
  - [x] Task 11.1. `checkstyle.xml`: add `MethodName`, `MemberName` (format `^(?!m[A-Z])[a-z][a-zA-Z0-9]*$`), the
    `MethodVisibilityOrder`, `ConstructorVisibilityOrder` and `NestedTypeVisibilityOrder` checks of geometry, and the stock
    `OverloadMethodsDeclarationOrder`. Adapt geometry's comments: here overloads are checked too.
  - [x] Task 11.2. Create `checkstyle-test.xml` with the same three visibility checks, `OverloadMethodsDeclarationOrder`,
    `TestMethodVisibility` from geometry, and the `TestMethodName` check given in the issue instead of geometry's
    `MethodName`. Add a message to it stating the expected pattern.
  - [x] Task 11.3. `pom.xml`: add the `quality-checkstyle-test` execution of geometry to `maven-checkstyle-plugin`, bound to
    `verify` and skipped with `quality.skip`. Main suppressions must not affect it.
  - [x] Task 11.4. Prove that each rule fails the build: introduce temporarily a public method after a private one, a split
    overload and a `testFoo` test, check that `mvn verify` reports each of them, and revert them. Then check that it passes.

### Group 5 — Documentation (Parallelizable: yes)

- [x] Task 12. Add a `## Coding conventions` section to `CLAUDE.md`, before `## irurueta dependencies`, with lines of at most 120
  characters
  - [x] Task 12.1. Cover: member ordering by visibility and contiguous overloads, in main and test code; `final var` and its
    exceptions; `final` parameters; no Hungarian notation; and test method names with the `constructor` and `constants`
    cases and one example.
  - [x] Task 12.2. State which ones Checkstyle enforces and in which file, matching what Task 11 configured, and that
    `-Dquality.skip=true` skips them.
  Note: added `## Coding conventions` to `CLAUDE.md`; documentation only, no tests, coverage or quality run.

### Group 6 — Final validation (Parallelizable: yes)

- [x] Task 13. Validate the whole change
  - [x] Task 13.1. Run `mvn clean install` through `iru-gate-runner`: everything passes, and the number of tests and the coverage
    are not below the baseline of Task 1.
  - [x] Task 13.2. Repeat Task 1.2 and compare: there must be no differences.
  - [x] Task 13.3. Review the diff of `src/main/java`: only moved members, `final`, `var`, removed `this.` and Javadoc. Check that
    the remaining explicitly typed locals in main and test code are covered by the exceptions.
  - [x] Task 13.4. Restore `build-info.properties` and check that no `.DS_Store` file is staged.
  Result: no source changes. `mvn clean install` passes: 1,077 tests, 0 failures, errors or skipped; line 6806/6921 and
  branch 1456/1678, equal to the baseline; Checkstyle main and test, PMD, CPD and SpotBugs 0. `javap -protected` output of
  the 119 classes is identical to the baseline. The `src/main/java` diff holds only the expected kinds of change; the
  remaining explicitly typed locals fall under the exceptions; no section 4 finding is left. `build-info.properties`
  restored; nothing staged (untracked `.DS_Store` files exist and are not ignored).
