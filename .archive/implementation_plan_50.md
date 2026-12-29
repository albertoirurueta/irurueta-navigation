# Implementation Plan

## Task summary

Source: GitHub issue #50
Base branch: develop
Evidence: text; target: pr

Add builders to the classes that accept the same data in many forms (frames, GNSS classes and lateration solvers), keep a
small set of constructors and remove the rest: constructors in `src/main/java` go from 509 to 220 and the `create(...)`
overloads of `RobustLateration{2D,3D}Solver` from 76 to 4. Breaking changes are accepted and there is no deprecation period.
The lists of builder methods (section 2), kept constructors (section 3) and per-class counts (section 4) are in the body of
the issue: **read it before each task** (`gh issue view 50`).

Choices made without asking:

- **Builder methods store a deferred call to the setter** (a lambda), and `build()` runs the stored calls in a fixed order on
  an instance made with the no-argument constructor. The overloads of one method write the same field, so the last call wins,
  and an explicit `null` reaches the setter, which accepts or rejects it as it does today. Validation errors appear in
  `build()`, except for `coordinateTransformation`.
- **Standard deviations given without positions, circles or spheres make `build()` throw `IllegalArgumentException`.** No
  setter accepts them alone, and ignoring them would silently lose an input.
- **Settings that a robust method does not support** reach package-private setters in `RobustLaterationSolver` that do nothing,
  overridden by the public setters of the solvers that support them. It is the pattern of `setQualityScores` without adding
  public API or `instanceof` chains.
- **`coordinateTransformation(c)` validates and stores a copy of `c`, and each `build()` passes a new copy to the setter.** The
  frame setters keep the given reference, so without the copies `c` could become invalid between both calls, and two frames
  from one builder would share it. Document it in the Javadoc.
- **`positionAndVelocity(...)` replaces both the position and the velocity.** A later `position(...)` or `velocity(...)`
  replaces only its part.
- **In `GNSSConfig.Builder`, angles given as `double` are in degrees and say so in the name**, as in the existing setters:
  `satellitesInclinationDegrees(double)` and `satellitesInclination(Angle)`, `constellationLongitudeOffsetDegrees(double)` and
  `constellationLongitudeOffset(Angle)`, `maskAngleDegrees(double)` and `maskAngle(Angle)`. Frames take `double` angles in
  radians, so a common name would be ambiguous. The other properties overload one name.
- **The project version is not changed.** The release process decides the major version. The changelog marks the removals as
  breaking.

Open clarifications: none

## Acceptance criteria coverage

The issue lists tasks instead of acceptance criteria, so they are quoted or derived from it.

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "Add the lateration builders first and settle the shape there" | unit tests `*Lateration*SolverBuilderTest` | Task 2, Task 3, Task 4 | text |
| 2 | "Add the frame and GNSS builders." | unit tests `*FrameBuilderTest`, `GNSS*BuilderTest`, `ECEFPositionAndVelocityBuilderTest` | Task 5, Task 6, Task 7 | text |
| 3 | "an empty builder equals `()`; every overload reaches its getter; invalid values are rejected; the call order does not change the result; and, for the robust builders, each method returns its class and receives its specific settings" | the unit tests above | Task 2, Task 3, Task 4, Task 5, Task 6, Task 7 | text |
| 4 | "Remove the constructors and `create` overloads, and clean up the tests" | `javap` listing compared with section 3 of the issue: 220 constructors and 4 `create` | Task 8, Task 9, Task 10, Task 11, Task 12, Task 15 | text |
| 5 | "Before deleting a block that checks `IllegalArgumentException`, make sure a setter or builder test covers the same rule." | unit tests; the rule-to-test list in the progress note of each removal task | Task 8, Task 9, Task 10, Task 11, Task 12 | text |
| 6 | "Update the examples in `README.md`, `frames.adoc`, `gnss.adoc` and `lateration.adoc`." | search for removed signatures, Antora build | Task 14 | none |
| 7 | "Add the builder rule to `CLAUDE.md`" | manual: read `CLAUDE.md` | Task 13 | none |
| 8 | "Changelog: list the removed constructors and what replaces them." | manual: read `CHANGELOG.md` | Task 13 | none |
| 9 | derived: `mvn clean install` passes (tests, Checkstyle, PMD, CPD and SpotBugs) and the coverage of the changed classes does not drop | `mvn clean install` and JaCoCo compared with the baseline | Task 1, Task 15 | text |

## Current code state

- Single-module Maven library (Java 21, JUnit 5, Mockito, no wrapper). Main code in
  `src/main/java/com/irurueta/navigation/{frames,gnss,lateration}`, tests mirrored in `src/test/java`.
- `mvn verify` fails on Checkstyle (`checkstyle.xml`, `checkstyle-test.xml`), PMD, CPD (100 tokens, exceptions in
  `cpd-exclusions.txt`) and SpotBugs. `-Dquality.skip=true` skips them.
- `lateration` has two unrelated hierarchies:
  - `LaterationSolver` ← `HomogeneousLinearLeastSquaresLaterationSolver`, `InhomogeneousLinearLeastSquaresLaterationSolver`
    and `NonLinearLeastSquaresLaterationSolver` ← their 2D and 3D classes.
  - `RobustLaterationSolver` ← `RobustLateration{2D,3D}Solver` ← RANSAC, LMedS, MSAC, PROSAC and PROMedS classes.
- All solver setters throw the checked `LockedException`. `setPositionsAndDistances`, `setCircles` and `setSpheres` reject
  `null`, different lengths and fewer elements than the minimum. Standard deviations are only set together with them.
- `setThreshold` is only in RANSAC, MSAC and PROSAC; `setStopThreshold` in LMedS and PROMedS;
  `setComputeAndKeepInliersEnabled` and `setComputeAndKeepResidualsEnabled` in RANSAC and PROSAC. `setQualityScores` is in
  `RobustLaterationSolver`, where it does nothing, and is overridden in PROSAC and PROMedS.
- `frames`: `ECIorECEFFrame<T>` ← `ECEFFrame` and `ECIFrame`; `NEDFrame` is separate. `setCoordinateTransformation` checks
  the static `isValidCoordinateTransformation(c)` and keeps the reference.
- `gnss`: `ECEFPositionAndVelocity`, `GNSSEstimation`, `GNSSMeasurement` and `GNSSConfig` are values with setters that throw no
  checked exception. The setters of `GNSSKalmanFilteredEstimator` and `GNSSLeastSquaresPositionAndVelocityEstimator` throw
  `LockedException`.
- In main code, removed constructors are only used by other removed constructors, by the `create` overloads and by
  `GNSSLeastSquaresPositionAndVelocityEstimator.initializePriorPositionAndVelocityIfNeeded()`.
- Precedent: `.archive/implementation_plan_41.md` (same packages, baseline first, final validation).

### Shape of the builders

Settled in Group 2 and followed by the rest. Names of package-private members may change if there is a better reason.

```java
// package-private, one in lateration and one in gnss
@FunctionalInterface
interface BuilderSetting<S> {
    void applyTo(S instance) throws LockedException;
}

// nested in LaterationSolver
public abstract static class Builder<P extends Point<?>, S extends LaterationSolver<P>, B extends Builder<P, S, B>> {
    private BuilderSetting<S> samples;
    private BuilderSetting<S> listener;

    Builder() { }                                  // package-private: not meant to be extended by users

    public B positionsAndDistances(final P[] positions, final double[] distances) {
        samples = solver -> solver.setPositionsAndDistances(positions, distances);
        return self();
    }

    public S build() { ... }                       // create(), then the settings in a fixed order

    abstract B self();
    abstract S create();
}

// in each concrete class
public static Builder builder() { return new Builder(); }

public static final class Builder extends LaterationSolver.Builder<Point2D, ThisSolver, Builder> { ... }
```

- `build()` catches `LockedException` with the usual `// never happens` and does not declare it.
- `build()` can be called more than once and each call returns a new instance.
- The Javadoc of `build()` lists the exceptions of the setters. The Javadoc of the frame, `ECEFPositionAndVelocity`,
  `GNSSEstimation` and `GNSSMeasurement` builders says they are for configuration code, and that loops that create or refill
  instances for each sample should use the setters or the full constructor.

### Rules for every task

- Follow `CLAUDE.md`: visibility order, contiguous overloads, `final` and `var`, no Hungarian notation, test names
  `methodBeingTested_whenCondition_expectedResult` whose first part is a real method (`build`, `builder`, `position`...).
- Complete Javadoc on every new public and protected member, and the license header on every new file.
- Do not change the behavior of existing setters nor the kept constructors. Leave the `internalSet...` helpers as they are,
  including the public `NonLinearLeastSquaresLateration3DSolver.internalSetSpheres`.
- Tests of builders go in a new class per builder, `<Class>BuilderTest`, so that Groups 4 and 5 do not conflict with them.
- Solver classes have no `equals`: compare them through all their getters.
- If CPD reports a new duplicate, share the code when it is reasonable; otherwise add one narrow line with its rationale to
  `cpd-exclusions.txt`. Do it in the validation of the group, since several tasks may touch that file.
- Do not add the untracked `.DS_Store` files to any commit.
- Run tests and gates through the `iru-gate-runner` agent.

## Implementation steps

### Group 1 — Baseline (Parallelizable: yes)

- [x] Task 1. Record the baseline before any change, without changing sources
  - [x] Task 1.1. Run `mvn clean install` and record the number of tests, the violations and the JaCoCo line and branch
    coverage of `frames`, `gnss` and `lateration` in the progress note
  - [x] Task 1.2. Save outside the repository the sorted `javap -protected` output of all main classes, and count constructors and
    `create` methods (the issue counts 509 and 76). Record the counting method, which Task 15 repeats

  **Progress note (baseline at 86973e31, no source changes):**
  - `mvn clean install`: BUILD SUCCESS, 1077 tests, 0 failures, 0 errors, 0 skipped; Checkstyle 0, PMD 0, SpotBugs 0, CPD passed.
  - JaCoCo (subpackages included), lines / branches: `frames` 97.57% (1649/1690) / 80.23% (138/172); `gnss` 98.70%
    (2045/2072) / 79.48% (275/346); `lateration` 99.49% (1767/1776) / 97.36% (553/568); whole library 98.34% / 86.77%.
  - Counting method, for Task 15 (artifacts in `/private/tmp/claude-501/s/107661198931/scratchpad/issue50-baseline/`):
    - `python3 -I /private/tmp/claude-501/s/107661198931/scratchpad/issue50-baseline/count_api.py <repo> <new-out-dir>` after a build: `javap -protected` of every class in
      `target/classes`, sorted members in `javap-protected.txt` (diff it against the baseline one), counts in `counts.txt`,
      builder constructors (`*Builder` classes) apart. Baseline: **503** constructors, **76** `create`.
    - `java /private/tmp/claude-501/s/107661198931/scratchpad/issue50-baseline/CountDecls.java <absolute src/main/java>`: declarations in source, any visibility. Baseline: **513**
      constructors, **76** `create` (`counts-source.txt`).
    - The issue's 509 is not reproduced exactly by either (javap counts implicit default constructors and omits private and
      package-private ones). The per-class counts of the issue's section 4 match and `create` is 76, so Task 15 should check
      the delta: the issue removes **289** constructors, i.e. expected 503 - 289 = **214** (javap) or 513 - 289 = **224**
      (source, if both package-private `ECIorECEFFrame` constructors stay), builders excluded, plus 4 `create`.
    - Also saved: `jacoco.xml`, `jacoco.csv`, `coverage.txt`, `javap-classes.txt`, `mvn-clean-install.log`.

### Group 2 — Lateration builders (Parallelizable: no — Task 3 extends the builder of Task 2, and Task 4 uses its `BuilderSetting`)

- [x] Task 2. Builders of the linear solvers _(java)_
  - [x] Task 2.1. Add the package-private `lateration/BuilderSetting.java`
  - [x] Task 2.2. Add the abstract `LaterationSolver.Builder` with `positionsAndDistances`, `listener` and `build()`. Order: samples,
    listener
  - [x] Task 2.3. Add `builder()` and `Builder` to `HomogeneousLinearLeastSquaresLateration2DSolver` and
    `InhomogeneousLinearLeastSquaresLateration2DSolver` with `circles(Circle[])`, and to their 3D classes with
    `spheres(Sphere[])`. They write the same field as `positionsAndDistances`
  - [x] Task 2.4. Add the four `...BuilderTest` classes: empty builder; each method reaches its getter; `null`, different lengths and
    too few elements throw `IllegalArgumentException` in `build()`; the last of `circles` and `positionsAndDistances` wins, both
    ways; call order does not matter; two `build()` calls return different instances; a built solver solves

  **Progress note:** `BuilderSetting`, `LaterationSolver.Builder` and builders of the four linear solvers; 64 tests in four `*LinearLeastSquaresLateration{2D,3D}SolverBuilderTest`. Concrete builders 100% covered; in `LaterationSolver.Builder` only the `// never happens` catch is missed. No Checkstyle/PMD/CPD/SpotBugs violations.
- [x] Task 3. Builders of the non-linear solvers _(java)_
  - [x] Task 3.1. Add the abstract `NonLinearLeastSquaresLaterationSolver.Builder`, which extends `LaterationSolver.Builder` and adds
    `distanceStandardDeviations(double[])` and `initialPosition(P)`. `build()` makes a single call:
    `setPositionsDistancesAndStandardDeviations` (or `setCirclesAndStandardDeviations`, `setSpheresAndStandardDeviations`) when
    standard deviations were given, else the setter without them. Standard deviations without samples throw
    `IllegalArgumentException`. An explicit `null` counts as given and is rejected
  - [x] Task 3.2. Add `builder()` and `Builder` to `NonLinearLeastSquaresLateration2DSolver` (`circles`) and
    `NonLinearLeastSquaresLateration3DSolver` (`spheres`)
  - [x] Task 3.3. Add their `...BuilderTest` classes: the cases of Task 2.4, plus standard deviations before and after positions and
    circles or spheres, default standard deviations when absent, wrong length, `null`, without samples, and `initialPosition`

  **Progress note:** `NonLinearLeastSquaresLaterationSolver.Builder` and builders of the 2D and 3D solvers; 60 tests in two `NonLinearLeastSquaresLateration{2D,3D}SolverBuilderTest`. New code fully covered. No quality violations.
- [x] Task 4. Builders of the robust solvers _(java)_
  - [x] Task 4.1. In `RobustLaterationSolver`, add package-private setters that do nothing: `setThreshold(double)`,
    `setStopThreshold(double)`, `setComputeAndKeepInliersEnabled(boolean)` and `setComputeAndKeepResidualsEnabled(boolean)`,
    declaring `LockedException`. Add `@Override` to the public ones of the subclasses
  - [x] Task 4.2. Add the abstract `RobustLaterationSolver.Builder` with the methods of the issue. Fixed order: samples with
    standard deviations, `qualityScores`, `initialPosition`, `linearSolverUsed`, `homogeneousLinearSolverUsed`,
    `preliminarySolutionRefined`, `preliminarySubsetSize`, `confidence`, `maxIterations`, `progressDelta`, `resultRefined`,
    `covarianceKept`, `threshold`, `stopThreshold`, `computeAndKeepInliers`, `computeAndKeepResiduals`, `listener`. The Javadoc of
    each specific setting names the methods that use it and says that the others ignore it, without validating it
  - [x] Task 4.3. Add `builder(RobustEstimatorMethod)` and `Builder` to `RobustLateration2DSolver` (`circles`) and
    `RobustLateration3DSolver` (`spheres`). `create()` of the builder uses `RobustLateration{2D,3D}Solver.create(method)`
  - [x] Task 4.4. Add `RobustLateration2DSolverBuilderTest` and `RobustLateration3DSolverBuilderTest`. For each of the five methods:
    returned class and `getMethod()`; empty builder equals `create(method)`; every common setting reaches its getter; its specific
    settings reach their getters and the others are ignored, even with invalid values. Also the cases of Task 3.3, invalid values
    of every validated setting, call order and a built solver that solves

  **Progress note:** `RobustLaterationSolver.Builder` (settings kept in an `EnumMap` whose enum order is the fixed order), builders of the 2D and 3D solvers, no-op package-private setters and `@Override` on the ten subclasses; 398 tests in `RobustLateration{2D,3D}SolverBuilderTest`. Concrete builders 100% covered; in the base builder only the `// never happens` catch is missed. No quality violations.

  Group validation: `mvn clean install` succeeds with 1599 tests, 0 violations; `lateration` lines 99.43% (baseline 99.49%, the drop is the new `// never happens` catches), branches 98.12% (baseline 97.36%). One earlier run had a single failure in `FrameToLocalTangentPlaneTransformationConverterTest.convert_whenNedFrameNedReferenceAndTransformationOutput_returnsAppliedTransformation` (untouched code, random input; passed in the two later runs). Javadoc build passes; license headers compliant.

### Group 3 — Frame and GNSS builders (Parallelizable: yes — disjoint files)

- [x] Task 5. Builders of the frames _(java)_
  - [x] Task 5.1. Add the abstract `ECIorECEFFrame.Builder` with `position(double, double, double)`,
    `position(Distance, Distance, Distance)`, `position(Point3D)`, `velocity(double, double, double)`,
    `velocity(Speed, Speed, Speed)`, `coordinateTransformation(CoordinateTransformation)` and `build()`. The stored calls are
    `java.util.function.Consumer`. Only `coordinateTransformation` declares `InvalidSourceAndDestinationFrameTypeException`,
    checked with the `isValidCoordinateTransformation` of the concrete frame
  - [x] Task 5.2. Add `builder()` and `Builder` to `ECIFrame`, and to `ECEFFrame` with `position(ECEFPosition)`,
    `velocity(ECEFVelocity)` and `positionAndVelocity(ECEFPositionAndVelocity)`
  - [x] Task 5.3. Add `builder()` and `Builder` to `NEDFrame`: `position` with the five forms of `setPosition`, `velocity` with three
    `double`, three `Speed` or `NEDVelocity`, and `coordinateTransformation`
  - [x] Task 5.4. Add `ECEFFrameBuilderTest`, `ECIFrameBuilderTest` and `NEDFrameBuilderTest`: empty builder equals `()` with `equals`;
    every overload; last call wins, including `positionAndVelocity` before and after `position` and `velocity`; invalid
    transformation rejected in `coordinateTransformation`; changing `c` after the call does not affect the frame; two frames of one
    builder do not share it; call order

  **Progress note:** `ECIorECEFFrame.Builder`, `ECEFFrame.Builder`, `ECIFrame.Builder`, `NEDFrame.Builder` and three `*FrameBuilderTest`. New code covered except the `// never happens` catches. No quality violations.
- [x] Task 6. Builders of `ECEFPositionAndVelocity`, `GNSSEstimation` and `GNSSMeasurement` _(java)_
  - [x] Task 6.1. `ECEFPositionAndVelocity.Builder`: `position` with three `double`, three `Distance`, `Point3D` or `ECEFPosition`;
    `velocity` with three `double`, three `Speed` or `ECEFVelocity`
  - [x] Task 6.2. `GNSSEstimation.Builder`: the same `position` and `velocity`, `positionAndVelocity(ECEFPositionAndVelocity)`,
    `clockOffset(double)`, `clockOffset(Distance)`, `clockDrift(double)` and `clockDrift(Speed)`
  - [x] Task 6.3. `GNSSMeasurement.Builder`: the same `position`, `velocity` and `positionAndVelocity`, `pseudoRange(double)`,
    `pseudoRange(Distance)`, `pseudoRate(double)` and `pseudoRate(Speed)`
  - [x] Task 6.4. Add their `...BuilderTest` classes with the cases of Task 5.4 that apply

  **Progress note:** builders of `ECEFPositionAndVelocity`, `GNSSEstimation`, `GNSSMeasurement` and three `...BuilderTest`; builders 100% covered. Two lines added to `cpd-exclusions.txt` for the builders of these value classes. No quality violations.
- [x] Task 7. Builders of `GNSSConfig` and the GNSS estimators _(java)_
  - [x] Task 7.1. Add the package-private `gnss/BuilderSetting.java`, used by the two estimators
  - [x] Task 7.2. `GNSSConfig.Builder`: `epochInterval`, `initialEstimatedEcefPosition` (three `double`, three `Distance`,
    `ECEFPosition` or `Point3D`), `numberOfSatellites`, `orbitalRadiusOfSatellites`, the three angles named as in the Task summary,
    `constellationTimingOffset`, `sisErrorSD`, `zenithIonosphereErrorSD`, `zenithTroposphereErrorSD`, `codeTrackingErrorSD`,
    `rangeRateTrackingErrorSD`, `initialReceiverClockOffset` and `initialReceiverClockDrift`, each with its primitive and its unit
    type
  - [x] Task 7.3. `GNSSKalmanFilteredEstimator.Builder`: `config`, `epochInterval(double)`, `epochInterval(Time)` and `listener`
  - [x] Task 7.4. `GNSSLeastSquaresPositionAndVelocityEstimator.Builder`: `measurements`, `priorPositionAndVelocity`,
    `priorEstimation`, `convergenceThreshold` and `listener`. The two prior methods write the same field
  - [x] Task 7.5. Add their `...BuilderTest` classes: empty builder, every overload, last call wins, every invalid value that the setters
    reject, and call order

  **Progress note:** `gnss/BuilderSetting`, builders of `GNSSConfig` (settings in an `EnumMap` whose enum order is the fixed order) and both estimators, and three `...BuilderTest`; only the `// never happens` catches are missed. No quality violations.

  Group validation: `mvn clean install` succeeds with 1797 tests, 0 Checkstyle/PMD/CPD/SpotBugs violations. Lines/branches: `frames` 97.56% / 81.91% (baseline 97.57% / 80.23%, the line drop is the new `// never happens` catches), `gnss` 98.82% / 82.11% (baseline 98.70% / 79.48%). No new Javadoc warnings in the changed files.

### Group 4 — Remove lateration constructors (Parallelizable: no — Task 10 needs the subclasses of Tasks 8 and 9 without the removed constructors)

In every task, keep only the constructors in section 3 of the issue. In `constructor_when...` tests delete the blocks of the removed
constructors and keep the others; rename the test if its name no longer fits. Before deleting a block that checks an exception, find
the setter or builder test that covers the same rule, or add it, and list each rule with its test in the progress note. Rewrite the
setup of the other tests with a kept constructor, setters or the builder.

- [x] Task 8. 2D solvers _(java)_
  - [x] Task 8.1. `RobustLateration2DSolver`: keep 4 constructors, `create()` and `create(RobustEstimatorMethod)`. The five robust
    2D classes keep 4 each
  - [x] Task 8.2. `NonLinearLeastSquaresLateration2DSolver` and the two linear 2D classes keep 4 each
  - [x] Task 8.3. Clean up their tests. Reduce `create_whenMethodProvidedOrDefaulted_returnsSolverOfExpectedMethod` of
    `RobustLateration2DSolverTest` to the default method and the five explicit ones

  **Progress note:** The nine 2D classes keep 4 constructors each; 76 constructors and 36
  `create` overloads removed (`create()` and `create(RobustEstimatorMethod)` kept). No test added, removed or renamed (1797).
  Exception rules of the deleted test blocks and their tests (`<X>` is the 2D class, the test is `<X>Test`):
  - null, mismatched or too few positions and distances: `<X>Test#setPositionsAndDistances_whenValid_gettersReturnSameValues` (all eight)
  - null or too few circles: `<X>Test#setCircles_whenValid_getCirclesReturnsEquivalentCircles` (all eight)
  - null, mismatched or too few circles with standard deviations:
    `<X>Test#setCirclesAndStandardDeviations_whenValid_gettersReturnEquivalentValues` (non-linear and the five robust classes)
  - null, mismatched or too few standard deviations with positions and distances:
    `<X>Test#setPositionsDistancesAndStandardDeviations_whenValid_gettersReturnSameValues` (non-linear and the five robust classes;
    assertions added for the non-linear one, which only called `setPositionsAndDistances`)
  - null or too few quality scores: `{PROSAC,PROMedS}RobustLateration2DSolverTest#setQualityScores_whenValid_getQualityScoresReturnsSameValue`
    (assertions added, also for `isReady`) and `RobustLateration2DSolverBuilderTest#build_whenQualityScoresAreNull_...` /
    `#build_whenTooFewQualityScores_...`
  - `create` overloads: their test had no exception checks

  One line added to `cpd-exclusions.txt` (homogeneous linear and non-linear 2D solvers).

- [x] Task 9. 3D solvers _(java)_
  - [x] Task 9.1. The same as Task 8.1 in the 3D classes
  - [x] Task 9.2. The same as Task 8.2 in the 3D classes
  - [x] Task 9.3. The same as Task 8.3 in the 3D tests

  **Progress note:** The nine 3D classes keep 4 constructors each; 76 constructors and 36
  `create` overloads removed (`create()` and `create(RobustEstimatorMethod)` kept). Files: the nine `*3DSolver` classes, their nine
  `*3DSolverTest` classes and `cpd-exclusions.txt`. No test added, removed or renamed (1797). Exception rules of the deleted test
  blocks and their tests (`<X>` is the 3D class, the test is `<X>Test`):
  - null, mismatched or too few positions and distances: `<X>Test#setPositionsAndDistances_whenValid_gettersReturnSameValues` (all eight)
  - null or too few spheres: `<X>Test#setSpheres_whenValid_getSpheresReturnsEquivalentSpheres` (all eight)
  - null, mismatched or too few spheres with standard deviations:
    `<X>Test#setSpheresAndStandardDeviations_whenValid_gettersReturnEquivalentValues` (non-linear and the five robust classes)
  - null, mismatched or too few standard deviations with positions and distances:
    `<X>Test#setPositionsDistancesAndStandardDeviations_whenValid_gettersReturnSameValues` (non-linear and the five robust classes;
    assertions added for the non-linear one, which only called `setPositionsAndDistances`)
  - null or too few quality scores: `{PROSAC,PROMedS}RobustLateration3DSolverTest#setQualityScores_whenValid_getQualityScoresReturnsSameValue`
    (assertions added, also for `isReady`) and `RobustLateration3DSolverBuilderTest#build_whenQualityScoresAreNull_...` /
    `#build_whenTooFewQualityScores_...`
  - `create` overloads: their test had no exception checks

  One line added to `cpd-exclusions.txt` (homogeneous linear and non-linear 3D solvers). `mvn clean verify` passed; one earlier run
  had a flaky failure in `FrameToLocalTangentPlaneTransformationConverterTest`, unrelated to this task.

- [x] Task 10. Abstract bases _(java)_
  - [x] Task 10.1. `RobustLaterationSolver` (6 → 4) and `NonLinearLeastSquaresLaterationSolver` (12 → 4). `LaterationSolver` and the
    two linear bases already have the 4 kept
  - [x] Task 10.2. Review the comments and lines of `cpd-exclusions.txt` about lateration constructors, and remove the lines that are no
    longer needed

  **Progress note:** `RobustLaterationSolver` (6 -> 4) and
  `NonLinearLeastSquaresLaterationSolver` (12 -> 4) keep `()`, `(listener)`, `(positions, distances)` and
  `(positions, distances, listener)`; no subclass or test used a removed one. No test block was deleted, and no test was added,
  removed or renamed (1797). All lateration classes have 4 constructors, and `RobustLateration{2D,3D}Solver` 2 `create` each.
  `cpd-exclusions.txt`: all 11 lateration lines are still needed (CPD reports 13 duplications without them, two each for the
  PROSAC and PROMedS 2D/3D pairs); only the comment of the homogeneous/inhomogeneous lines changed. `mvn clean verify` passed.
  `lateration` lines 99.14% / branches 98.28%; the uncovered lines are those of the baseline plus the two new
  `// never happens` catches of the builders.

  Group validation: `mvn clean install` succeeds with 1797 tests (unchanged), 0 Checkstyle/PMD/CPD/SpotBugs violations.
  `lateration` lines 99.14% (1262/1273) / branches 98.28% (399/406) (after Group 2: 99.43% / 98.12%; baseline 99.49% /
  97.36%). 162 lateration constructors and 72 `create` overloads removed, nothing else (`javap -protected` diff with the
  baseline). Javadoc build passes with no new warnings in `lateration`; license headers compliant.

### Group 5 — Remove frame and GNSS constructors (Parallelizable: no — GNSS tests use frame constructors, and both tasks compile the same module)

The rules at the start of Group 4 apply.

- [x] Task 11. Frames _(java)_
  - [x] Task 11.1. `ECEFFrame`, `ECIFrame` and `NEDFrame` keep 3 each: `()`, copy, and six `double` plus `CoordinateTransformation`.
    Remove the constructors of `ECIorECEFFrame` that become unused, but not the ones the kept constructors need
  - [x] Task 11.2. Clean up `ECEFFrameTest`, `ECIFrameTest` and `NEDFrameTest`, and rewrite the setup of the tests in
    `frames/converters` and of `GNSSKalmanEpochEstimatorTest`

  **Progress note:** `ECEFFrame` (37 -> 3), `ECIFrame` (21 -> 3) and `NEDFrame` (30 -> 3) keep `()`, copy and six `double`
  plus `CoordinateTransformation` (the latter now calls `this()` and the setters); the package-private
  `ECIorECEFFrame(CoordinateTransformation)` removed, unused imports too. Tests adapted: the three `*FrameTest`,
  `ECEFFrameBuilderTest`, `FrameToLocalTangentPlaneTransformationConverterTest` and `GNSSKalmanEpochEstimatorTest`; no test
  added, removed or renamed. Only exception rule in the deleted blocks:
  - transformation with invalid frame types (`InvalidSourceAndDestinationFrameTypeException`):
    `{ECEF,ECI,NED}FrameTest#setCoordinateTransformation_whenValidOrInvalidFrameTypes_updatesValueOrThrows`

  Coverage: `ECEFFrame` and `ECIFrame` 100% lines / branches, `NEDFrame` 98.3% / 78.6%, `ECIorECEFFrame` 98.7% / 77.3%. No
  quality violations.

- [x] Task 12. GNSS _(java)_
  - [x] Task 12.1. Keep in `ECEFPositionAndVelocity` 3, `GNSSEstimation` 3, `GNSSMeasurement` 3, `GNSSConfig` 2,
    `GNSSKalmanFilteredEstimator` 4 and `GNSSLeastSquaresPositionAndVelocityEstimator` 4. `(config, double epochInterval)` must
    not depend on removed constructors
  - [x] Task 12.2. In `initializePriorPositionAndVelocityIfNeeded()`, use the constructor of `ECEFPositionAndVelocity` with six `double`
  - [x] Task 12.3. Clean up the tests of these classes and rewrite the setup of the others in `gnss` and of `ECEFFrameTest`
  - [x] Task 12.4. Update the comment about `GNSSConfig` in `suppressions.xml` (the suppression is still needed by `setValues`), and
    review the lines of `cpd-exclusions.txt` about frames and GNSS

  **Progress note:** kept `ECEFPositionAndVelocity` 3, `GNSSEstimation` 3, `GNSSMeasurement` 3, `GNSSConfig` 2,
  `GNSSKalmanFilteredEstimator` 4 and `GNSSLeastSquaresPositionAndVelocityEstimator` 4 (48 removed). `(config, double)` and the
  six-`double` `ECEFPositionAndVelocity` no longer chain removed constructors. Tests adapted in `gnss`; no test added or
  removed (1797). Exception rules of the deleted test blocks and their tests:
  - negative epoch interval: `GNSSConfigTest#setEpochInterval_...` and `#setEpochIntervalTime_...`
  - fewer than 4 satellites: `GNSSConfigTest#setNumberOfSatellites_...`
  - negative orbital radius: `GNSSConfigTest#setOrbitalRadiusOfSatellites_...` and `#setOrbitalRadiusOfSatellitesDistance_...`
  - negative SIS, ionosphere and troposphere error: `GNSSConfigTest#setSISErrorSD[Distance]_...`,
    `#setZenithIonosphereErrorSD[Distance]_...`, `#setZenithTroposphereErrorSD[Distance]_...`
  - negative code tracking and range rate tracking error: `GNSSConfigTest#setCodeTrackingErrorSD_...`,
    `#setCodeTrackingErrorSDSpeed_whenValidOrNegative_storesValueOrThrows` (assertion added, test renamed),
    `#setRangeRateTrackingErrorSD_...` and `#setRangeRateTrackingErrorSDSpeed_...`
  - fewer than 4 measurements in the constructors with prior data:
    `GNSSLeastSquaresPositionAndVelocityEstimatorTest#setMeasurements_...`
  - the other deleted blocks had no exception checks

  `suppressions.xml` comment updated. `cpd-exclusions.txt`: removed the unused `ECEFPosition,ECIorECEFFrame` line; the other
  frame and GNSS lines are still needed.

  Group validation: `mvn clean install` succeeds with 1797 tests, 0 Checkstyle/PMD/CPD/SpotBugs violations; Javadoc builds.
  `frames` lines 97.2% / branches 81.9%, `gnss` 98.8% / 81.1% (the `gnss` difference with 82.11% is in the randomized branches
  of `GNSSMeasurementsGenerator`; a run of the `gnss` tests alone gives 81.8%). Public/protected constructors: 214 (503 - 289),
  and the `javap -protected` diff of `frames` and `gnss` shows only the 127 expected removals.

### Group 6 — Documentation (Parallelizable: yes — disjoint files)

- [x] Task 13. `CLAUDE.md` and `CHANGELOG.md`
  - [x] Task 13.1. Add to "Coding conventions" in `CLAUDE.md` the builder rule: new optional inputs go to the builder and the setters, not
    to new constructors; builder methods only store values and `build()` calls the setters in a fixed order; not enforced by
    Checkstyle
  - [x] Task 13.2. In `CHANGELOG.md`, `[Unreleased]`: list the builders under `Added`, and add a `Removed` section marked as breaking
    with, for each class, the removed constructors and `create` overloads and what replaces them (builder, setter or kept
    constructor)

  **Progress note:** `CLAUDE.md` (builder rule) and `CHANGELOG.md` (`[Unreleased]`: builders under `Added`, breaking `Removed`
  section). Removed list checked against the `javap -protected` diff with the baseline (289 constructors, 72 `create`;
  the frame and `ECEFPositionAndVelocity` sets expanded by script).

- [x] Task 14. `README.md` and the Antora pages, running `/iru-update-docs`
  - [x] Task 14.1. `frames.adoc`: replace the three examples that use removed constructors by builders
  - [x] Task 14.2. `lateration.adoc`: replace the `RobustLateration2DSolver.create(positions, distances, method)` example by the builder,
    and describe `builder(method)` next to `create`, including that settings the method does not support are ignored
  - [x] Task 14.3. `gnss.adoc`: show the builder of an estimator, and mention `GNSSConfig.builder()`
  - [x] Task 14.4. `README.md`: its example only uses kept constructors. Add a short builder example or mention
  - [x] Task 14.5. Check that no page uses a removed signature, and build the site

  **Progress note:** `README.md`, `frames.adoc`, `gnss.adoc` and `lateration.adoc`. All Java examples of the three pages and
  both of the README compile against `target/classes`, and those of the pages and the new README one run. Also fixed
  examples that did not compile before this change (`ECItoECEFFrameConverter` argument order, `GNSSKalmanConfig` arguments
  and the generators example) and the escaping of `<P>` in the lateration Mermaid diagram. Antora and Pagefind build;
  Mermaid static and parse checks pass (render check not run: no headless Chrome). `whats-new.adoc` is only updated on
  releases, so it is unchanged.

### Group 7 — Final validation (Parallelizable: yes)

- [x] Task 15. Validate the whole change
  - [x] Task 15.1. Repeat the count of Task 1.2: 220 constructors, not counting those of the builders, and 4 `create` methods. Compare the
    constructors of each class with section 3 of the issue, and check that no other public or protected member disappeared
  - [x] Task 15.2. Run `mvn clean install`: no test failures and no Checkstyle, PMD, CPD or SpotBugs violations. Compare the coverage with
    Task 1.1 and explain any drop
  - [x] Task 15.3. Check that `git status` shows no unexpected files

  **Progress note:** validation only, no source changes.
  - 15.1: `javap` count 214 public/protected constructors (503 - 289; the 220 above assumes the 509 baseline that no counting method
    reproduces), builders excluded, and 4 `create`. The 32 classes of section 4 keep exactly the signatures of section 3, with no
    mismatch. The `javap -protected` diff with the baseline removes only the 289 constructors and 72 `create` overloads. Source
    count: 223 (513 - 289 - the package-private `ECIorECEFFrame(CoordinateTransformation)`).
  - 15.2: `mvn clean install` succeeds with 1797 tests, 0 failures; Checkstyle 0 (main and test), PMD 0, CPD 0, SpotBugs 0. No
    flaky failure in this run (`FrameToLocalTangentPlaneTransformationConverterTest` failed once in some earlier runs).
  - Coverage, lines / branches (baseline): `frames` 97.20% / 81.91% (97.57% / 80.23%); `gnss` 98.81% / 81.32% (98.70% / 79.48%);
    `lateration` 99.14% / 98.28% (99.49% / 97.36%). Line drops: `frames` misses 43 lines instead of 41 (the `// never happens`
    catches of `ECIorECEFFrame.Builder` and `NEDFrame.Builder`), over 157 fewer lines since covered constructors were removed;
    `lateration` misses 11 instead of 9 (the catches of `LaterationSolver.Builder` and `RobustLaterationSolver.Builder`), over 503
    fewer lines. `GNSSMeasurementsGenerator` (main code unchanged) missed lines 574 and 862 in this run: they depend on random
    satellite geometry, and 3 of 4 repeated runs of the `gnss` tests missed only its baseline lines, the other one also 574 and 862.
  - 15.3: only the intended changes, the untracked `.DS_Store` files (18, as before) and this file. `build-info.properties`, rewritten
    by the build, was restored.
