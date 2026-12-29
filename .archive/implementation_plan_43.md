# Implementation Plan

## Task summary

Source: GitHub issue #43
Base branch: develop
Evidence: none

Bring `src/main/java` to a clean state for the code quality tools configured in `pom.xml` (Checkstyle, PMD, CPD and
SpotBugs), as done in irurueta-geometry#37, and then make the build fail on new violations. Baseline on `develop`
(`fa30609a`): Checkstyle 1,450, PMD 59 (default rules), CPD 47 duplicated blocks, SpotBugs 193. The per-rule breakdown
with file:line locations is in the body of issue #43; read it before each task (`gh issue view 43`).

Choices made on the user's behalf (all follow what was decided and delivered for geometry#37):
- **Tune configuration for accepted-by-design findings, fix the rest in code.** `HiddenField` disabled;
  `CT_CONSTRUCTOR_THROW` and `EI_EXPOSE_REP(2)` excluded; every exclusion carries its rationale in a comment.
- **CPD refactors are included**, limited to code that can be shared without touching the public API. What remains is
  listed with its rationale in `cpd-exclusions.txt`.
- **Enforcement is included**: `check` goals bound to `verify`, skippable with `-Dquality.skip=true`.
- **No public or protected API changes** (names, signatures, thrown exceptions, visibility). In particular no new abstract
  methods in public abstract classes, since external subclasses would stop compiling. `clone()` therefore stays
  `protected Object clone()` and the two PMD rules asking otherwise are excluded.
- **Serialized form is preserved.** No serializable class declares `serialVersionUID`, so changing the visibility of a
  non-private member changes the default UID. The current UIDs are pinned first (Task 4).

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "Re-running the tools yields 0 Checkstyle, PMD and SpotBugs findings (or only those explicitly suppressed with justification)." | `checkstyle:check`, `pmd:check`, `spotbugs:check` in `mvn verify` | Task 1, Task 2, Task 3, Task 5, Task 6, Task 7, Task 8, Task 9, Task 14 | text |
| 2 | "CPD duplications reduced, and the remaining ones explicitly excluded with rationale." | `pmd:cpd-check` in `mvn verify`; duplicated block count below 47 | Task 7, Task 10, Task 11, Task 12, Task 13 | text |
| 3 | "No public API signature changes; all existing tests (70 test classes) pass and coverage does not decrease." | full unit suite, JaCoCo line coverage against the Group 1 baseline, `javap -protected` diff | Task 4, Task 13, Task 14 | text |
| 4 | derived: a new violation of any of the four tools fails `mvn verify` | temporary violation makes `mvn verify` fail, then it is reverted | Task 14 | text |

## Current code state

- Single-module Maven library (Java 21, JUnit 5, Mockito), no wrapper. Packages under
  `src/main/java/com/irurueta/navigation`: root, `frames`, `frames/converters`, `geodesic` (port of GeographicLib),
  `gnss`, `lateration`, `utils`. All except `gnss` have a `package-info.java`.
- `pom.xml`: `spotbugs-maven-plugin` 4.9.6.0 in `<build>` (no executions) and `<reporting>`; `maven-checkstyle-plugin`
  3.6.0 and `maven-pmd-plugin` 3.27.0 only in `<reporting>`, so `mvn checkstyle:checkstyle` from the command line ignores
  `checkstyle.xml` and uses the Sun rules.
- CI (`.github/workflows/develop.yml`, `master.yml`) runs `mvn clean jacoco:prepare-agent install ...`, `mvn site` and
  `mvn deploy -DskipTests`: checks bound to `verify` run in all but `site`, with no workflow change.
- Reference configuration: irurueta-geometry commit `363378da7` (local checkout at `../irurueta-geometry`, read with
  `git -C ../irurueta-geometry show 363378da7:<file>`): `checkstyle.xml`, `suppressions.xml`, `spotbugs-exclude.xml`,
  `pmd-ruleset.xml`, `cpd-exclusions.txt`, `pom.xml`. Later geometry versions add naming and ordering rules that are out
  of scope here.
- Measured with that configuration: Checkstyle 452 remaining (with `HiddenField` disabled); PMD 104, by rule:
  `FinalParameterInAbstractMethod` 26, `UselessParentheses` 17, `CloneMethodReturnTypeMustMatchClassName` 14,
  `CloneMethodMustBePublic` 14, `ClassWithOnlyPrivateConstructorsShouldBeFinal` 14, `UnnecessaryFullyQualifiedName` 8,
  `SimplifyBooleanReturns` 3, `UselessQualifiedThis` 2, `LogicInversion` 2, and one each of `UnnecessaryModifier`,
  `SingletonClassReturningNewInstance`, `PreserveStackTrace`, `AssignmentInOperand`. `EmptyCatchBlock` drops to 0.
- `lateration`: `LaterationSolver<P>` → `{Homogeneous,Inhomogeneous}LinearLeastSquaresLaterationSolver<P>` and
  `NonLinearLeastSquaresLaterationSolver<P>` → 2D/3D classes; `RobustLaterationSolver<P>` →
  `RobustLateration{2D,3D}Solver` → `{RANSAC,LMedS,MSAC,PROSAC,PROMedS}RobustLateration{2D,3D}Solver`. Each variant's
  `solve()` repeats the same anonymous listener and the same estimate/refine/exception-mapping block.
- `frames` and `gnss`: serializable value classes with `copyTo`, `copyFrom`, `clone` and repeated ECEF/NED accessors.
  `clone()` calls the public overridable `copyTo(result)`.
- Every Maven run regenerates the tracked file `src/main/resources/com/irurueta/navigation/build-info.properties`: run
  `git checkout --` on it after each run and never commit it. Never commit `.DS_Store` files.

Approach: configuration first so that later groups fix only real findings, then the behaviour-related fixes, then
mechanical cleanups per package (disjoint files), then CPD refactors, then enforcement. After each group run the full test
suite and the quality tools through the `iru-gate-runner` agent (`iru-java-test`, `iru-java-code-quality`), never inline.

## Implementation steps

### Group 1 — Tool configuration (Parallelizable: no — Tasks 1–3 all edit `pom.xml`)

- [x] Task 1. Tune Checkstyle configuration _(java)_ — `checkstyle.xml`, `suppressions.xml`, `pom.xml`; 992 tests pass, coverage
  unchanged. Checkstyle 352 (452 before `suppressions.xml`): `MagicNumber` left only in `LocationUtils` (12) and
  `SatelliteECEFPositionAndVelocityGenerator` (1)
  - [x] Task 1.1. Before any change, record the baseline: JaCoCo line and branch coverage of the full unit suite, and the
    `javap -protected` output of every class in `target/classes`, saved outside the repository. Note the coverage numbers
    in this line.
    Baseline: line 7163/7341 (97.58%), branch 1664/1938 (85.86%), 992 tests in 69 classes, 0 failures. Saved in
    `/private/tmp/claude-501/s/230126784405/scratchpad/baseline/`
  - [x] Task 1.2. In `checkstyle.xml`: remove `HiddenField` leaving a comment with the rationale; `MagicNumber` with
    `ignoreNumbers=-1, 0, 1, 2, 3, 4, 0.5`, `ignoreHashCodeMethod`, `ignoreFieldDeclaration`, `ignoreAnnotation`;
    `ImportOrder` with `groups=com,java,javax`, `separated=true`, `ordered=true`, `option=top`; `ParameterNumber` `max=14`;
    `ThrowsCount` `max=3`; add `SuppressionFilter` with `file=${checkstyle.suppressions.file}`
  - [x] Task 1.3. Create `suppressions.xml`, one commented entry per reason:
    - `ParameterNumber` for `GNSSConfig` and `GNSSMeasurementsGenerator` (public API and numerical helpers)
    - `MagicNumber` for `geodesic/{Geodesic,GeodesicLine,GeodesicMask,GeoMath,PolygonArea}` (ported GeographicLib code) and
      for `GNSSKalmanEpochEstimator`, `GNSSKalmanInitializer`, `GNSSEstimation`, `CoordinateTransformation` (matrix and
      state-vector indices)
  - [x] Task 1.4. Declare `maven-checkstyle-plugin` 3.6.0 in `<build>` and update `<reporting>`, both with
    `configLocation=checkstyle.xml`, `suppressionsLocation=suppressions.xml` and
    `suppressionsFileExpression=checkstyle.suppressions.file`. No executions yet (Task 14)
  - [x] Task 1.5. Run `mvn checkstyle:checkstyle` with no extra options and check that it uses `checkstyle.xml` and reports
    0 `ImportOrder`, `ThrowsCount` and `ParameterNumber` findings
- [x] Task 2. Add the SpotBugs exclude filter _(java)_ — `spotbugs-exclude.xml`, `pom.xml`; SpotBugs 14 (12 + 2), tests pass, coverage unchanged
  - [x] Task 2.1. Create `spotbugs-exclude.xml` excluding only `CT_CONSTRUCTOR_THROW`, `EI_EXPOSE_REP` and
    `EI_EXPOSE_REP2`, each with its rationale; wire `<excludeFilterFile>` in `<build>` and `<reporting>`
  - [x] Task 2.2. Check that exactly 14 bugs remain (12 `MC_OVERRIDABLE_METHOD_CALL_IN_CLONE`, 2 `REC_CATCH_EXCEPTION`)
- [x] Task 3. Add the PMD ruleset and CPD configuration _(java)_ — `pmd-ruleset.xml`, `pom.xml`; tests pass, coverage unchanged
  - [x] Task 3.1. Create `pmd-ruleset.xml` from geometry's, renamed `irurueta-navigation`, keeping `EmptyCatchBlock` with
    `allowCommentedBlocks=true` and `allowExceptionNameRegex=^(ignore|ignored|expected)$`. Also exclude
    `CloneMethodReturnTypeMustMatchClassName` and `CloneMethodMustBePublic`, commenting that changing the signature of
    `clone()` would break external subclasses
  - [x] Task 3.2. Declare `maven-pmd-plugin` 3.27.0 in `<build>` and update `<reporting>`: ruleset, `minimumTokens=100`,
    `ignoreIdentifiers=false`. Do not add `excludeFromFailureFile` yet (Task 13)
  - [x] Task 3.3. Run `pmd:pmd` and `pmd:cpd` and record the remaining counts in this line (expected: PMD 76, CPD 47). Measured: PMD 76, CPD 47

### Group 2 — Compatibility and behaviour fixes (Parallelizable: no — Tasks 4, 5 and 6 edit the same `frames` and `gnss` classes)

- [x] Task 4. Pin the serialized form _(java)_ — tests added; 1022 tests pass, line 7202/7374, branch 1670/1942, no new quality issues, SpotBugs 0.
  - [x] Task 4.1. With classes compiled from unmodified sources, get the current UID of each serializable class with
    `serialver -classpath target/classes:<dependencies> <class>`: `frames/{CoordinateTransformation, ECEFPosition,
    ECEFVelocity, NEDPosition, NEDVelocity, NEDFrame, ECIorECEFFrame, ECIFrame, ECEFFrame}` and `gnss/{ECEFPositionAndVelocity,
    GNSSConfig, GNSSEstimation, GNSSKalmanConfig, GNSSKalmanState, GNSSMeasurement}`
  - [x] Task 4.2. Add to each class, with Javadoc, `private static final long serialVersionUID = <value>L;` using exactly
    the printed value
  - [x] Task 4.3. In each class's existing test, assert
    `ObjectStreamClass.lookup(X.class).getSerialVersionUID()` equals that value, so later tasks cannot change it
- [x] Task 5. Stop `clone()` from calling the overridable `copyTo` _(java)_ — tests added; 1022 tests pass, line 7202/7374, branch 1670/1942, no new quality issues, SpotBugs 0.
  - [x] Task 5.1. In the 12 classes listed under `MC_OVERRIDABLE_METHOD_CALL_IN_CLONE` in the issue, move the body of
    `copyTo` to a `private void internalCopyTo(X output)` called by both `copyTo` and `clone()`. Beware of nested calls
    such as `c.copyTo(output.c)`: keep the current deep-copy semantics
  - [x] Task 5.2. Extend the clone test of each class that does not already check it: the clone equals the original and
    changing the clone (its nested matrix too, where there is one) does not change the original
- [x] Task 6. Replace the broad `catch (Exception)` and encapsulate package-private fields _(java)_ — no new quality issues; SpotBugs 0
  - [x] Task 6.1. `RobustLateration2DSolver.attemptRefine` and `RobustLateration3DSolver.attemptRefine`: catch the checked
    exceptions declared by the solver (`NavigationException`) and also `IllegalArgumentException`, which
    `setPositionsAndDistances` throws when there are fewer inliers than required. Keep the "return the input position"
    fallback, and add a test for the few-inliers case if none covers it
  - [x] Task 6.2. `VisibilityModifier` (15): make private the fields of `ECIorECEFFrame` (`x`, `y`, `z`, `vx`, `vy`, `vz`, `c`,
    `clazz`), `ECEFPositionAndVelocity` (6) and `CoordinateTransformation.matrix`. Update `ECIFrame`, `ECEFFrame` and
    `NEDFrame` to use existing accessors, or new package-private ones when the accessor copies or validates. Generic
    `copyTo(T)`/`copyFrom(T)` cannot read private fields through `T`: cast to `ECIorECEFFrame<?>` first
  - [x] Task 6.3. Run the full suite and SpotBugs via `iru-gate-runner`: 0 bugs outside the filter and the UID tests of
    Task 4.3 still pass

  Note (Task 5): nested objects were shared by `clone()` before (shallow). `CoordinateTransformation`, `NEDFrame` and
  `GNSSKalmanState` clones are now deep, as Task 5.2 requires; mention it in Task 15.1. `ECIFrame`/`ECEFFrame` clones
  still share their `CoordinateTransformation` (not among the 12 classes).

### Group 3 — Mechanical cleanups per package (Parallelizable: yes — disjoint files per task)

- [x] Task 7. Package `geodesic` _(java)_ — `geodesic`; no new tests, behaviour unchanged; line coverage 93-100% per class (`Gnomonic` branch 9/16, unchanged from baseline). Rationale-commented PMD suppressions in `Geodesic`, `GeodesicLine` and `GeodesicMask` (`AvoidProtectedFieldInFinalClass`, not named in the plan). Group validated: 1023 tests pass; line 7182/7346, branch 1662/1926; Checkstyle 0, PMD 0, SpotBugs 0, CPD 44.
  - [x] Task 7.1. `JavadocVariable`: document the constants and fields of `Geodesic` (55), `GeodesicLine` (41), `PolygonArea`
    (12), `GeodesicMask` (8) and `Gnomonic` (2); `JavadocStyle` in `Geodesic:226`, `GeodesicLine:648`, `Constants:43`
  - [x] Task 7.2. `ParameterAssignment` (33): use local variables in `Geodesic`, `GeoMath`, `PolygonArea`, `GeodesicLine`
    and `Accumulator`. The order of floating point operations must not change
  - [x] Task 7.3. `Indentation` (62, `Geodesic` coefficient arrays), `DeclarationOrder` (`GeodesicMask`),
    `NewlineAtEndOfFile` (`package-info.java`)
  - [x] Task 7.4. PMD: `UselessParentheses` (16), `LogicInversion` (`Geodesic:1375,1869`; `!(a > b)` and `a <= b` differ for
    NaN, so keep the behaviour and suppress with a comment if NaN can reach it),
    `ClassWithOnlyPrivateConstructorsShouldBeFinal` (`Constants`, `GeoMath`, `GeodesicMask` and the 4 nested classes of
    `Geodesic`)
  - [x] Task 7.5. CPD: extract the block duplicated in `PolygonArea.testPoint` and `testEdge` to a private method returning
    the adjusted area
- [x] Task 8. Packages `frames`, `frames/converters`, `utils` and root _(java)_ — `frames`, `frames/converters`, `utils`, root; added `LocationUtilsTest.convert_whenTokenIsNotANumber_preservesCause`; line coverage 93-100% per class. One PMD suppression in `BuildInfo`. Group validated: 1023 tests pass; line 7182/7346, branch 1662/1926; Checkstyle 0, PMD 0, SpotBugs 0, CPD 44.
  - [x] Task 8.1. `RedundantModifier` and `FinalParameterInAbstractMethod`: drop `final` from abstract and interface method
    parameters in `Frame`, `FrameConverter`, `TimeIntervalFrameConverter`; `BuildInfo:129`
  - [x] Task 8.2. `CoordinateTransformation`: `UnnecessaryFullyQualifiedName` (8), `SimplifyBooleanReturns` (550); also
    `NEDPosition:300` and `NEDVelocity:343`
  - [x] Task 8.3. `ECIorECEFFrame`: `@param <T>`, `@param c`, first sentence at line 90; `TrailingComment` in
    `ECEFtoNEDFrameConverter:186` and `NEDtoECEFFrameConverter:150`; `NewlineAtEndOfFile` in the `package-info.java` of
    root, `frames` and `utils`
  - [x] Task 8.4. `LocationUtils`: `ParameterAssignment` (6), `MagicNumber` (12, as named constants),
    `ExplicitInitialization` (3), `PreserveStackTrace` (182), make the class final
  - [x] Task 8.5. `BuildInfo`: `AssignmentInOperand` (155), final class; for `SingletonClassReturningNewInstance` (153) keep
    the behaviour and suppress with a rationale unless it is a real defect
- [x] Task 9. Package `gnss` _(java)_ — `gnss`, new `package-info.java`; no new tests; line coverage 96-100% per class. No suppressions. Group validated: 1023 tests pass; line 7182/7346, branch 1662/1926; Checkstyle 0, PMD 0, SpotBugs 0, CPD 44.
  - [x] Task 9.1. Add `package-info.java`; `GNSSConfig`: document `MIN_SATELLITES` and fix `JavadocStyle` (209);
    `SatelliteECEFPositionAndVelocityGenerator`: `JavadocStyle` (33), `MagicNumber` and `UselessParentheses` (132)
  - [x] Task 9.2. `RedundantModifier` in the two listener interfaces;
    `ClassWithOnlyPrivateConstructorsShouldBeFinal` in `GNSSBiasesGenerator`, `GNSSKalmanEpochEstimator`,
    `GNSSKalmanInitializer`, `GNSSMeasurementsGenerator`, `SatelliteECEFPositionAndVelocityGenerator`
- [x] Task 10. Package `lateration` _(java)_ — `lateration`; no new tests; line coverage 93-100% per class. No suppressions. Group validated: 1023 tests pass; line 7182/7346, branch 1662/1926; Checkstyle 0, PMD 0, SpotBugs 0, CPD 44.
  - [x] Task 10.1. `RedundantModifier` in the two listener interfaces and `FinalParameterInAbstractMethod` in the abstract
    solvers; `LineLength` (28) and `@param <P>` in `HomogeneousLinearLeastSquaresLaterationSolver`
  - [x] Task 10.2. `DeclarationOrder` (14) in `RobustLaterationSolver`; `UselessQualifiedThis` in
    `RANSACRobustLateration3DSolver:366,380`; `AnnotationUseStyle` in `PROMedSRobustLateration2DSolver:35`;
    `NewlineAtEndOfFile` in `package-info.java`

### Group 4 — CPD refactors in `lateration` (Parallelizable: no — Tasks 11 and 12 both edit `NonLinearLeastSquaresLateration{2D,3D}Solver` and `RobustLateration{2D,3D}Solver`)

- [x] Task 11. Share the robust solver logic _(java)_ — existing tests unchanged and passing; line coverage of the
  touched classes >= 97%, no new Checkstyle/PMD/SpotBugs issues
  - [x] Task 11.1. In `RobustLaterationSolver<P>` add a package-private abstract inner class `RobustListener` with the
    members common to all variants (`getTotalSamples`, `getSubsetSize`, `isReady`, `onEstimate*`). Subclass it in
    `RobustLateration2DSolver` and `RobustLateration3DSolver` with the dimension-specific `computeResidual` and
    `estimatePreliminarSolutions`. Each of the 10 variants only adds its threshold or quality scores
  - [x] Task 11.2. Extract the common body of `solve()` (locked flag, start and end notifications, confidence, iterations,
    progress delta, refinement, exception mapping) to a package-private method, e.g.
    `P estimate(RobustEstimator<P> innerEstimator, ...)`. Keep the notification order and the `finally` unlock; keep what
    really differs, such as computing and keeping inliers or residuals, in each variant
  - [x] Task 11.3. Existing tests of the 10 variants pass unchanged
- [x] Task 12. Share the linear, non-linear and circle/sphere conversion code _(java)_ — new
  `LaterationConversions` (tests in LaterationConversionsTest, 100% coverage), `LaterationSolver.solveLinear`
  - [x] Task 12.1. Extract the conversion from `Circle[]`/`Sphere[]` to positions and distances (repeated in the linear,
    non-linear and robust 2D/3D solvers) to a final package-private helper, keeping argument validation where it is
  - [x] Task 12.2. Share the code common to the homogeneous and inhomogeneous solvers only when it is executable code. Most
    of their duplication is constructors and Javadoc, which stay for Task 13
  - [x] Task 12.3. Run tests, Checkstyle, PMD, SpotBugs and CPD via `iru-gate-runner` and record the CPD count in this line — CPD 25 (was 44);
    Checkstyle, PMD and SpotBugs 0; 1026 tests pass

### Group 5 — Remaining duplication (Parallelizable: yes — single task)

- [x] Task 13. Document inherent duplication _(java)_ — `cpd-exclusions.txt`, `pom.xml`, `lateration` solvers and `LaterationConversions`; 4 tests added, 1030 tests pass, line 6804/6922 (98.30%), branch 1452/1676 (86.63%); Checkstyle, PMD, SpotBugs 0; CPD 20 blocks, all excluded with rationale (`pmd:cpd-check` passes)
  - [x] Task 13.1. Review the `frames`/`gnss` clusters of the issue. Extract only shared computations that need no API
    change; public accessors and their Javadoc are inherent
  - [x] Task 13.2. Create `cpd-exclusions.txt` with a header explaining its format and the rationale of each family, and one
    line per remaining set of classes (fully qualified, comma separated). Wire it as `<excludeFromFailureFile>` in
    `<build>` and `<reporting>`; `mvn pmd:cpd-check` passes
  - [x] Task 13.3. Compare `javap -protected` with the Task 1.1 output: the only accepted differences are classes with
    private constructors becoming `final`, the package-private superclasses or helpers added, and `final` parameters

### Group 6 — Enforcement and documentation (Parallelizable: no — Task 15 documents what Task 14 enables)

- [x] Task 14. Make violations fail the build _(java)_ — `pom.xml`; 1030 tests pass, line 6804/6922 (98.30%), branch 1452/1676 (86.63%); Checkstyle, PMD, SpotBugs 0; CPD blocks all excluded; `@throws` tag fixed in the Javadoc of 9 test methods so that `mvn site` passes
  - [x] Task 14.1. Add the property `quality.skip=false` and bind `checkstyle:check`, `pmd:check`, `pmd:cpd-check` and
    `spotbugs:check` to `verify`, with `<skip>${quality.skip}</skip>`, as in geometry. Workflows need no change
  - [x] Task 14.2. Run `mvn -P '!extras' clean jacoco:prepare-agent install jacoco:report` and then
    `mvn site -Djacoco.skip -DskipTests -P '!extras'`: both succeed, all tests pass, coverage is at least the baseline
  - [x] Task 14.3. Prove enforcement: a temporary unused import makes `mvn verify -DskipTests` fail; revert it
  - [x] Task 14.4. Check license headers of new files (`iru-check-license`) and run `iru-check-security`
- [x] Task 15. Update changelog and documentation — `CHANGELOG.md`; no documentation page affected
  - [x] Task 15.1. `CHANGELOG.md`, Unreleased: quality tools now fail the build (Added); explicit `serialVersionUID` equal
    to the previous default ones, and `clone()` no longer dispatching to an overridden `copyTo` (Changed)
  - [x] Task 15.2. Run `/iru-update-docs` for the pages affected, if any
