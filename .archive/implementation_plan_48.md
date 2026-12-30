# Implementation Plan

## Task summary

Source: GitHub issue #48
Base branch: develop
Evidence: text; target: pr

Add a way to compute the average of several positions (latitude, longitude, height) together with its covariance, without
the height sinking of a plain ECEF centroid and without the pole and ±180º meridian problems of averaging angles. Three
strategies go behind one class, `PositionAverager`: `ECEF`, `N_VECTOR` and `GEODESIC` (default). The formulas, settings,
measured behaviour and references are in the issue: **read it before each task** (`gh issue view 48`). Where this plan and
the issue differ, this plan wins; the differences are listed here.

Differences with the issue, found while planning:

- **Singular covariances do not make the accuracy getters throw.** `Accuracy2D`/`Accuracy3D` accept a positive semi-definite
  matrix (checked with rank 0, 1 and 2 matrices) and report a smallest accuracy of 0. `getAccuracy3D()` and
  `getHorizontalAccuracy()` follow that behaviour. The checked `NonSymmetricPositiveDefiniteMatrixException` stays in their
  signatures because the constructors declare it.
- **A finite check is not enough for the `ECEF` method.** `ECEFtoNEDPositionConverter` returns `NaN` within about 42.8 km of
  the center of the Earth, but exactly at the center it returns latitude 90º and height -6356752 m. Reject the centroid when
  its norm is below 43 km, as well as when the conversion is not finite.
- **ECEF input needs its own name.** `positions(List<NEDPosition>)` and `positions(List<ECEFPosition>)` have the same erasure
  and do not compile together. Use `setEcefPositions`/`ecefPositions`.

Choices made without asking:

- **No `LockedException`.** There is no listener and `estimate()` is synchronous, so nothing can call a setter while it runs.
- **Builder fields are `Consumer<PositionAverager>`**, as in `NEDFrame.Builder`. No third copy of `BuilderSetting`.
- **Positions are copied when set**, because `NEDPosition` is mutable and validation happens in the setter.
- **Lengths can never disagree.** `setPositions` and `setWeights` throw `IllegalArgumentException` when the other one is
  already set with a different length. To change both, call `setWeights(null)` first. The builder applies positions, then
  weights.
- **Everything is computed in `estimate()`.** Getters return `null` (objects), `NaN` (`double`) or 0 (iterations) before the
  first successful estimation. `estimate()` clears previous results first, so a failure leaves none. Changing a setting
  keeps the last results until the next `estimate()`.
- **Conversions to and from ECEF use WGS84**, because the converters do. With another `Geodesic`, horizontal means,
  residuals and radii of curvature use that ellipsoid, and only the ECEF inputs and outputs stay WGS84. Say so in the Javadoc.
- **One effective position (non-zero weight) is a special case**: the mean is an exact copy of it and the covariances are zero.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC-1: `PositionAverager` computes the mean position with the `ECEF`, `N_VECTOR` and `GEODESIC` methods, `GEODESIC` being the default." | unit test `PositionAveragerTest` | Task 1, Task 3, Task 4 | text |
| 2 | "AC-2: With `N_VECTOR` and `GEODESIC` the mean height is the weighted mean of the heights for any distance between positions." | unit test `PositionAveragerTest`, positions thousands of km apart | Task 4 | text |
| 3 | "AC-3: Positions on both sides of the ±180º meridian and around a pole give the correct mean with the three methods." | unit test `PositionAveragerTest` | Task 4 | text |
| 4 | "AC-4: `GEODESIC` returns a point where the weighted sum of squared geodesic distances is a local minimum, within the configured tolerance." | unit test `PositionAveragerTest` | Task 4 | text |
| 5 | "AC-5: The covariance is returned in m², in NED axes at the mean, recovers a known covariance within sampling error, and is accepted by `Accuracy3D` and `Accuracy2D`." | unit test `PositionAveragerCovarianceTest` | Task 5 | text |
| 6 | "AC-6: Weights, the population and unbiased normalizations and the covariance of the mean follow the formulas of this issue." | unit tests `WeightedStatisticsTest`, `PositionAveragerCovarianceTest` | Task 2, Task 5 | text |
| 7 | "AC-7: Undefined means (antipodal or evenly spread positions, centroid at the center of the Earth) and non-convergence raise `PositionAveragingException`; no result is `NaN`." | unit test `PositionAveragerTest` | Task 4 | text |
| 8 | "AC-8: `mvn verify` passes with Checkstyle, PMD, CPD and SpotBugs enabled, and coverage of the new classes is not below the project's level." | `mvn clean verify` and JaCoCo report | Task 7 | text |
| 9 | "AC-DOC: Javadoc, the new Antora page, the bibliography, `whats-new.adoc`, `CHANGELOG.md` and `CLAUDE.md` are updated, and every algorithm cites its source." | `/iru-update-docs`; `iru-build-docs` | Task 6, Task 8 | none |

## Current code state

- Java 21 Maven library, no wrapper, no `module-info.java`. No code averages positions. New code goes in a new package,
  `com.irurueta.navigation.averaging` (`src/main/java/com/irurueta/navigation/averaging`), tests in the same package.
- `frames/NEDPosition` (radians, meters, mutable, `copyFrom`/`copyTo`, copy constructor) and `frames/ECEFPosition`.
- `frames/converters/NEDtoECEFPositionConverter.convertNEDtoECEF(lat, lon, h, ECEFPosition)` and
  `ECEFtoNEDPositionConverter.convertECEFtoNED(x, y, z, NEDPosition)`: static, allocation free, WGS84.
- `frames/CoordinateTransformation.ecefToNedMatrix(lat, lon)` and `nedToEcefMatrix(lat, lon)`, radians in, 3x3 `Matrix` out.
- `geodesic/Geodesic`: `inverse(lat1, lon1, lat2, lon2)` in **degrees** returns `GeodesicData` with `getS12()` (meters) and
  `getAzi1()` (degrees), or `getDistanceMeters()` and `getInitialAzimuth()` (radians);
  `inverse(NEDPosition, NEDPosition)`; `destination(lat1, lon1, azimuth, distance)` in **radians**, read with
  `getEndLatitude()`/`getEndLongitude()` (radians); `getMajorRadius()`, `getFlattening()`; `Geodesic.WGS84`.
  At a pole, its azimuths agree with the axes of `ecefToNedMatrix` for the same longitude (checked).
- `Accuracy2D`, `Accuracy3D` (root package): constructors take the covariance `Matrix`. `NavigationException` and
  `NotReadyException` are in the root package; `gnss/GNSSException` shows the four-constructor exception pattern.
- Builder precedent: `frames/NEDFrame.Builder` (`Consumer` fields, `build()` calls setters in a fixed order).
- Dependencies: `Matrix` (`multiplyAndReturnNew`, `transposeAndReturnNew`, `symmetrize`, `getSubmatrix`) from
  irurueta-algebra. Nothing there gives a weighted covariance: `MeasurementNoiseCovarianceEstimator` is unweighted and
  population only, and `Point3D.centroid` is unweighted. Justify `WeightedStatistics` with that in its Javadoc.
- Radii of curvature exist only in irurueta-navigation-inertial, which depends on this library, so they cannot be reused.
- Quality gates at `mvn verify`: Checkstyle (120 columns, Javadoc on every member, `package-info.java`, `MagicNumber`,
  visibility order), PMD, CPD (`cpd-exclusions.txt`) and SpotBugs.
- Docs: Antora pages in `docs/modules/ROOT/pages`, `nav.adoc`, bibliography with `[[bib-...]]` anchors in `reference.adoc`.

Citations checked against the papers:

- Gade (2010), section 5.3.6, equation (17): geographical mean from n-vectors. The paper states it for a spherical Earth.
- Buss & Fillmore (2001), section 3, Algorithm A1 (tangent plane average, linear convergence) and Theorem 1 (unique minimum
  when all points lie in a closed hemisphere and at least one of non-zero weight is interior to it).
- Pennec (2006), section 4.6 (Gauss-Newton iteration, and the check that the largest distance to the mean is below
  π / (2√κ), a quarter of a great circle on a sphere) and Definition 6 in section 5 (covariance in the tangent space).
- Groves (2013), equations (2.105) meridian and (2.106) transverse radius of curvature, the numbers
  irurueta-navigation-inertial uses. `NEDtoECEFPositionConverter` cites (2.105) for the transverse one. Do not change it here;
  report the mismatch.
- Afsari (2011): cite the paper only, without a radius. Its text could not be read.

## Implementation steps

For every task: follow `CLAUDE.md` (member order, `final`, `var`, test names `methodBeingTested_whenCondition_expectedResult`,
package-private tests) and add the license header used by the rest of the files. Run tests through the `iru-gate-runner`
agent with the `iru-java-test` skill, scoped to the classes of the task.

### Group 1 — Parallelizable: yes

- [x] Task 1. **Add the package, the method enum and the exception** _(java)_ — tests in PositionAveragingExceptionTest and PositionAveragingMethodTest
  (8 pass, 100% line coverage, no new Checkstyle/PMD/CPD/SpotBugs issues).
  - [x] Task 1.1. Create `averaging/package-info.java`.
  - [x] Task 1.2. Create `averaging/PositionAveragingMethod.java`, an enum with `ECEF`, `N_VECTOR` and `GEODESIC`. The
    Javadoc of each constant says what it computes, when to use it, its limits and its source.
  - [x] Task 1.3. Create `averaging/PositionAveragingException.java`, extending `NavigationException`, with the four
    constructors of `GNSSException`.
  - [x] Task 1.4. Add `PositionAveragingExceptionTest` (four constructors) and `PositionAveragingMethodTest` (values).
- [x] Task 2. **Add the package-private `WeightedStatistics` helper** _(java)_ — tests in WeightedStatisticsTest (14 pass, 94.7% line
  and 100% branch coverage; the uncovered lines are an unreachable `WrongSizeException` catch), no new
  Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 2.1. Create `averaging/WeightedStatistics.java`: package-private, final, with static methods only:
    ```java
    /** Divisor of the weighted sum of squares: W, or W - sum(w^2)/W when unbiased. */
    static double normalization(double[] weights, boolean unbiased);
    /** Factor turning the covariance of a sample into the one of the mean: sum(w^2) / W^2. */
    static double meanFactor(double[] weights);
    static double mean(double[] values, double[] weights);
    /** sum(w * d * d') / normalization, symmetric 3x3, with d = (a[i], b[i], c[i]). Zero if normalization <= 0. */
    static Matrix covariance(double[] a, double[] b, double[] c, double[] weights, boolean unbiased);
    ```
    `covariance` fills both triangles from the same sums, so the result is exactly symmetric. It does not center the
    residuals. The Javadoc cites the reliability weights of the GNU Scientific Library and says why the dependencies are
    not enough.
  - [x] Task 2.2. Add `WeightedStatisticsTest`: unit weights give N and N-1; integer weights equal repeated samples (mean and
    population covariance); a hand-computed weighted case; one sample gives a zero matrix; exact symmetry.

### Group 2 — Parallelizable: no — Tasks 3, 4 and 5 all edit `PositionAverager.java`

- [x] Task 3. **Add `PositionAverager` with its settings and builder** _(java)_ — tests in PositionAveragerBuilderTest (7) and PositionAveragerTest; Builder 100% line coverage; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 3.1. Create `averaging/PositionAverager.java` with a public no-argument constructor, public constants
    `DEFAULT_METHOD` (`GEODESIC`), `DEFAULT_TOLERANCE` (1e-6 m) and `DEFAULT_MAX_ITERATIONS` (100), and these settings:
    `positions`, `weights`, `method`, `geodesic`, `tolerance`, `maxIterations`, `unbiasedCovariance` (default `true`), each
    with getter and setter. Validation (all `IllegalArgumentException`):
    - positions: not null, not empty, no null element, finite, latitude in [-π/2, π/2], length matching the weights if set;
      stored as copies, and `getPositions()` returns copies.
    - `setEcefPositions(List<ECEFPosition>)`: not null and no null element, converted with `ECEFtoNEDPositionConverter`,
      then the same validation. Reject a position within 43 km of the center of the Earth.
    - weights: `null` means unit weights; otherwise finite, non-negative, with a finite positive sum, and length matching the
      positions if set. Copied in and out.
    - method and geodesic not null; tolerance finite and positive; maxIterations positive.
  - [x] Task 3.2. Add `isReady()` (positions set) and `builder()` with a nested `public static final class Builder` holding
    `Consumer<PositionAverager>` fields: `positions`, `ecefPositions` (it replaces `positions` and vice versa, last call
    wins), `weights`, `method`, `geodesic`, `tolerance`, `maxIterations`, `unbiasedCovariance`. `build()` applies them in
    that order.
  - [x] Task 3.3. Add `PositionAveragerBuilderTest` (defaults, each setting, call order does not matter, last positions call
    wins, invalid values fail in `build()`) and, in `PositionAveragerTest`, the setters and validations, defensive copies and
    `isReady`.
- [x] Task 4. **Implement the three mean strategies** _(java)_ — tests in PositionAveragerTest (56 pass); PositionAverager 99.2% line and 100% branch coverage; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 4.1. Add `estimate()` throwing `NotReadyException` and `PositionAveragingException`. Clear the results, drop
    positions of zero weight, handle one effective position, then switch on the method.
  - [x] Task 4.2. `ECEF`: weighted centroid of the ECEF coordinates (keep them in `double[]` arrays for the covariance),
    rejected when its norm is below 43 km (`private static final` constant with the reason in its Javadoc) or the
    conversion is not finite.
  - [x] Task 4.3. `N_VECTOR`: Gade (17) with weights. Throw when `R̄ < 1e-12`. Latitude with
    `Math.atan2(z, Math.hypot(x, y))`. The Javadoc says that on the ellipsoid it averages the normals.
  - [x] Task 4.4. `GEODESIC`: Algorithm A1 of Buss & Fillmore with the geodesics of the ellipsoid, starting at the n-vector
    mean. One iteration is one evaluation of the mean tangent vector:
    ```java
    for (var i = 1; i <= maxIterations; i++) {
        // residuals north = s cos(azimuth), east = s sin(azimuth) from Geodesic.inverse at the estimate
        final var step = Math.hypot(meanNorth, meanEast);
        if (step < tolerance) { iterations = i; return; }
        // move with geodesic.destination(latitude, longitude, Math.atan2(meanEast, meanNorth), step)
    }
    throw new PositionAveragingException(...);
    ```
    The residuals of the last iteration are the ones of the covariance: keep them instead of computing them again.
  - [x] Task 4.5. Heights of `N_VECTOR` and `GEODESIC` are the weighted mean of the heights. Add the results
    `getAveragePosition()`, `getAveragePosition(NEDPosition result)`, `getAverageEcefPosition()`,
    `getAverageEcefPosition(ECEFPosition result)`, `getMeanResultantLength()` (all methods), `getIterations()` (0 unless
    `GEODESIC`), `getMaxDistance()` (meters, all methods, geodesic distance from the mean, zero weights excluded) and
    `getMaxDistanceAsDistance()`. The `result` variants return whether a result was available.
  - [x] Task 4.6. Class Javadoc: the three strategies, the height bias of `ECEF`, `-(σN² + σE²) / (2R)`, the hemisphere
    condition for a unique `GEODESIC` mean and how to check it with `getMaxDistance()`, and the sources.
  - [x] Task 4.7. Tests in `PositionAveragerTest`, with fixed seeds in `UniformRandomizer`/`GaussianRandomizer`:
    - clusters of 10 m to 1 km: the three methods agree horizontally within 1 cm; the `ECEF` height matches
      `h̄ - (σN² + σE²) / (2R)` within 1% of the bias at 1 km.
    - (10º, ±179º): longitude ±180º; (80º, 0º) and (80º, 180º), and the same in the south: the pole; heights preserved by
      `N_VECTOR` and `GEODESIC`.
    - five cities thousands of km apart: mean height equals the mean of the heights; `GEODESIC` converges.
    - optimality: the weighted sum of squared distances does not decrease 10 m north, south, east or west of the result.
    - two positions: `GEODESIC` equals the midpoint of the geodesic.
    - weights: unit equal none; integer equal repeated positions; zero equal removed positions, also in `getMaxDistance`.
    - rotating every longitude rotates only the mean longitude.
    - failures: antipodal pair with each method; `setEcefPositions` with (a, 0, 0) and (-a, 0, 0), whose centroid is exactly
      the center; positions evenly spread; `maxIterations` = 1 with distant positions; `estimate()` without positions; no
      results left after a failure.
    - one position, with each method: the same position, one effective position included.
- [x] Task 5. **Add the covariances, accuracies and curvilinear covariance** _(java)_ — tests in PositionAveragerCovarianceTest (30 pass); no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 5.1. In `estimate()`, compute the 3x3 covariance in NED axes at the mean, in m²:
    - `N_VECTOR` and `GEODESIC`: `WeightedStatistics.covariance` of the residuals (north, east, `-(h_i - h̄)`), after Pennec
      (2006), Definition 6. It is not centered for `N_VECTOR`: say so in the Javadoc.
    - `ECEF`: covariance of the centered ECEF residuals, then `C Σ Cᵀ` with `CoordinateTransformation.ecefToNedMatrix`,
      followed by `symmetrize()`.
  - [x] Task 5.2. Add `getCovariance()`, `getCovariance(Matrix result)`, `getEcefCovariance()` (`Cᵀ Σ C`, symmetrized) and
    `getAverageCovariance()` (covariance times `WeightedStatistics.meanFactor`, valid for independent positions). Return
    copies.
  - [x] Task 5.3. Add `getAccuracy3D()` and `getHorizontalAccuracy()` (upper-left 2x2 block). The Javadoc says that a singular
    covariance gives a smallest accuracy of 0.
  - [x] Task 5.4. Add `getCurvilinearCovariance()`: `T Σ Tᵀ` with `T = diag(1/(R_N + h̄), 1/((R_E + h̄) cos L̄), -1)`, in
    (rad², rad², m²) for latitude, longitude and height, with `R_N` (2.105) and `R_E` (2.106) from the major radius and
    flattening of the `geodesic`. Throw `PositionAveragingException` when the mean is at a pole, that is when `cos L̄` is
    below 1e-12.
  - [x] Task 5.5. Create `PositionAveragerCovarianceTest`:
    - positions drawn from a known NED covariance (σN = 30 m, σE = 10 m, σD = 5 m, north-east correlation 0.5, 20000
      samples, fixed seed) are recovered within 5% by the three methods at 41º, next to the ±180º meridian, and at 89.9º.
    - `getEcefCovariance` equals the rotation of `getCovariance`, with the same trace.
    - population against unbiased normalization, integer weights against repeated positions, covariance of the mean equal to
      `Σ/N` for unit weights.
    - one position gives zero matrices with both normalizations; identical heights give a 3D accuracy whose smallest value
      is 0.
    - `getCurvilinearCovariance` against finite differences through `Geodesic.destination`, and the exception at a pole.
    - rotating every longitude leaves the covariance unchanged; `null` before estimating.

### Group 3 — Parallelizable: yes

- [x] Task 6. **Audit the Javadoc of the new package** _(java)_ — Javadoc corrected in PositionAverager and PositionAveragingMethod, sentence added to package-info;
  `mvn javadoc:jar` passes, `mvn clean verify` passes (2009 tests), PositionAverager 99.2% line coverage, no new quality issues.
  - [x] Task 6.1. Run `iru-java-javadoc` on the `averaging` classes. Check units, axes order, limits, exceptions and the
    citations listed in "Current code state", with their exact equation, algorithm and section numbers.

### Group 4 — Parallelizable: yes

- [x] Task 7. **Run the full build** — 2009 tests pass, 0 Checkstyle/PMD/CPD/SpotBugs issues; averaging package 99.4% line, 100% branch.
  - [x] Task 7.1. Run `mvn clean verify` through `iru-gate-runner`: all tests pass, and Checkstyle, PMD, CPD and SpotBugs
    report no new violation. Do not use `-Dquality.skip`. Prefer fixing CPD duplications to excluding them.
  - [x] Task 7.2. Check in the JaCoCo report that the new classes have at least 95% line and 85% branch coverage.

### Group 5 — Parallelizable: yes

- [x] Task 8. **Update the documentation** — new averaging.adoc (nav, index, reference, README), CHANGELOG.md and CLAUDE.md
  updated; Antora and Pagefind build passes, anchors and 42 equations checked, 4 Mermaid diagrams pass static and parse
  checks (not rendered: puppeteer not installed); usage examples compiled and run; no secrets found. No tests or coverage
  apply (documentation only).
  - [x] Task 8.1. Run `/iru-update-docs` for the changes of this branch (target: antora), with:
    - a new page `docs/modules/ROOT/pages/averaging.adoc`, in `nav.adoc` after `geodesic.adoc`: the problem, the three
      strategies with their formulas (`stem`), the table of height bias of the issue, how to choose, the limits
      (antipodal positions, hemisphere condition, WGS84 in ECEF conversions) and usage examples of `PositionAverager`.
    - `reference.adoc`: entries `bib-gade2010`, `bib-buss2001`, `bib-pennec2006`, `bib-karcher1977`, `bib-frechet1948`,
      `bib-afsari2011` and `bib-mardia2000` with the data of the issue, linked from the new page.
    - `index.adoc` ("Core concepts" and "Where to go next") and the package list in `README.md`.
  - [x] Task 8.2. `CHANGELOG.md`, Unreleased, Added: the new package and its classes. Leave `whats-new.adoc` for the release:
    it has no entry for unreleased versions, and `iru-release` writes it. State this in the pull request.
  - [x] Task 8.3. Add `averaging` to the package list at the top of `CLAUDE.md`.
  - [x] Task 8.4. Build the site with `iru-build-docs` and fix broken cross references.
