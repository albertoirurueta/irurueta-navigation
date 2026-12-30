# Implementation Plan

## Task summary

Source: GitHub issue #60
Base branch: develop
Evidence: text; target: pr

Add what is missing to use the average position and covariance of `PositionAverager`: conversion of a position and its
covariance between NED and ECEF both ways, the semi-axes of the covariance with their directions, distances on the
ellipsoid for a confidence, and a test of whether a position is inside the region of a confidence. The requirements
R1 to R5, the tests and the references are in the issue: **read it before each task** (`gh issue view 60`). Where this
plan and the issue differ, this plan wins; the differences are listed here.

Differences with the issue, found while planning (each was checked by running the dependencies):

- **The directions are decomposed once, not once per frame.** The columns of the rotation of `Accuracy3D.toEllipsoid()`
  have an arbitrary sign, and are not unique when two semi-axes are equal. Decomposing each frame on its own would give
  directions that are not related by the rotation. `toEllipsoid()` is called on the NED covariance, and the ECEF
  directions are those columns multiplied by `nedToEcefMatrix`.
- **`Accuracy2D`/`Accuracy3D` do not reject indefinite matrices.** They use singular values, which are never negative, so
  `diag(1, -1, 2)` is accepted. The value type also validates that the covariance is positive semi-definite.
- **"No spread" needs a relative threshold.** Rotating a singular covariance leaves eigenvalues of about 1e-16 times the
  largest one. A direction has no spread when its variance is not larger than 1e-14 times the largest variance.
- **`Utils.isSymmetricPositiveSemiDefinite` rejects rotated singular covariances**, because its tolerance is relative to
  each variance. It is called after adding 1e-14 times the trace to the diagonal.
- **`ChiSqDist.cdf` throws for an infinite value**, which is the squared distance of a position outside a singular
  covariance. The confidence level is 1 in that case, without calling it.
- `MultivariateNormalDist` is in the package `com.irurueta.statistics` of irurueta-algebra. It is not used: it throws on a
  rank-deficient covariance, and the decomposition is already available from `toEllipsoid()`.

Choices made without asking:

- **The frame of the axes is the existing `FrameType`** (`LOCAL_NAVIGATION_FRAME` or
  `EARTH_CENTERED_EARTH_FIXED_FRAME`). No new enum.
- **`PositionWithCovariance` is immutable and has no builder**: it has two mandatory values and an optional `Geodesic`
  (WGS84 by default), so constructors are enough.
- **`PositionAverager` always returns it in NED axes.** For the `ECEF` method, whose covariance comes from Cartesian
  residuals, the Javadoc recommends `toEcef()` before testing distant positions.
- **The degrees of freedom are always the dimension (3 or 2), also for a singular covariance**, as the issue states and as
  the accuracies do. The fraction inside is then larger than the confidence. The Javadoc says so.
- **The boundary is sampled by the angle of the ellipse parameter, starting at the major axis**, not by equally spaced
  azimuths. Every position still lies at `r(azimuth)` on its own azimuth, but elongated ellipses are drawn evenly and a
  singular one gives its segment instead of repeating the mean. It is counter-clockwise, so `Geodesic.area` is positive.
- **The rotation of a covariance is public in the converters** and `PositionAverager` uses it instead of its private
  `rotate`, so it exists only once. Results of `PositionAverager` do not change.
- **Confidence must be within (0, 1), both excluded**, as in R5. `Accuracy` also accepts 1.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC-1: A position with its covariance converts from NED to ECEF and back, position and covariance, returning the original within rounding error, and agrees with `PositionAverager.getEcefCovariance()`." | unit tests `NEDtoECEFPositionCovarianceConverterTest`, `ECEFtoNEDPositionCovarianceConverterTest`, `PositionWithCovarianceTest`, `PositionAveragerCovarianceTest` | Task 1, Task 3, Task 6 | text |
| 2 | "AC-2: Each semi-axis of the covariance ellipsoid for a confidence is available with its direction in NED and in ECEF axes, with lengths consistent with the existing accuracies, and standard deviations are available along the axes of both frames." | unit tests `PrincipalAxesTest`, `PositionWithCovarianceTest` | Task 2, Task 3 | text |
| 3 | "AC-3: The geodesic distance for a confidence is available along a given azimuth and as the boundary positions of the region, consistent with the existing horizontal accuracy." | unit test `PositionWithCovarianceDistanceTest` | Task 4 | text |
| 4 | "AC-4: A position can be tested against an average and covariance for a confidence, in 2D and 3D, and the fraction of sampled positions inside matches the confidence within sampling error." | unit test `PositionWithCovarianceContainmentTest` | Task 5 | text |
| 5 | "AC-5: Singular covariances and invalid inputs behave as specified in R4 and R5; no result is `NaN`." | unit tests of Tasks 1 to 5 | Task 1, Task 2, Task 3, Task 4, Task 5 | text |
| 6 | "AC-6: No functionality of pull request #59 listed in \"Already provided\" is duplicated: the new code delegates to it." | manual: check that lengths and accuracies come from `Accuracy2D`/`Accuracy3D`, and that the covariance rotation exists once | Task 1, Task 3, Task 6 | none |
| 7 | "AC-7: `mvn verify` passes with Checkstyle, PMD, CPD and SpotBugs enabled, and coverage of the new code is not below the project's level." | `mvn clean verify` and JaCoCo report | Task 8 | text |
| 8 | "AC-DOC: Javadoc states the dimension of every confidence and cites its sources; `averaging.adoc` gains a section on confidence regions with the table of factors and usage examples; `frames.adoc` documents the covariance conversion; `CHANGELOG.md` is updated." | `/iru-update-docs`; `iru-build-docs` | Task 7, Task 9 | none |

## Current code state

- Java 21 Maven library, single module, no wrapper, no `module-info.java`.
- `averaging/PositionAverager`: results in a private record `Result` (position, ecefPosition, covariance in NED axes,
  meanFactor, geodesic...). `getCovariance()`, `getEcefCovariance()`, `getAverageCovariance()`, `getAccuracy3D()`,
  `getHorizontalAccuracy()`. A private static `rotate(Matrix rotation, Matrix covariance)` computes `R Σ Rᵀ` and
  symmetrizes; it is used by `getEcefCovariance()` and `estimateEcef()`. A private
  `MIN_DISTANCE_TO_EARTH_CENTER = 43000.0` is used by `setEcefPositions` and `estimateEcef`.
- `frames/converters/NEDtoECEFPositionConverter.convertNEDtoECEF(NEDPosition, ECEFPosition)` and
  `ECEFtoNEDPositionConverter.convertECEFtoNED(ECEFPosition, NEDPosition)`: static, plus instance `convert(...)`. WGS84.
- `frames/CoordinateTransformation.ecefToNedMatrix(lat, lon)` and `nedToEcefMatrix(lat, lon)`: radians in, 3x3 out.
- `geodesic/Geodesic`: `inverse(NEDPosition, NEDPosition)` read with `getDistanceMeters()` and `getInitialAzimuth()`
  (radians); `destination(lat, lon, azimuth, distance)` in radians and meters, read with `getEndLatitude()` and
  `getEndLongitude()` (radians); `distance`, `area(List)`, `perimeter(List)`; `Geodesic.WGS84`.
- `Accuracy2D`, `Accuracy3D` (root package): `(Matrix)` and `(Matrix, confidence)` constructors keep the given matrix, so
  give them a copy. `setStandardDeviationFactor(1.0)`, `toEllipse()` (`getSemiMajorAxis()`, `getSemiMinorAxis()`,
  `getRotationAngle()`: angle of the major axis from the first axis, so from north towards east), `toEllipsoid()`
  (`getSemiAxesLengths()` in descending order, and `getRotation().asInhomogeneousMatrix()`, whose columns are the
  directions; its determinant can be -1).
- `com.irurueta.statistics.ChiSqDist.cdf(x2, nu)` and `invcdf(p, nu)`: static, `MaxIterationsExceededException` checked.
  Checked factors `sqrt(invcdf(p, n))` for n = 1, 2, 3: 68.27%: 1.0000, 1.5152, 1.8780; 95%: 1.9600, 2.4477, 2.7955;
  99%: 2.5758, 3.0349, 3.3682. Extreme confidences (`Double.MIN_VALUE`, `Math.nextDown(1.0)`) give finite values.
- Test style precedent: `PositionAveragerCovarianceTest` (fixed seeds, `GaussianRandomizer`, known covariance samples).
- Quality gates at `mvn verify`: Checkstyle (120 columns, Javadoc on every member, `MagicNumber`, visibility order,
  contiguous overloads), PMD, CPD (`cpd-exclusions.txt`) and SpotBugs.

## Implementation steps

For every task: follow `CLAUDE.md` (member order, `final`, `var`, test names `methodBeingTested_whenCondition_expectedResult`,
package-private tests) and add the license header used by the rest of the files. Run tests through the `iru-gate-runner`
agent with the `iru-java-test` skill, scoped to the classes of the task.

### Group 1 — Parallelizable: yes

- [x] Task 1. **Add the converters of position and covariance between NED and ECEF** _(java)_ — the two covariance converters and their tests, `ECEFtoNEDPositionConverter`, `PositionAverager`; tests in the two covariance converter tests (14 and 15 cases) and unchanged `PositionAverager` tests; line/branch coverage: NEDtoECEF 92.9%/100% (uncovered: unreachable-exception catch), ECEFtoNED 100%, `ECEFtoNEDPositionConverter` and `PositionAverager` 100%/100%; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 1.1. Move `MIN_DISTANCE_TO_EARTH_CENTER` (43000.0 m, with its Javadoc) from `PositionAverager` to
    `frames/converters/ECEFtoNEDPositionConverter` as a public constant, and use it from `PositionAverager`.
  - [x] Task 1.2. Create `frames/converters/NEDtoECEFPositionCovarianceConverter.java` and
    `ECEFtoNEDPositionCovarianceConverter.java`, with the structure of the position converters:
    ```java
    public void convert(NEDPosition source, Matrix sourceCovariance, ECEFPosition destination, Matrix destinationCovariance);
    public static void convertNEDtoECEF(NEDPosition source, Matrix sourceCovariance, ECEFPosition destination,
                                        Matrix destinationCovariance);
    /** Rotates only the covariance, for axes at the given latitude and longitude (radians). */
    public static void convertCovarianceNEDtoECEF(double latitude, double longitude, Matrix source, Matrix destination);
    ```
    and the symmetric `convertECEFtoNED` and `convertCovarianceECEFtoNED`. `Σ_e = C Σ_n Cᵀ` with `nedToEcefMatrix`,
    `Σ_n = C Σ_e Cᵀ` with `ecefToNedMatrix` at the converted position, then `symmetrize()`. The destination matrix is
    resized if needed and can be the source one. Share the product in one package-private static helper.
  - [x] Task 1.3. Validation (`IllegalArgumentException`): covariance of 3x3, and position not within 43 km of the center
    of the Earth, checked on its ECEF coordinates in both directions (reject NaN norms too). Check before writing any
    destination. The covariance-only methods check only the size.
  - [x] Task 1.4. Javadoc: Groves (2013), equation (2.150), units, WGS84, and that at a pole the NED axes are those of the
    longitude obtained in the conversion.
  - [x] Task 1.5. Replace the private `rotate` of `PositionAverager` with the covariance-only methods in
    `getEcefCovariance()` and `estimateEcef()`. Existing tests must pass unchanged.
  - [x] Task 1.6. Add `NEDtoECEFPositionCovarianceConverterTest` and `ECEFtoNEDPositionCovarianceConverterTest`: round trips
    from NED and from ECEF at 41º, at longitude 180º and next to it on both sides, and at both poles (at a pole compare
    ECEF covariances); trace and eigenvalues preserved; exact symmetry; hand-computed case at latitude 0 and longitude 0
    (north is z, east is y, down is -x); static and instance methods agree; destination equal to source; resized
    destination; wrong sizes; positions within 43 km, given as ECEF and as NED.
- [x] Task 2. **Add the package-private `PrincipalAxes` helper** _(java)_ — `averaging/PrincipalAxes.java`, `PrincipalAxesTest.java`; 45 tests; 96.7% line / 100% branch coverage (checked-exception catches consolidated into one private helper with the Group 3 run; 2 wrong-size tests added); no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 2.1. Create `averaging/PrincipalAxes.java`, package-private, final and immutable, for 2 or 3 dimensions:
    ```java
    /** Valid when finite, symmetric within 1e-12 of the largest element, and positive semi-definite. */
    static boolean isValidCovariance(Matrix covariance);
    static PrincipalAxes of2D(Matrix covariance); // from Accuracy2D.toEllipse()
    static PrincipalAxes of3D(Matrix covariance); // from Accuracy3D.toEllipsoid()
    double[] standardDeviations();                // copy, descending
    Matrix directions();                          // copy, one unit direction per column
    /** Squared Mahalanobis distance, or infinity when it leaves the directions with spread. */
    double squaredDistance(double[] offset, double tolerance);
    /** sqrt(ChiSqDist.invcdf(confidence, dimensions)); IllegalArgumentException outside (0, 1) or NaN. */
    static double factor(double confidence, int dimensions);
    /** ChiSqDist.cdf, and 1 for infinity. */
    static double confidence(double squaredDistance, int dimensions);
    ```
    Use the accuracies with a standard deviation factor of 1, and give them copies of the matrices. Checked exceptions that
    cannot happen after validation become `IllegalStateException`.
  - [x] Task 2.2. `isValidCovariance` uses `Utils.isSymmetric` with the relative tolerance and
    `Utils.isSymmetricPositiveSemiDefinite` on the matrix plus `1e-14 * trace` in the diagonal. The Javadoc says why.
  - [x] Task 2.3. `squaredDistance` projects the offset on each direction. With spread (variance above 1e-14 times the
    largest) it adds `(projection / sigma)²`. Without spread it adds nothing when the projection is not larger than
    `tolerance`, and otherwise the result is `Double.POSITIVE_INFINITY`. It is never `NaN`. The Javadoc says why
    `MultivariateNormalDist` is not used.
  - [x] Task 2.4. Add `PrincipalAxesTest`: factors of the issue for 1, 2 and 3 dimensions; invalid confidences (0, 1,
    negative, above 1, NaN); diagonal, correlated, repeated, rank 2, rank 1 and zero covariances; rotated singular ones;
    `diag(1, -1, 2)`, `[[0,1,0],[1,0,0],[0,0,1]]`, NaN, infinite and asymmetric matrices rejected; squared distance
    against `MultivariateNormalDist.squaredMahalanobisDistance` for a full rank covariance; confidence of infinity is 1;
    `factor` and `confidence` are inverse.

### Group 2 — Parallelizable: no — Tasks 3, 4 and 5 all edit `PositionWithCovariance.java`

- [x] Task 3. **Add the `PositionWithCovariance` value type, its conversions and its axes (R1, R2, R5)** _(java)_ — `averaging/PositionWithCovariance.java`, `PositionWithCovarianceTest.java` (41 tests), `package-info.java`; `PositionWithCovariance` 96.1% line / 97.6% branch coverage (class total), full suite (2203 tests) passed, no Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 3.1. Create `averaging/PositionWithCovariance.java`, public, final and immutable, with constructors
    `(NEDPosition, Matrix)`, `(NEDPosition, Matrix, Geodesic)`, `(ECEFPosition, Matrix)` and
    `(ECEFPosition, Matrix, Geodesic)`. The type of the position gives the frame of the axes. It keeps the NED and ECEF
    positions, the NED and ECEF covariances, the `FrameType` and the geodesic. Everything is copied in and out.
    Validation (`IllegalArgumentException`): arguments not null; finite coordinates; latitude within [-π/2, π/2]; not
    within 43 km of the center of the Earth; covariance 3x3 and valid by `PrincipalAxes.isValidCovariance`, then
    symmetrized.
  - [x] Task 3.2. Getters: `getFrameType()`, `getGeodesic()`, `getNedPosition()`, `getEcefPosition()`, `getCovariance()` (in
    the axes of the frame), `getNedCovariance()`, `getEcefCovariance()`. `toEcef()` and `toNed()` return this value with
    the other axes, or this instance when it already has them; they keep the geodesic and do not validate again. The
    class Javadoc says that the frame only changes how the residuals of R4 are computed.
  - [x] Task 3.3. Axes: `getAccuracy3D(confidence)` and `getHorizontalAccuracy(confidence)`, new accuracies with the
    confidence set; `getSemiAxesLengths(confidence)` (descending, 3D factor, meters) and
    `getSemiAxesLengthsAsDistances(confidence)`; `getNedSemiAxesDirections()` and `getEcefSemiAxesDirections()`, 3x3 with
    one unit direction per column in the order of the lengths. The Javadoc says that the signs are arbitrary, and that the
    directions are not unique for equal lengths.
  - [x] Task 3.4. Horizontal axes: `getHorizontalSemiMajorAxis(confidence)`, `getHorizontalSemiMinorAxis(confidence)` (2D
    factor, from `Accuracy2D`), with `...AsDistance` variants, and `getMajorAxisAzimuth()` (radians, clockwise from north,
    within [0, π)) with `getMajorAxisAzimuthAngle()`.
  - [x] Task 3.5. Standard deviations (one sigma): `getNorthStandardDeviation()`, `getEast...`, `getDown...`, `getX...`,
    `getY...`, `getZ...`, each with an `...AsDistance` variant. A variance that rotation left slightly negative counts as 0.
  - [x] Task 3.6. Add `PositionWithCovarianceTest` with the R1, R2 and R5 cases of the issue: round trips, agreement of
    both frames, defensive copies, each invalid argument, diagonal covariance, lengths against `getAccuracy3D`,
    `Σ v = λ v` in both frames, directions related by `nedToEcefMatrix`, azimuth of the major axis for correlations of both
    signs and for north and east, factors of the issue in 2D and 3D, and singular covariances with a zero semi-axis.
- [x] Task 4. **Add the distances over the geodesic (R3)** _(java)_ — `PositionWithCovariance.java`, `PositionWithCovarianceDistanceTest.java` (44 tests); `PositionWithCovariance` 96.1% line / 97.6% branch coverage (class total), full suite (2203 tests) passed, no Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 4.1. `getRadius(azimuth, confidence)`: `k / sqrt(uᵀ Σ_h⁻¹ u)` with the 2D factor, through
    `PrincipalAxes.squaredDistance` of the unit vector, with 1e-7 as tolerance. It is 0 when the azimuth has no spread.
    `getAzimuthInterval(azimuth, confidence)`: `k sqrt(uᵀ Σ_h u)` with the 1D factor. Azimuth in radians and finite. Each
    has an overload taking an `Angle` and returning a `Distance`. The Javadoc explains the difference between both, and
    that they are distances on the ellipsoid, at zero height.
  - [x] Task 4.2. `getBoundary(confidence, numberOfPositions)`: list of `NEDPosition` at the height of the mean, for
    `t = 2πi/n`: offsets `(a cos t, b sin t)` along the major and minor axes, their azimuth and length, and
    `geodesic.destination`. At least 3 positions, counter-clockwise, first position not repeated.
  - [x] Task 4.3. Add `PositionWithCovarianceDistanceTest` with the R3 cases of the issue, and: positive `Geodesic.area`
    close to `π a b`; every boundary position at `getRadius` of its own azimuth; a region across the ±180º meridian; a mean
    next to a pole with the pole inside, and a mean at the pole; rank 1 and zero covariances; invalid azimuths, confidences
    and numbers of positions.
- [x] Task 5. **Add the containment test (R4)** _(java)_ — `PositionWithCovariance.java`, `PositionWithCovarianceContainmentTest.java` (36 tests); `PositionWithCovariance` 96.1% line / 97.6% branch coverage (class total), full suite (2203 tests) passed, no Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 5.1. For `NEDPosition` and `ECEFPosition` arguments: `contains(position, confidence)` (3D),
    `containsHorizontally(position, confidence)` (2D), `getSquaredMahalanobisDistance(position)`,
    `getHorizontalSquaredMahalanobisDistance(position)`, `getConfidenceLevel(position)` and
    `getHorizontalConfidenceLevel(position)`. Positions follow the validation of the constructor.
  - [x] Task 5.2. Residual in NED axes. With `LOCAL_NAVIGATION_FRAME`: `s cos α`, `s sin α` from `geodesic.inverse` at the mean,
    and `mean height - height`. With `EARTH_CENTERED_EARTH_FIXED_FRAME`: the Cartesian difference rotated into the NED axes at
    the mean, which gives the same distance as in ECEF axes and also the horizontal one.
  - [x] Task 5.3. Tolerance in directions without spread: the larger of 1e-6 m (above the rounding error of ECEF
    conversions) and 1e-7 times the largest standard deviation (the square root of the relative threshold). Document it.
  - [x] Task 5.4. Javadoc: the dimension of each confidence; Pennec (2006), Definition 7 and Theorem 7; the two questions
    ("is this position consistent with the cloud?" with the covariance of the positions, "is this position consistent
    with the estimated average?" with the covariance of the mean); singular covariances.
  - [x] Task 5.5. Add `PositionWithCovarianceContainmentTest` with the R4 cases of the issue: 20000 samples with a fixed
    seed, at 68.27%, 95% and 99%, fraction inside within 4 binomial standard deviations, in 2D and 3D, in both frames, at
    41º, next to the ±180º meridian and at 89.9º; mean always inside; boundary positions of Task 4 inside at a slightly
    larger confidence and outside at a slightly smaller one; same answer for `NEDPosition` and `ECEFPosition`; rank 2,
    rank 1 and zero covariances, positions in and out of their range, infinite squared distance with confidence level 1;
    invalid arguments.

### Group 3 — Parallelizable: yes

- [x] Task 6. **Return the value type from `PositionAverager`** _(java)_ — `PositionAverager.java`, `PositionAveragerCovarianceTest.java`; tests in PositionAveragerCovarianceTest (15 new cases); `PositionAverager` 100% line/branch coverage; full suite (2220 tests) passed; no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 6.1. Add `getPositionWithCovariance()` (covariance of the positions) and `getPositionWithAverageCovariance()`
    (covariance of the mean), in NED axes at the mean and with the geodesic of the estimation, or `null` when there are no
    results. The Javadoc states which question each one answers, and recommends `toEcef()` for the `ECEF` method.
  - [x] Task 6.2. Add to `PositionAveragerCovarianceTest`: `null` before estimating; with the three methods, position and
    covariances equal to the existing getters, `getEcefCovariance()` included; the covariance of the mean in ECEF axes
    is `getEcefCovariance()` times the ratio of traces; accuracies equal to `getAccuracy3D()` and
    `getHorizontalAccuracy()` at the same confidence; the custom geodesic is kept; one single position.

### Group 4 — Parallelizable: no — the build of Task 8 checks the Javadoc fixed by Task 7

- [x] Task 7. **Audit the Javadoc of the new code** _(java)_ — precision edits in `PositionWithCovariance` and `ECEFtoNEDPositionCovarianceConverter`; `package-info.java` already mentions `PositionWithCovariance`; `mvn javadoc:jar` passes (only the project-wide default-constructor warning, as no converter declares one).
  - [x] Task 7.1. Run `iru-java-javadoc` on the new and changed classes. Check that every confidence states its dimension,
    the units, axes order, exceptions and citations. Mention `PositionWithCovariance` in `averaging/package-info.java`.
- [x] Task 8. **Run the full build** — `mvn clean verify` passed: 2221 tests, 0 failures, no Checkstyle/PMD/CPD/SpotBugs violations. Line/branch coverage: `PositionWithCovariance` 96.1%/97.6%, `PrincipalAxes` 96.7%/100%, `NEDtoECEFPositionCovarianceConverter` 100%/100%, `ECEFtoNEDPositionCovarianceConverter` 100% (no branches).
  - [x] Task 8.1. Run `mvn clean verify` through `iru-gate-runner`: all tests pass, and Checkstyle, PMD, CPD and SpotBugs
    report no violation. Do not use `-Dquality.skip`. Prefer fixing CPD duplications to excluding them.
  - [x] Task 8.2. Check in the JaCoCo report that the new classes have at least 95% line and 85% branch coverage.

### Group 5 — Parallelizable: yes

- [x] Task 9. **Update the documentation** — `averaging.adoc` (Confidence regions), `frames.adoc` (covariance conversion), `reference.adoc`, `CHANGELOG.md`; the 8 new Java examples compiled and ran against `target/classes`; Antora build and Pagefind index clean, no broken anchors, 4 Mermaid diagrams passed.
  - [x] Task 9.1. Run `/iru-update-docs` for the changes of this branch (target: antora), with:
    - `averaging.adoc`: a section on confidence regions with the table of factors of the issue, the semi-axes, the radius
      along an azimuth against the 1D interval, the boundary, the containment test with its two questions, singular
      covariances, and usage examples that compile. Update the "Singular covariances" limit and the API reference list.
    - `frames.adoc`: the two new converters in the table and the formulas of the covariance conversion.
    - `reference.adoc`: add Definition 7 and Theorem 7 to the entry `bib-pennec2006`.
  - [x] Task 9.2. `CHANGELOG.md`, Unreleased, Added: `PositionWithCovariance`, the new getters of `PositionAverager`, the two
    converters and the public constant. Leave `whats-new.adoc` for the release, as in issue #48.
  - [x] Task 9.3. Build the site with `iru-build-docs` and fix broken cross references.
