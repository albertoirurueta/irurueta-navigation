# Implementation Plan

## Task summary

Source: GitHub issue #37
Base branch: develop
Evidence: none

Add position-only conversions between geodetic coordinates (latitude, longitude, height) and ECEF that write into a
given instance and create no object per call, are finite at the poles, and give the same results as the existing
converters. They unblock albertoirurueta/irurueta-android-navigation-inertial#111. Ships in 1.9.0, which is already the
development version.

Choices made on the user's behalf:
- **Two new classes, `NEDtoECEFPositionConverter` and `ECEFtoNEDPositionConverter`**, in `frames.converters`, with the
  same shape as the existing ones (instance `convert`, static `convertNEDtoECEF` / `convertECEFtoNED`). The issue asks
  that the public API of the existing converters does not change, so no overloads are added to them.
- **The formulas live only in the new classes.** The position and velocity converters delegate to them, which guarantees
  identical results.
- **The optional requirement is included**: the position and velocity converters rotate the velocity with scalars and
  become allocation-free.
- **`ECEFtoNEDFrameConverter` also delegates its position**, because its copy of the formula gives NaN on the polar axis
  too. It still allocates (attitude matrices). `NEDtoECEFFrameConverter` has no such defect and is not touched.
- **Only the exact polar axis (`x = y = 0`) gets a special case.** Between about 1 cm and 1 m from the axis the existing
  formula loses up to about 15 cm of horizontal position near the surface by cancellation (measured while planning). Correcting that would
  break "numerically identical to the existing converters", so it is documented in Javadoc and left as it is.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "For random positions, the new conversions equal the position results of `NEDtoECEFPositionVelocityConverter.convertNEDtoECEF` and `ECEFtoNEDPositionVelocityConverter.convertECEFtoNED`." | unit tests `NEDtoECEFPositionConverterTest`, `ECEFtoNEDPositionConverterTest`, written and passing before the delegation of Group 2 | Task 1.2, Task 2.2 | text |
| 2 | "Latitude 0, longitude 0, height 0 gives (6378137, 0, 0) m; latitude 90 degrees gives (0, 0, 6356752.314) m to 1 mm, and both convert back to the same geodetic position (at the pole: latitude and height; longitude is arbitrary but finite)." | the same unit tests | Task 1.2, Task 2.2 | text |
| 3 | "A round trip geodetic -> ECEF -> geodetic returns the same point to under 1 mm at latitudes of 0, ±45, ±80 and ±90 degrees and heights from -1000 to 10000 m." | unit test `ECEFtoNEDPositionConverterTest` | Task 2.2 | text |
| 4 | "A test shows that no object is allocated per call." | unit tests measuring thread allocated bytes | Task 1.2, Task 2.2, Task 3.2, Task 4.2 | text |
| 5 | "Javadoc states units, the equations used and the behaviour at the poles." | Javadoc audit and build | Task 1.1, Task 2.1 | none |
| 6 | "Released in the next version (1.9.0)." | `pom.xml` is at 1.9.0-SNAPSHOT; entry under `[Unreleased]` in `CHANGELOG.md`; manual: the release itself is done with `/iru-release` | Task 6 | none |
| 7 | derived: the public API and the results of the existing converters do not change | existing tests unmodified and passing; velocity compared with the matrix computation | Task 3, Task 4, Task 5 | text |

## Current code state

- Single-module Maven library (Java 21, JUnit 5). Converters in `src/main/java/com/irurueta/navigation/frames/converters`.
- `NEDtoECEFPositionVelocityConverter.convertNEDtoECEF(double...)`: position with (2.105) and (2.112) in primitives, then
  a 3x3 matrix from `CoordinateTransformation.nedToEcefMatrix`, a 3x1 `Matrix` and `multiplyAndReturnNew` for (2.73).
- `ECEFtoNEDPositionVelocityConverter.convertECEFtoNED(double...)`: Borkowski closed form, (2.113) and (C.29) to (C.38),
  then the same kind of matrix product with `ecefToNedMatrix`. With `x = y = 0`, `beta` is 0 and latitude and height are
  NaN. `ECEFtoNEDFrameConverter.convertECEFtoNED` holds a second copy of the formula with the same defect.
- `Matrix.setElementAtIndex` is column-major. The ECEF to NED rotation by rows is
  `[-sinLat*cosLong, -sinLat*sinLong, cosLat]`, `[-sinLong, cosLong, 0]`, `[-cosLat*cosLong, -cosLat*sinLong, -sinLat]`,
  and NED to ECEF is its transpose.
- `NEDPosition` and `ECEFPosition` `setCoordinates(double, double, double)` only assign fields.
- Measured with a standalone copy of the formulas: worst round trip error of 0.009 mm over 2 million random points
  between -1000 and 10000 m. Geodetic ±90 degrees already round trips, since `cos(PI / 2)` leaves `beta` near 1e-10.
- Checkstyle, PMD, CPD and SpotBugs `check` goals run in `verify` and fail the build. `cpd-exclusions.txt` lists tolerated
  duplications by exact set of classes.
- Every Maven run regenerates the tracked `src/main/resources/com/irurueta/navigation/build-info.properties`: restore it
  with `git checkout --` and never commit it. Never commit `.DS_Store` files.

Run tests, coverage and quality through the `iru-gate-runner` agent (`iru-java-test`, `iru-java-coverage`,
`iru-java-code-quality`), never inline.

## Implementation steps

### Group 1 — Position converters (Parallelizable: no — Task 2's round trip tests use the converter and the test helper of Task 1)

- [x] Task 1. Add `NEDtoECEFPositionConverter` _(java)_
  - [x] Task 1.1. Create `src/main/java/com/irurueta/navigation/frames/converters/NEDtoECEFPositionConverter.java`, with the
    license header, the `EARTH_EQUATORIAL_RADIUS_WGS84` and `EARTH_ECCENTRICITY` constants like its siblings, and:
    ```java
    public void convert(NEDPosition source, ECEFPosition destination)
    public void convert(double latitude, double longitude, double height, ECEFPosition destination)
    public static void convertNEDtoECEF(NEDPosition source, ECEFPosition destination)
    public static void convertNEDtoECEF(double latitude, double longitude, double height, ECEFPosition destination)
    ```
    Copy the position expressions of `NEDtoECEFPositionVelocityConverter` literally, so results are bit for bit equal.
    Javadoc states units (radians, meters), equations (2.105) and (2.112), behaviour at the poles (x and y are zero up to
    rounding, whatever the longitude) and that no object is created.
  - [x] Task 1.2. Create `NEDtoECEFPositionConverterTest`: constants; all four methods agree; random latitudes in ±90
    degrees, longitudes in ±180 degrees and heights from -1000 to 10000 m equal the position of
    `NEDtoECEFPositionVelocityConverter` with a tolerance of 0.0; (0, 0, 0) gives (6378137, 0, 0); latitude ±90 degrees
    gives (0, 0, ±6356752.314) to 1 mm; no allocation per call.
    For the last one add a package-private test helper `AllocationMeasurer` in the same test package, based on
    `com.sun.management.ThreadMXBean.getCurrentThreadAllocatedBytes()`: warm up, run the call many times (e.g. 100,000),
    and assert that total allocated bytes are fewer than the number of calls, i.e. less than one byte per call. Skip with
    an assumption if the JVM does not support the measurement. Include a check that the helper does detect a call that
    allocates, storing the object in a field so that it is not optimized away.
  _Task 1: NEDtoECEFPositionConverter; NEDtoECEFPositionConverterTest (8 tests) and AllocationMeasurer; 100% line coverage; 0 bytes allocated in 100,000 calls; no Checkstyle/PMD/SpotBugs issues; CPD reports a temporary duplication with the matching position and velocity converter, expected until Group 2 delegates to the new class (no exclusion added)._
- [x] Task 2. Add `ECEFtoNEDPositionConverter` _(java)_
  - [x] Task 2.1. Create `ECEFtoNEDPositionConverter.java` in the same package, with the same constants and the four
    equivalent methods (`convert`, `convertECEFtoNED`; sources `ECEFPosition` or `x, y, z`; destination `NEDPosition`).
    Copy the position expressions of `ECEFtoNEDPositionVelocityConverter` literally, and before dividing by `beta` add:
    ```java
    if (beta == 0.0) {
        // On the polar axis equations (C.29) to (C.38) are singular
        destination.setCoordinates(Math.copySign(Math.PI / 2.0, z), longitude, Math.abs(z) - polarRadius);
        return;
    }
    ```
    where `polarRadius` is `EARTH_EQUATORIAL_RADIUS_WGS84 * Math.sqrt(1.0 - ecc2)`, as in (C.38). Javadoc states units,
    equations (2.113) and (C.29) to (C.38), that no object is created, and the behaviour at the poles: latitude ±PI/2,
    height along the axis, longitude arbitrary but finite (`Math.atan2(y, x)`), Earth's center resolved as a point of the
    polar axis, and a horizontal error of up to about 15 cm within about 1 m of the axis.
  - [x] Task 2.2. Create `ECEFtoNEDPositionConverterTest`: constants; all four methods agree; random positions in both
    hemispheres equal the position of `ECEFtoNEDPositionVelocityConverter` with a tolerance of 0.0; exact axis
    `(0, 0, ±z)`, also with negative zeros, gives ±90 degrees, the right height and a finite longitude; Earth's center is
    finite and converts back to the center; the equator with `z = 0`; the reference points of criterion 2 convert back;
    round trip under 1 mm for latitudes 0, ±45, ±80 and ±90 degrees, several longitudes and heights -1000, 0, 1000 and
    10000 m, comparing latitude (scaled by Earth's radius), longitude (scaled by the distance to the axis) and height,
    with longitude only required to be finite at the poles; no allocation per call, off and on the axis.
  _Task 2: ECEFtoNEDPositionConverter; ECEFtoNEDPositionConverterTest (22 tests); 100% line and branch coverage; round trip worst 0.000007 mm on the test grid, 0.72 mm over 2 million random points; 0 bytes allocated in 100,000 calls; no Checkstyle/PMD/SpotBugs issues; CPD reports a temporary duplication with the matching position and velocity converter, expected until Group 2 delegates to the new class (no exclusion added)._

### Group 2 — Reuse in the existing converters (Parallelizable: yes)

- [x] Task 3. Make `NEDtoECEFPositionVelocityConverter` allocation-free _(java)_ — `NEDtoECEFPositionVelocityConverter` delegates the position and rotates with scalars; 3 tests added (velocity equal to the matrix product at 0.0 tolerance, no allocation); 100% line coverage (no branches); no Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 3.1. In `convertNEDtoECEF(double...)`, delegate the position to `NEDtoECEFPositionConverter` and rotate the
    velocity with (2.73) using scalar products, in the same summation order as `Matrix.multiplyAndReturnNew`. Remove the
    `try`/`catch` and unused imports. Signatures do not change.
  - [x] Task 3.2. In `NEDtoECEFPositionVelocityConverterTest`, add a test comparing the velocity with
    `CoordinateTransformation.nedToEcefMatrix(...).multiplyAndReturnNew(...)` for random values, and a no-allocation
    test. Existing tests are not modified.
- [x] Task 4. Make `ECEFtoNEDPositionVelocityConverter` allocation-free _(java)_ — `ECEFtoNEDPositionVelocityConverter` delegates the position and rotates with scalars; 3 tests added (matrix comparison at 0.0 tolerance, polar axis, no allocation); 100% line coverage (no branches); no Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 4.1. In `convertECEFtoNED(double...)`, delegate the position to `ECEFtoNEDPositionConverter`, read latitude
    and longitude back from the destination, and rotate the velocity with scalar products as in Task 3.1. Add to the
    Javadoc that results are finite on the polar axis. Signatures do not change.
  - [x] Task 4.2. In `ECEFtoNEDPositionVelocityConverterTest`, add a test comparing the velocity with the matrix
    computation, a test with finite position and velocity on the polar axis (velocity norm preserved), and a
    no-allocation test. Existing tests are not modified.
- [x] Task 5. Fix the polar axis in `ECEFtoNEDFrameConverter` _(java)_ — `ECEFtoNEDFrameConverter` delegates the position; polar axis test added (north and south); 97.6% line coverage (no branches); no Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 5.1. In `convertECEFtoNED(ECEFFrame, NEDFrame)`, replace the copy of the formula with a call to
    `ECEFtoNEDPositionConverter`. The rest of the method does not change.
  - [x] Task 5.2. In `ECEFtoNEDFrameConverterTest`, add a test with a frame on the polar axis, checking finite position,
    velocity and attitude. Existing tests are not modified.

After this group, run `mvn verify` through `iru-gate-runner`: all tests pass, coverage does not decrease, and Checkstyle,
PMD, CPD and SpotBugs report nothing new. If CPD reports a duplication made only of the overload Javadoc of the converters,
add one narrow line with its reason to `cpd-exclusions.txt`.

### Group 3 — Documentation (Parallelizable: yes)

- [x] Task 6. Document the new converters, running `/iru-update-docs`
  - [x] Task 6.1. `CHANGELOG.md`, `[Unreleased]`: Added (the two converters), Changed (position and velocity converters no
    longer allocate), Fixed (NaN latitude and height on the polar axis).
  - [x] Task 6.2. `docs/modules/ROOT/pages/frames.adoc`: add the converters to the "Frame converters" table, and to the
    "ECEF to NED" section the polar axis case and a short example. Update `whats-new.adoc` if it has a section for 1.9.0.
  _Task 6: `CHANGELOG.md` `[Unreleased]` (Added, Changed, Fixed) and `docs/modules/ROOT/pages/frames.adoc` (converters table, polar axis case, example, API links); `whats-new.adoc` has no 1.9.0 section, so left unchanged. Antora site build succeeded; Mermaid diagrams not render-checked (no Chrome for puppeteer)._
