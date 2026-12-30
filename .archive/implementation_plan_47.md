# Implementation Plan

## Task summary

Source: GitHub issue #47
Base branch: develop
Evidence: text; target: pr

Simplify the API to get geodesic distances. Keep the GeographicLib port as the low-level layer, with the same numerics, and
add named, unit-aware methods on top of it (points 1 to 6 of the issue). Then clean up the low-level API with breaking
changes (point 7). Both steps go in one branch and one pull request that closes the issue (decided by the user), additive
groups first. The signatures, the table of getters and the decisions are in the issue: **read it before each task**
(`gh issue view 47`).

Choices made without asking:

- **The unchecked `Geodesic` constructor is done first (Task 1), although it belongs to point 7.** With it, `WGS84` is simply
  `new Geodesic(...)`, never `null`. Doing it later would need a private constructor that is thrown away in the same PR.
- **`WGS84` stays the first static field of `Geodesic`.** It is initialized before `TOL0`, `TOL2` and `TINY`, so its `etol2`
  is 0.0 instead of 3.64e-8 and the "really short line" branch never runs for it. This is an existing defect, but fixing it
  changes results (up to 2.7 nm in distance), which the issue excludes. Do not fix it here; report it.
- **The `int` mask and `arcmode` variants are renamed when they become package-private**: `genDirect`, `genInverse`,
  `genPosition` (`genDirectLine`, `genSetDistance` and `genDistance` keep their names). As package-private overloads of public
  methods they would break either `OverloadMethodsDeclarationOrder` or `MethodVisibilityOrder`.
- **Lines created with a `Set<GeodesicOutput>` always include `DISTANCE_IN` internally.** The enum does not expose it, and
  without it `position(distance)` could not work. `inverseLine` therefore always includes `DISTANCE`, as it already does
  whenever `DISTANCE_IN` is given.
- **`position(s12)` and `arcPosition(a12)`, without outputs, never throw.** They return the standard outputs that the line
  supports, because the caller does not ask for a specific one. Only the overloads with a `Set` throw.
- **`Angle` overloads convert to degrees directly**, not through radians, so values given in degrees reach the port
  unchanged. `LocationUtils` uses them, which keeps its results bit by bit equal (its tests compare with tolerance 0.0).
- **`LocationUtils.distanceBetween*` now throw `IllegalArgumentException` for an invalid latitude or a non-finite input**,
  because they delegate to the new methods. `distanceAndBearing` needs three results of one solution, so it keeps
  `inverse(...)` in degrees and its `NaN` behaviour. Both facts go in the Javadoc and the changelog.
- **The three `distanceAndBearing` overloads are deprecated**, not only the `double[]` one: the other two only exist to
  return the deprecated `BearingDistance`.
- **`PolygonArea.setGeodesic` and `setPolyline` throw `IllegalStateException` once there are points** (call `clear()` first),
  because accumulated values would be wrong. The two options that only affect results can change at any time.
- **`area(...)` is signed**, positive for counter-clockwise polygons, as `PolygonArea.compute()`.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "`Geodesic` exposes `distance`, `initialAzimuth`, `finalAzimuth` and `destination` with `double` (radians and meters), `Angle`/`Distance` and `NEDPosition` overloads, returning the same values as `inverse`/`direct` for the same inputs once converted from degrees." | unit test `GeodesicNamedMethodsTest` | Task 3 | text |
| 2 | "`GeodesicData` exposes the descriptive and unit-aware getters of point 3, returning the same values as the symbolic ones, with angles converted from degrees to radians in the `double` getters." | unit test `GeodesicDataTest` | Task 2 | text |
| 3 | "`Geodesic` exposes `pathLength`, `perimeter` and `area`, matching `PolygonArea` results." | unit test `GeodesicPathTest` | Task 4 | text |
| 4 | "The new methods throw `IllegalArgumentException` for latitudes outside [-π/2, π/2] and for non-finite inputs." | unit tests `GeodesicNamedMethodsTest`, `GeodesicPathTest` | Task 3, Task 4 | text |
| 5 | "`Geodesic.WGS84` needs no null check: the `//noinspection all` comments and the `assertNotNull(Geodesic.WGS84)` calls are removed." | `git grep`; full test run | Task 1, Task 11 | text |
| 6 | "`LocationUtils` delegates to `Geodesic`, keeps and documents degrees, and deprecates the `double[]` overload and `BearingDistance`." | unit test `LocationUtilsTest` | Task 5 | text |
| 7 | "Existing `geodesic` tests pass unchanged (no numerical change in the port)." | existing tests; bitwise comparison with `develop` | Task 1, Task 11 | text |
| 8 | "No public method of the `geodesic` package takes or returns an `int` mask: they use `Set<GeodesicOutput>`, and `GeodesicMask` is package-private." | `javap -public` listing; unit tests | Task 6, Task 11 | text |
| 9 | "`GeodesicLine.position`/`arcPosition` throw `IllegalArgumentException` when asked for an output outside the capabilities of the line." | unit test `GeodesicLineTest` | Task 6 | text |
| 10 | "No public method of the `geodesic` package takes a `boolean arcmode`; `GeodesicLine.setArc` is public." | `javap -public` listing | Task 6, Task 11 | text |
| 11 | "`PolygonArea` is created through `PolygonArea.Builder`; `compute`, `testPoint` and `testEdge` take no boolean flags." | unit tests `PolygonAreaBuilderTest`, `PolygonAreaTest` | Task 7 | text |
| 12 | "`new Geodesic(a, f)` throws `IllegalArgumentException` for invalid ellipsoid parameters and `GeodesicException` no longer exists." | unit test `GeodesicTest`; `git grep` | Task 1 | text |
| 13 | "`GeodesicData`, `GnomonicData`, `PolygonResult` and `Pair` have no public setters." | `javap -public` listing | Task 8, Task 11 | text |
| 14 | "Existing `geodesic` tests are adapted to the new signatures only; expected values do not change." | review of the test diff | Task 6, Task 7, Task 11 | text |
| 15 | "`docs/modules/ROOT/pages/geodesic.adoc` and the README show the new usage, and `CHANGELOG.md` lists the additions, changes and removals." | manual: read the pages; Antora build | Task 9, Task 10 | none |

## Current code state

- Single-module Maven library, Java 21, no wrapper (`mvn`). Checkstyle, PMD, CPD (100 tokens, exceptions in
  `cpd-exclusions.txt`) and SpotBugs run at `mvn verify`. Lines are limited to 120 characters. `CLAUDE.md` has the coding
  conventions (visibility order, contiguous overloads, `final var`, test names, builders).
- Main code in `src/main/java/com/irurueta/navigation/geodesic` (below, without path), tests in the same package of
  `src/test/java`:
  - `Geodesic`: `WGS84` is built by `safeInstance`, which returns `null` on failure. The constructor throws the checked
    `GeodesicException`. `direct`, `arcDirect`, `directLine`, `arcDirectLine`, `inverse`, `inverseLine` and `line` have an
    overload with an `int` mask; `direct` and `genDirectLine` also one with `arcmode`. `inverseInt` is the private solver. All
    of them work in degrees; an invalid latitude gives `NaN` (`GeoMath.latFix`).
  - `GeodesicLine`: `position(boolean, double, int)` holds the computation and masks the request with `caps`. `lineInit` always
    adds `LATITUDE`, `AZIMUTH` and `LONG_UNROLL`. A distance is only accepted with `DISTANCE_IN`. `setArc` is package-private.
    A `protected` constructor takes the sine and cosine of the azimuth, `caps`, `arcmode` and point 3.
  - `GeodesicMask`: public constants, plus `protected` capability bits.
  - `PolygonArea(Geodesic, boolean)`: `compute`, `testPoint` and `testEdge` take `reverse` and `sign`; only `compute` has an
    overload without them, equal to `(false, true)`. `areasum` is `null` for polylines.
  - `Gnomonic` and `PolygonArea` call `inverse`, `direct`, `line` and `position` with `int` masks.
  - `GeodesicData`, `GnomonicData`, `PolygonResult`, `Pair`: a public setter after each getter, only used inside the package.
- `utils/LocationUtils` is the only main class outside the package that uses it. `BearingDistance` and `double[]` are its
  result holders. `utils/LocationUtilsTest` compares it with `inverse` with tolerance 0.0.
- `frames/NEDPosition`: latitude and longitude in radians, height in meters, no validation. `frames` does not depend on
  `geodesic`, so `geodesic` can import it without a cycle.
- irurueta-units: `new Angle(value, unit)`, `new Distance(value, unit)` (accept `NaN`), `setValue`, `setUnit`,
  `AngleConverter.convert(double, AngleUnit, AngleUnit)`, `DistanceConverter.convert(double, DistanceUnit, DistanceUnit)`.
  Converting π/2 radians gives exactly 90 degrees and back. No dependency has latitude/longitude or geodesic types.
- Builder precedent: `gnss/GNSSConfig.Builder` (public static `builder()`, private constructor, `build()` calls the setters).

## Implementation steps

Run tests through the `iru-gate-runner` agent with `iru-java-test`, scoped to the classes named in each task. Every new public
member needs Javadoc that states its units.

### Group 1 — Parallelizable: yes

- [x] Task 1. **Make `Geodesic.WGS84` never `null` and its constructor unchecked** _(java)_ — implemented (`Geodesic`, `LocationUtils`, `geodesic` tests and `LocationUtilsTest`; `GeodesicException` and its test deleted), tests updated. Validated: `Geodesic` 96.5% line / 86.1% branch, `LocationUtils` 98.9% / 84.8%; `mvn clean verify` passes (1834 tests). SpotBugs `SI_INSTANCE_BEFORE_FINALS_ASSIGNED`, caused by keeping `WGS84` first, is excluded for `Geodesic` only in `spotbugs-exclude.xml`.
  - [x] Task 1.1. In `Geodesic.java`, throw `IllegalArgumentException` with the same messages from the constructor, remove its
    `throws` clause and `safeInstance`, and declare:
    ```java
    public static final Geodesic WGS84 =
            new Geodesic(Constants.EARTH_EQUATORIAL_RADIUS_WGS84, Constants.EARTH_FLATTENING_WGS84);
    ```
    Keep `WGS84` as the first static field (see "Choices"). Do not reorder any static field.
  - [x] Task 1.2. Delete `GeodesicException.java` and `GeodesicExceptionTest.java`. Remove `throws GeodesicException` from the
    tests. In `GeodesicTest`, expect `IllegalArgumentException` and rename the test to
    `constructor_whenEllipsoidParametersAreValidOrInvalid_setsThemOrThrowsIllegalArgumentException`.
  - [x] Task 1.3. Remove every `assertNotNull(Geodesic.WGS84)` (tests of `geodesic` and `LocationUtilsTest`) with its unused
    import, and the three `//noinspection all` comments of `LocationUtils` next to `Geodesic.WGS84`. Leave the comments with
    the same text in `Geodesic`, `GeodesicLine` and `Gnomonic`: they are about parameter names. Change no expected value.
- [x] Task 2. **Add descriptive getters to `GeodesicData`** _(java)_ — implemented in `GeodesicData.java`, tests added in `GeodesicDataTest.java`. Validated: `GeodesicData` 100% line coverage (no branches), no new Checkstyle/PMD/SpotBugs issues.
  - [x] Task 2.1. In `GeodesicData.java`, add the getters of point 3 of the issue. `double` angle getters return
    `Math.toRadians(...)` of the symbolic field; `...Angle()` getters return a new `Angle` in radians; `getDistance()` a new
    `Distance` in meters; `getDistance(Distance result)` fills and returns `result`. Fields that were not computed stay `NaN`.
    ```java
    public NEDPosition getStartPosition(final NEDPosition result) {
        result.setCoordinates(getStartLatitude(), getStartLongitude(), 0.0);
        return result;
    }
    ```
    `getStartPosition` and `getEndPosition` set height 0.0 (a point on the ellipsoid) and say so in the Javadoc. The Javadoc
    of the class and of the symbolic getters states that the latter use degrees.
  - [x] Task 2.2. In `GeodesicDataTest`, check each new getter against its symbolic one, the units and same instance returned
    by the `result` variants, and `NaN` for an empty instance.

### Group 2 — Parallelizable: no — both tasks edit `Geodesic.java`, and Task 4 uses the validation added by Task 3

- [x] Task 3. **Add the named distance, azimuth and destination methods to `Geodesic`** _(java)_ — implemented (`Geodesic`), tests in `GeodesicNamedMethodsTest`. Validated: `Geodesic` 96.9% line / 86.7% branch, all new methods covered; `mvn clean verify` passes (1866 tests), no new Checkstyle/PMD/CPD/SpotBugs issues. An `Angle` already in degrees is used without `AngleConverter`, which goes through radians.
  - [x] Task 3.1. Add these public instance methods, with the overloads of each name together. `Distance` and `Angle` results
    are in meters and radians, and the `result` variants fill and return the given instance:
    ```java
    double distance(double lat1, double lon1, double lat2, double lon2);
    Distance distance(Angle lat1, Angle lon1, Angle lat2, Angle lon2);
    Distance distance(Angle lat1, Angle lon1, Angle lat2, Angle lon2, Distance result);
    Distance distance(NEDPosition start, NEDPosition end);
    Distance distance(NEDPosition start, NEDPosition end, Distance result);

    // the same five shapes for finalAzimuth, with Angle instead of Distance as result
    double initialAzimuth(double lat1, double lon1, double lat2, double lon2);
    Angle initialAzimuth(Angle lat1, Angle lon1, Angle lat2, Angle lon2);
    Angle initialAzimuth(Angle lat1, Angle lon1, Angle lat2, Angle lon2, Angle result);
    Angle initialAzimuth(NEDPosition start, NEDPosition end);
    Angle initialAzimuth(NEDPosition start, NEDPosition end, Angle result);

    GeodesicData destination(double lat1, double lon1, double azimuth, double distance);
    GeodesicData destination(Angle lat1, Angle lon1, Angle azimuth, Distance distance);
    GeodesicData destination(NEDPosition start, Angle azimuth, Distance distance);

    GeodesicData inverse(NEDPosition start, NEDPosition end); // next to the other inverse overloads
    ```
  - [x] Task 3.2. Implement them on private helpers that work in degrees and call the existing `inverse(..., mask)` and
    `direct(...)`: request only `GeodesicMask.DISTANCE` for `distance` and only `GeodesicMask.AZIMUTH` for the azimuths.
    Convert `Angle` with `AngleConverter` to degrees, and radians with `Math.toDegrees`.
  - [x] Task 3.3. Validate in every new method: `IllegalArgumentException` if a latitude is outside [-π/2, π/2] (check radians
    before converting, and [-90, 90] for `Angle`) or if any latitude, longitude, azimuth or distance is not finite. A negative
    `distance` is valid in `destination`, as in `direct`. The height of `NEDPosition` is neither used nor validated.
  - [x] Task 3.4. Javadoc: radians and meters in the new methods, degrees in the existing ones (`inverse`, `direct`...), height
    ignored in every method that takes `NEDPosition`, and the exceptions. Mention the new methods first in the Javadoc of the
    class.
  - [x] Task 3.5. Add `GeodesicNamedMethodsTest`: random and fixed points compared with `inverse` and `direct` in degrees
    (`Angle` in degrees must match with tolerance 0.0), `WGS84` and another ellipsoid, `Angle` and `Distance` in other units,
    height ignored, `result` variants, latitudes of exactly ±π/2 accepted, and each invalid input of Task 3.3 rejected.
- [x] Task 4. **Add `pathLength`, `perimeter` and `area` to `Geodesic`** _(java)_ — implemented (`Geodesic`), tests in `GeodesicPathTest`. Validated: `Geodesic` 96.9% line / 86.7% branch, all new methods covered; `mvn clean verify` passes (1866 tests), no new Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 4.1. Add `double pathLength|perimeter|area(double[] latitudes, double[] longitudes)` (radians) and
    `double pathLength|perimeter|area(List<NEDPosition> positions)`, on top of `PolygonArea`. Throw
    `IllegalArgumentException` for arrays of different length and for the invalid inputs of Task 3.3. With fewer than two
    points the result is 0.0, as in `PolygonArea`. Javadoc: meters or square meters, open or closed, sign of `area`, height
    ignored, and `PolygonArea` for incremental use.
  - [x] Task 4.2. Add `GeodesicPathTest`: same values as `PolygonArea` for a polyline and a polygon, both traversal
    directions, both overloads, zero, one and two points, and the rejected inputs.

### Group 3 — Parallelizable: yes

- [x] Task 5. **Make `LocationUtils` a thin WGS84 shortcut** _(java)_ — implemented (`LocationUtils`), tests added in `LocationUtilsTest`. Validated: `LocationUtils` 98.9% line / 84.8% branch, `BearingDistance` 100% line; `mvn clean verify` passes (1868 tests), no new Checkstyle/PMD/CPD/SpotBugs issues. Deviation: the port returns `NaN` only for an invalid start latitude in `distanceAndBearing`; an invalid end latitude can give finite wrong values (existing defect, not fixed), and the Javadoc says so.
  - [x] Task 5.1. `distanceBetweenMeters` and both `distanceBetween` delegate to `Geodesic.WGS84.distance(...)` with `Angle`
    values in degrees. The `distanceAndBearing` overloads keep calling `inverse(...)` in degrees.
  - [x] Task 5.2. Javadoc: latitudes, longitudes and bearings in degrees in all of them; `@throws IllegalArgumentException` in
    `distanceBetween*`; `NaN` for invalid latitudes in `distanceAndBearing`.
  - [x] Task 5.3. Add `@Deprecated(since = "1.9.0")` and `@deprecated` Javadoc to `BearingDistance` and to the three
    `distanceAndBearing` overloads, pointing to `Geodesic.WGS84.inverse(...)` and `GeodesicData`.
  - [x] Task 5.4. In `LocationUtilsTest`, keep the existing checks with tolerance 0.0 and add the rejected inputs of
    `distanceBetween*`.

### Group 4 — Parallelizable: no — Task 7 uses the package-private methods of Task 6, and both edit `GeodesicTest`

- [x] Task 6. **Replace bit masks and `arcmode` in the public API** _(java)_ — implemented (`GeodesicOutput`, `GeodesicMask`, `Geodesic`, `GeodesicLine`, `Gnomonic`, `PolygonArea`, `package-info`), tests adapted and `GeodesicOutputTest` added; Validated: `GeodesicOutput` 100% line/branch, `GeodesicLine` 99.5% line / 77.7% branch (remaining branches are the unreachable `init()` guards), `Geodesic` 96.9% / 86.7%, `Gnomonic` 95.7% / 56.2% (only call sites changed). `mvn clean verify` passes (1894 tests), no Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 6.1. Add the public enum `GeodesicOutput` with `LATITUDE`, `LONGITUDE`, `AZIMUTH`, `DISTANCE`, `REDUCED_LENGTH`,
    `GEODESIC_SCALE`, `AREA` and `LONG_UNROLL`, each holding its `GeodesicMask` value, and package-private static conversions:
    ```java
    static int toMask(final Set<GeodesicOutput> outputs);
    static Set<GeodesicOutput> fromMask(final int mask); // unmodifiable; compares output bits only, not CAP_* bits
    ```
    Several values share `CAP_*` bits, so `fromMask` must mask them out (`GeodesicMask.OUT_MASK`).
  - [x] Task 6.2. Make `GeodesicMask` package-private and its `protected` constants package-private. Remove the PMD
    suppression that this makes unnecessary.
  - [x] Task 6.3. In `Geodesic`, take `Set<GeodesicOutput>` instead of `int` in the public `direct`, `arcDirect`, `inverse`,
    `directLine`, `arcDirectLine`, `inverseLine` and `line`. The lines add `DISTANCE_IN` internally. Rename the
    package-private variants with `int` masks to `genDirect` (with `arcmode`) and `genInverse`, keep `genDirectLine`
    package-private, and use them in `PolygonArea` and `Gnomonic` so that their loops do not convert sets.
  - [x] Task 6.4. In `GeodesicLine`:
    - The public constructor, `position`, `arcPosition` and `capabilities` take `Set<GeodesicOutput>`; `getCapabilities`
      returns it (`LATITUDE`, `AZIMUTH` and `LONG_UNROLL` are always in it). Add a package-private constructor with `int caps`
      and make the `protected` one package-private.
    - `position(boolean, double, int)` becomes the package-private `genPosition`, with its body untouched. `genSetDistance`
      and `genDistance` become package-private and `setArc` public.
    - `position(s12, outputs)` and `arcPosition(a12, outputs)` throw `IllegalArgumentException`, naming the missing outputs,
      when `outputs` is not contained in the capabilities.
  - [x] Task 6.5. Update the Javadoc: replace the lists of `GeodesicMask` values and the examples that use masks or old
    GeographicLib names (`GeodesicLine`, `Geodesic`, `GeodesicData`), and list `GeodesicOutput` instead of `GeodesicMask` in
    `package-info.java`. No public Javadoc may link to a package-private member.
  - [x] Task 6.6. Adapt `GeodesicTest`, `GeodesicLineTest`, `GnomonicTest` and `GeodesicMaskTest` to the new signatures only.
    `GeodesicMask.ALL` becomes the set without `LONG_UNROLL`, and `ALL | LONG_UNROLL` becomes `EnumSet.allOf(...)`. Add
    `GeodesicOutputTest` (round trip of each value, of all and of none) and, in `GeodesicLineTest`, the exceptions, a line
    with a reduced set that accepts a distance, and `position(s12)` on that line not throwing.
- [x] Task 7. **Add `PolygonArea.Builder` and remove the boolean flags** _(java)_ — implemented (`PolygonArea`, `Geodesic`), `PolygonAreaTest`, `GeodesicTest`, `GeodesicPathTest` adapted and `PolygonAreaBuilderTest` added; Validated: `PolygonArea` 94.4% line / 80.2% branch, `Builder` 100% line. `PolygonArea` made `final` (PMD). `mvn clean verify` passes (1894 tests), no Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 7.1. In `PolygonArea.java`, replace the public constructor by a private one without arguments (WGS84, polygon,
    counter-clockwise positive, signed area) and add `builder()` and the public static final class `Builder` with `geodesic`,
    `polyline`, `clockwisePositive`, `signedArea` and `build()`, which calls the setters in a fixed order.
  - [x] Task 7.2. Add the getter and setter of each option. `setGeodesic(null)` throws `IllegalArgumentException`;
    `setGeodesic` and `setPolyline` throw `IllegalStateException` if there are points. Recompute `area0` and `mask` when their
    option changes, and always create `areasum`.
  - [x] Task 7.3. `compute()`, `testPoint(lat, lon)` and `testEdge(azi, s)` use the options: `reverse` is `clockwisePositive`
    and `sign` is `signedArea`. Remove the overloads with flags. Do not change the order of the floating point operations.
  - [x] Task 7.4. Use the builder in `Geodesic.pathLength`, `perimeter` and `area`, and in the Javadoc example of the class.
  - [x] Task 7.5. Adapt `PolygonAreaTest` and the polygon tests of `GeodesicTest` with the setters, without changing expected
    values. Add `PolygonAreaBuilderTest`: defaults, each option, call order, `null` geodesic, setters with points, and after
    `clear()`.
- [x] Task 8. **Make the setters of the result classes package-private** _(java)_ — implemented (`GeodesicData`, `GnomonicData`, `PolygonResult`, `Pair`); tests unchanged. Validated: all four classes 100% line coverage (no branches); Javadoc build passes; `mvn clean test` passes (1894 tests); no new Checkstyle/PMD/SpotBugs issues.
  - [x] Task 8.1. In `GeodesicData`, `GnomonicData`, `PolygonResult` and `Pair`, make every setter package-private and move them
    after the public methods (`MethodVisibilityOrder`). State in the Javadoc of each class that results are read-only for
    callers. Their tests are in the same package and do not change.

### Group 5 — Parallelizable: yes

- [x] Task 9. **Update `CHANGELOG.md`** — `Added`, `Changed`, `Deprecated` and `Removed` entries under `## [Unreleased]`, checked against the code; no tests (documentation only).
  - [x] Task 9.1. Under `## [Unreleased]`, in the style of the existing entries:
    - `Added`: the methods of Tasks 3 and 4, the getters of Task 2, `GeodesicOutput`, `PolygonArea.builder()` and its options,
      and the public `GeodesicLine.setArc`.
    - `Changed`: the `Geodesic` constructor throws `IllegalArgumentException`; `Set<GeodesicOutput>` instead of `int` masks;
      `position` and `arcPosition` throw for unsupported outputs; `LocationUtils.distanceBetween*` throw for invalid inputs;
      the deprecations.
    - `Removed`: `GeodesicException`, the public `GeodesicMask`, the public `arcmode` methods, the `PolygonArea` constructor
      and flag overloads, and the public setters, each with its replacement. State that results do not change.
- [x] Task 10. **Update the documentation** — `geodesic.adoc` and `README.md`; snippets compiled and run against the current classes, Antora build passes with no errors; no tests (documentation only).
  - [x] Task 10.1. Run `/iru-update-docs` for the changes of this branch. In `docs/modules/ROOT/pages/geodesic.adoc`: open with
    how to get a distance (radians, `Angle` and `NEDPosition`), then the azimuths, destination, paths and polygons; relate the
    symbols to the descriptive getters in the table of fields; state which methods use radians and which degrees; and update
    the `PolygonArea` example. Do not edit `whats-new.adoc`.
  - [x] Task 10.2. In `README.md`, add a short example of `Geodesic.WGS84.distance(...)` to "How It Works".

### Group 6 — Parallelizable: yes

- [x] Task 11. **Validate the whole change** _(java)_ — validation only, no source changes. Bitwise comparison with `develop` (700000 random inputs, 6 ellipsoids): no differences after canonicalizing NaN (`doubleToLongBits`); with raw bits only NaN against NaN differs under JIT, none in interpreter mode (100000 inputs). `javap` listing and greps as required; `mvn clean verify` passes (1894 tests), Javadoc build passes. Found an existing defect, also in `develop`: `Geodesic.WGS84.inverse` returns `NaN` for some points a few tens of nanometres apart.
  - [x] Task 11.1. Compare the numerics bit by bit with `develop`, with a throwaway program in the scratchpad (not in the
    repository): extract `develop` with `git archive`, compile both versions, and compare `inverse`, `direct`, `arcDirect`,
    `line` and polygon results with all outputs for at least 100000 random inputs, short lines included. There must be no
    difference.
  - [x] Task 11.2. These commands find nothing:
    ```bash
    git grep -nE 'GeodesicException|safeInstance|assertNotNull\(Geodesic\.WGS84\)' -- src docs README.md
    git grep -n 'noinspection all' -- src/main/java/com/irurueta/navigation/utils
    ```
  - [x] Task 11.3. List the public API with `javap -public` for the classes of `geodesic`: no `int` mask, no `arcmode`, no public
    setter in the four result classes, and no `GeodesicMask`.
  - [x] Task 11.4. `mvn clean verify` and the Javadoc build pass, run through the `iru-gate-runner` agent.
