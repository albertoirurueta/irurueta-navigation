# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- `PositionAccumulator`, which averages positions one by one in constant memory and merges partial results, with exact
  `ECEF` mean and covariance and `N_VECTOR` mean, and an approximate surface mean and covariance.
- `WeightedPosition`, a position and its weight.
- `PositionAverager.setPositionSource(...)` and `setWeightedPositionSource(...)` (and the matching builder methods),
  which average a source that can be read again without copying it, and `getPasses()`.
- `com.irurueta.navigation.clustering` package, which groups positions into clusters, each with its count, mean and
  covariance, plus a global summary and the noise:
  - `GridPositionClusterer`, which reads the positions once and does not store them, with an optional exact refinement.
  - `DbscanPositionClusterer`, DBSCAN over a k-d tree for positions held in memory.
  - `PositionClusterer`, `PositionClustering`, `PositionCluster` and `PositionClusteringException`.
- `com.irurueta.navigation.averaging` package, which computes the weighted average of several positions (latitude,
  longitude, height) and its covariance:
  - `PositionAverager`, with a `builder()`, which accepts `NEDPosition` or `ECEFPosition` inputs and returns the mean
    position, the covariance in NED axes, in ECEF axes, of the mean and in latitude, longitude and height, the 2D and 3D
    accuracies and diagnostics (mean resultant length, maximum distance and iterations).
  - `PositionAveragingMethod` enum: `ECEF` (Euclidean mean), `N_VECTOR` (mean of n-vectors) and `GEODESIC` (least
    squares mean on the ellipsoid, the default).
  - `PositionAveragingException`, thrown when the mean is undefined or does not converge.
- `PositionWithCovariance`, an immutable position with the covariance of its error in NED or ECEF axes, with `toNed()`
  and `toEcef()`. It provides the semi-axes of the covariance ellipsoid and horizontal ellipse of a confidence with their
  directions, the standard deviations along the axes of both frames, the radius and the confidence interval along an
  azimuth, the boundary of the horizontal region, and 2D and 3D tests of whether a position is inside the region of a
  confidence, with its Mahalanobis distance and confidence level.
- `PositionAverager.getPositionWithCovariance()` and `getPositionWithAverageCovariance()`, which return the average
  position with the covariance of the positions or of the mean.
- `NEDtoECEFPositionCovarianceConverter` and `ECEFtoNEDPositionCovarianceConverter`, which convert a position and its
  covariance between NED and ECEF, or rotate only the covariance.
- `ECEFtoNEDPositionConverter.MIN_DISTANCE_TO_EARTH_CENTER` public constant.
- Release builds now fail if any dependency is a SNAPSHOT version.
- Checkstyle, PMD, CPD and SpotBugs checks now run in the `verify` phase and fail the build on new violations or
  duplications. Skip them with `-Dquality.skip=true`.
- `NEDtoECEFPositionConverter` and `ECEFtoNEDPositionConverter`, which convert only the position between geodetic
  coordinates (latitude, longitude, height) and ECEF, store the result into a given instance, create no object per call
  and give the same results as the position and velocity converters.
- Builders, which replace the constructors and `create` overloads listed under `Removed`. Overloads of a builder method
  accept each representation of a value (primitives, units, points or value objects), the last call wins and `build()`
  validates the values with the existing setters:
  - `ECEFFrame.builder()`, `ECIFrame.builder()` and `NEDFrame.builder()`.
  - `ECEFPositionAndVelocity.builder()`, `GNSSConfig.builder()`, `GNSSEstimation.builder()`,
    `GNSSMeasurement.builder()`, `GNSSKalmanFilteredEstimator.builder()` and
    `GNSSLeastSquaresPositionAndVelocityEstimator.builder()`.
  - `builder()` in the homogeneous linear, inhomogeneous linear and non-linear 2D and 3D lateration solvers.
  - `RobustLateration2DSolver.builder(method)` and `RobustLateration3DSolver.builder(method)`, which cover the five
    robust methods. Settings that the method does not support are ignored without being validated.
- Named, unit-aware geodesic methods in `Geodesic`: `distance`, `initialAzimuth`, `finalAzimuth` and `destination`.
  Their `double` values are in radians and meters, they accept `Angle`, `Distance` and `NEDPosition` (whose height is
  ignored) and, except `destination`, can store the result into a given instance. `Geodesic.inverse` also accepts two
  `NEDPosition`. All of them throw `IllegalArgumentException` for a latitude out of range or a non-finite input.
- `Geodesic.pathLength`, `perimeter` and `area`, which take all the points at once, as arrays of latitudes and
  longitudes (radians) or as a list of `NEDPosition`, with the same validation. `area` is positive for counter-clockwise
  polygons.
- Descriptive getters in `GeodesicData`, next to the symbolic ones, with angles in radians: `getStartLatitude`,
  `getStartLongitude`, `getStartPosition`, `getEndLatitude`, `getEndLongitude`, `getEndPosition`, `getInitialAzimuth`,
  `getInitialAzimuthAngle`, `getFinalAzimuth`, `getFinalAzimuthAngle`, `getDistanceMeters`, `getDistance`,
  `getArcLength`, `getArcLengthAngle`, `getReducedLength`, `getForwardScale`, `getBackwardScale` and `getArea`.
- `GeodesicOutput` enum, which selects the results of geodesic calculations.
- `PolygonArea.builder()`, with the `geodesic`, `polyline`, `clockwisePositive` and `signedArea` options, and their
  getters and setters. `setGeodesic` and `setPolyline` throw `IllegalStateException` once points have been added.
- `GeodesicLine.setArc` is now public.

### Changed

- `PositionAverager` results can differ in their last bits from those of earlier builds: lists and sources are now
  processed by the same code.
- Updated dependencies `irurueta-units` from 1.4.1 to 1.4.2, `irurueta-algebra` from 1.4.1 to 1.8.0-SNAPSHOT,
  `irurueta-geometry` from 1.6.2 to 1.7.0-SNAPSHOT and `irurueta-numerical` from 1.7.1 to 1.9.0-SNAPSHOT. The Central
  Portal snapshots repository is now declared in `pom.xml` to resolve the SNAPSHOT versions.
- `Accuracy2D` and `Accuracy3D` behaviour changed with `irurueta-geometry` 1.7.0:
  - Confidence is now the chi-square cumulative distribution `F(k^2; n)`, where `k` is the standard deviation factor
    and `n` the number of dimensions. A factor of 2 now gives 86.47% in 2D and 73.85% in 3D (formerly 95.44%), and 95%
    confidence needs a factor of about 2.448 in 2D and 2.795 in 3D.
  - A confidence of 0 or NaN, passed to `setConfidence` or to a constructor, now throws `IllegalArgumentException`.
  - `Accuracy3D.flattenTo2D()` now returns the marginal x/y covariance (the top-left 2x2 block) with the same
    confidence, and is no longer equivalent to `intersectWithPlane()`.
- `NonLinearLeastSquaresLaterationSolver.getChiSq()` (2D and 3D) changed with `irurueta-numerical` 1.9.0: it now returns
  the chi square value as is, where it used to return it divided by the degrees of freedom (number of positions minus
  number of dimensions). Divide the new value by that amount to obtain the previous one. Estimated positions and
  covariances do not change.
- Serializable classes now declare an explicit `serialVersionUID` equal to the one previously generated by default, so
  the serialized form is preserved.
- `clone()` no longer dispatches to an overridden `copyTo`, so subclasses that override `copyTo` must also override
  `clone()` to copy their own nested data.
- `LocationUtils.convert(String)` now passes the `NumberFormatException` as the cause of its
  `IllegalArgumentException`, so the message of the latter is now the cause's `toString()` instead of `null`.
- `NEDtoECEFPositionVelocityConverter` and `ECEFtoNEDPositionVelocityConverter` no longer create any object per call.
  Their public API and results do not change, other than the polar axis fix below.
- **Breaking change.** `Constants` has moved from `com.irurueta.navigation.geodesic` to `com.irurueta.navigation`,
  without a deprecated copy, and four of its constants have gained the `_WGS84` suffix. The public constants with the
  same names in `frames`, `frames.converters` and `gnss` classes are renamed in the same way. No value changes.
  - `EARTH_ECCENTRICITY` is now `EARTH_ECCENTRICITY_WGS84`, in `Constants`, `ECEFtoNEDFrameConverter`,
    `ECEFtoNEDPositionConverter`, `ECEFtoNEDPositionVelocityConverter`, `NEDtoECEFFrameConverter`,
    `NEDtoECEFPositionConverter` and `NEDtoECEFPositionVelocityConverter`.
  - `EARTH_GRAVITATIONAL_CONSTANT` is now `EARTH_GRAVITATIONAL_CONSTANT_WGS84`, in `Constants` and
    `SatelliteECEFPositionAndVelocityGenerator`.
  - `EARTH_SECOND_GRAVITATIONAL_CONSTANT` is now `EARTH_SECOND_GRAVITATIONAL_CONSTANT_WGS84`, in `Constants`.
  - `EARTH_ROTATION_RATE` is now `EARTH_ROTATION_RATE_WGS84`, in `Constants`, `CoordinateTransformation`,
    `ECEFtoECIFrameConverter`, `ECItoECEFFrameConverter`, `GNSSKalmanEpochEstimator`,
    `GNSSLeastSquaresPositionAndVelocityEstimator`, `GNSSMeasurementsGenerator` and
    `SatelliteECEFPositionAndVelocityGenerator`.
- **Breaking change.** The `Geodesic` constructor throws the unchecked `IllegalArgumentException`, with the same
  messages, instead of the checked `GeodesicException`, and `Geodesic.WGS84` is never `null`.
- **Breaking change.** `direct`, `arcDirect`, `inverse`, `directLine`, `arcDirectLine`, `inverseLine` and `line` of
  `Geodesic`, and the constructor, `position`, `arcPosition`, `capabilities` and `getCapabilities` of `GeodesicLine`,
  use `Set<GeodesicOutput>` instead of `int` masks. A line created with a set can always be given a distance, and
  `getCapabilities` always contains `LATITUDE`, `AZIMUTH` and `LONG_UNROLL`.
- **Breaking change.** `GeodesicLine.position` and `arcPosition` throw `IllegalArgumentException` when the given outputs
  are not all in the capabilities of the line, instead of leaving the missing results as `NaN`.
- **Breaking change.** `PolygonArea` is now `final`, and `compute()`, `testPoint(lat, lon)` and `testEdge(azi, s)` use
  the options of the instance.
- `LocationUtils.distanceBetweenMeters` and `distanceBetween` now throw `IllegalArgumentException` for a latitude
  outside [-90, 90] degrees or a non-finite input. `distanceAndBearing` does not reject them.
- The geodesic documentation page now explains its algorithms with equations, figures and references.

### Deprecated

- The three `LocationUtils.distanceAndBearing` overloads and `BearingDistance`. Use `Geodesic.WGS84.inverse(...)` and
  `GeodesicData` instead.

### Removed

**Breaking changes.** The following constructors and `create` overloads have been removed, without a deprecation period.
Values they took can be given to the builder of the class or to the setters of an instance. In the builders, an angle
given as `double` is in radians in the frames, and in degrees in `GNSSConfig` (methods ending in `Degrees`). Unlike the
constructors, `coordinateTransformation` of the frame builders keeps a copy of the given transformation.

The frames keep `()`, the copy constructor and `(x, y, z, vx, vy, vz, c)` (`NEDFrame`:
`(latitude, longitude, height, vn, ve, vd, c)`), all `double` but the `CoordinateTransformation` `c`. Below, `x3` means
three parameters of that type and `[c]` an optional trailing `CoordinateTransformation`. Replace removed constructors by
`builder()` with `position`, `velocity`, `positionAndVelocity` and `coordinateTransformation`.

- `ECEFFrame`: every combination of a position (`double` x3, `Distance` x3, `Point3D` or `ECEFPosition`), an optional
  velocity (`double` x3, `Speed` x3 or `ECEFVelocity`) and `[c]`, except the kept one;
  `(ECEFPositionAndVelocity, [c])`; and `(c)`.
- `ECIFrame`: every combination of a position (`double` x3, `Distance` x3 or `Point3D`), an optional velocity (`double`
  x3 or `Speed` x3) and `[c]`, except the kept one; and `(c)`.
- `NEDFrame`: every combination of a position (latitude and longitude as `double` x2 or `Angle` x2, height as `double`
  or `Distance`), an optional velocity (`double` x3 or `Speed` x3) and `[c]`, except the kept one (there was no
  `(double, double, Distance, c)`); `(NEDPosition, [c])`, `(NEDPosition, NEDVelocity, [c])`; and `(c)`.

`ECEFPositionAndVelocity` keeps `()`, the copy constructor and `(x, y, z, vx, vy, vz)` with `double` values. Removed,
replaced by `ECEFPositionAndVelocity.builder()` with `position` and `velocity`:

- Every combination of a position (`double` x3, `Distance` x3, `Point3D` or `ECEFPosition`) and an optional velocity
  (`double` x3, `Speed` x3 or `ECEFVelocity`), except the kept one.
- The velocity-only `(ECEFVelocity)` and `(Speed, Speed, Speed)`.

`GNSSEstimation` keeps `()`, the copy constructor and the one with eight `double` values. Removed, replaced by
`GNSSEstimation.builder()` with `position`, `velocity`, `positionAndVelocity`, `clockOffset` and `clockDrift`:

- `(ECEFPosition, ECEFVelocity, double, double)` and `(ECEFPosition, ECEFVelocity, Distance, Speed)`.
- `(ECEFPositionAndVelocity, double, double)` and `(ECEFPositionAndVelocity, Distance, Speed)`.
- `(Point3D, double, double, double, double, double)` and `(Point3D, Speed, Speed, Speed, Distance, Speed)`.
- `(Distance, Distance, Distance, Speed, Speed, Speed, Distance, Speed)`.

`GNSSMeasurement` keeps `()`, the copy constructor and the one with eight `double` values. Removed, replaced by
`GNSSMeasurement.builder()` with `pseudoRange`, `pseudoRate`, `position`, `velocity` and `positionAndVelocity`:

- `(double, double, ECEFPosition, ECEFVelocity)` and `(Distance, Speed, ECEFPosition, ECEFVelocity)`.
- `(double, double, ECEFPositionAndVelocity)` and `(Distance, Speed, ECEFPositionAndVelocity)`.
- `(Distance, Speed, Point3D, Speed, Speed, Speed)`.
- `(Distance, Speed, Distance, Distance, Distance, Speed, Speed, Speed)`.

`GNSSConfig` keeps `()` and the copy constructor. All six constructors with 15 or 17 positional arguments are removed,
replaced by `GNSSConfig.builder()` (one method per property) or by the setters:

- With `double` values: `(epochInterval, ...)` taking the initial position as three `double`, `ECEFPosition` or
  `Point3D`.
- With `Time`, `Distance`, `Angle` and `Speed` values: the same taking the initial position as three `Distance`,
  `ECEFPosition` or `Point3D`.

`GNSSKalmanFilteredEstimator` keeps `()`, `(listener)`, `(config, double epochInterval)` and
`(config, double epochInterval, listener)`. Removed, replaced by `GNSSKalmanFilteredEstimator.builder()` with `config`,
`epochInterval` and `listener`, where `[listener]` is optional:

- `(GNSSKalmanConfig, [listener])` and `(GNSSKalmanConfig, Time, [listener])`.
- `(double, [listener])` and `(Time, [listener])`.

`GNSSLeastSquaresPositionAndVelocityEstimator` keeps `()`, `(listener)`, `(measurements)` and
`(measurements, listener)`. Removed, replaced by `GNSSLeastSquaresPositionAndVelocityEstimator.builder()` with
`measurements`, `priorPositionAndVelocity`, `priorEstimation` and `listener`:

- `(measurements, ECEFPositionAndVelocity, [listener])`.
- `(measurements, GNSSEstimation, [listener])`.

Lateration solvers and their abstract bases keep `()`, `(listener)`, `(positions, distances)` and
`(positions, distances, listener)`; the PROSAC and PROMedS solvers keep `()`, `(listener)`,
`(qualityScores, positions, distances)` and `(qualityScores, positions, distances, listener)`. Below, `shapes` is
`Circle[]` in 2D and `Sphere[]` in 3D, `points` is `Point2D[]` or `Point3D[]`, `distances`, `deviations` and `scores`
are `double[]`, and `[listener]` is optional. Use the builder of the solver, or its setters.

- Linear solvers (`HomogeneousLinearLeastSquares...` and `InhomogeneousLinearLeastSquares...`, 2D and 3D):
  `(shapes, [listener])`. Use `circles` or `spheres`.
- `NonLinearLeastSquaresLateration2DSolver` and `NonLinearLeastSquaresLateration3DSolver`: `(initialPosition,
  [listener])`, `(points, distances, initialPosition, [listener])`, `(points, distances, deviations, [listener])`,
  `(points, distances, deviations, initialPosition, [listener])`, `(shapes, [listener])`,
  `(shapes, initialPosition, [listener])`, `(shapes, deviations, [listener])` and
  `(shapes, deviations, initialPosition, [listener])`. Use `distanceStandardDeviations` and `initialPosition`.
- RANSAC, MSAC and LMedS robust solvers: `(points, distances, deviations, [listener])`, `(shapes, [listener])` and
  `(shapes, deviations, [listener])`. Use `RobustLateration{2D,3D}Solver.builder(method)`.
- PROSAC and PROMedS robust solvers: `(scores, [listener])`, `(points, distances, [listener])`,
  `(points, distances, deviations, [listener])`, `(scores, points, distances, deviations, [listener])`,
  `(shapes, [listener])`, `(shapes, deviations, [listener])`, `(scores, shapes, [listener])` and
  `(scores, shapes, deviations, [listener])`. Use `builder(method)` with `qualityScores`.
- `RobustLateration2DSolver` and `RobustLateration3DSolver`, `protected` constructors: `(points, distances, deviations,
  [listener])`, `(shapes, [listener])` and `(shapes, deviations, [listener])`. Subclasses use a kept constructor and the
  setters.
- `RobustLateration2DSolver` and `RobustLateration3DSolver`, static `create` overloads: only `create()` and
  `create(method)` are kept; use `builder(method)`. Here `[listener]` and `[method]` are independently optional:
  `(listener, [method])`, `(points, distances, [listener], [method])`,
  `(points, distances, deviations, [listener], [method])`, `(shapes, [method])`, `(shapes, listener, [method])`,
  `(shapes, deviations, [listener], [method])`, `(scores, [method])`, `(scores, listener, [method])`,
  `(scores, points, distances, [listener], [method])`, `(scores, points, distances, deviations, [listener], [method])`,
  `(scores, shapes, [method])` and `(scores, shapes, deviations, [listener], [method])`.
- `NonLinearLeastSquaresLaterationSolver`, `protected` constructors: `(initialPosition, [listener])`,
  `(points, distances, initialPosition, [listener])`, `(points, distances, deviations, [listener])` and
  `(points, distances, deviations, initialPosition, [listener])`.
- `RobustLaterationSolver`, `protected` constructors: `(points, distances, deviations, [listener])`.

The following parts of the `com.irurueta.navigation.geodesic` package have also been removed. Results of geodesic
calculations do not change for valid inputs.

- `GeodesicException`. Catch `IllegalArgumentException` instead.
- `GeodesicMask` is no longer public. Use `GeodesicOutput` sets: omit them instead of `STANDARD`, use
  `EnumSet.complementOf(EnumSet.of(GeodesicOutput.LONG_UNROLL))` instead of `ALL` and
  `EnumSet.noneOf(GeodesicOutput.class)` instead of `NONE`. `DISTANCE_IN` is not needed.
- The methods taking `boolean arcmode`:
  - `Geodesic.direct` with `arcmode`: use `direct` or `arcDirect`.
  - `Geodesic.genDirectLine`: use `directLine` or `arcDirectLine`.
  - `GeodesicLine.position` with `arcmode`: use `position` or `arcPosition`.
  - `GeodesicLine.genSetDistance`: use `setDistance` or `setArc`.
  - `GeodesicLine.genDistance`: use `getDistance` or `getArc`.
- The `protected` constructor of `GeodesicLine`.
- The `PolygonArea(Geodesic, boolean)` constructor: use `PolygonArea.builder().geodesic(g).polyline(p).build()`.
- `PolygonArea.compute`, `testPoint` and `testEdge` with the `reverse` and `sign` flags: set `clockwisePositive` (the
  former `reverse`) and `signedArea` (the former `sign`) with the builder or the setters.
- The public setters of `GeodesicData`, `GnomonicData`, `PolygonResult` and `Pair`, which are now read-only.

### Fixed

- `PolygonArea.addEdge` and `testEdge` no longer return an area wrong by half the area of the ellipsoid when an edge
  starts or ends exactly on the prime meridian.
- `PolygonArea.testEdge` now counts the crossing of the prime meridian by the edge that closes the polygon, so it agrees
  with `addEdge` followed by `compute`.
- `GeoMath.copysign` now returns a positive value for a positive zero sign. A `GeodesicLine` with azimuth exactly 0 gave
  negative unrolled longitudes beyond the pole.
- `PolygonArea.getCurrentPoint` now returns a longitude in (-180, 180] degrees after `addEdge`, as documented.
- The unbiased covariance of `PositionAverager` with very unequal weights was wrong: for example, weights 1 and 1e-20
  gave half the correct divisor.
- `Geodesic.WGS84.inverse(...)` no longer returns NaN distance and azimuths for some points up to about 1e-13 radians
  apart. The shared instance was created before its tolerance for really short lines was initialized. Instances
  created with `new Geodesic(...)` were not affected. `PositionAverager` could return a NaN covariance and maximum
  distance because of it.
- `clone()` of `CoordinateTransformation`, `ECIFrame`, `ECEFFrame`, `NEDFrame` and `GNSSKalmanState` now deep-copies
  nested data, which was previously shared with the original instance.
- `equals(Object)` no longer throws `NullPointerException` when called on a deserialized `ECIFrame` or `ECEFFrame`.
- `ECEFtoNEDPositionVelocityConverter` and `ECEFtoNEDFrameConverter` no longer give NaN latitude and height for points
  on the polar axis (x = y = 0).

## [1.8.3] - 2026-11-25

### Changed

- Updated dependencies `irurueta-numerical` from 1.6.1 to 1.7.1 and `irurueta-geometry` from 1.6.1 to 1.6.2.

## [1.8.2] - 2026-11-16

### Changed

- Updated dependencies `irurueta-numerical` and `irurueta-geometry` from 1.6.0 to 1.6.1, and `irurueta-units` and
  `irurueta-algebra` from 1.4.0 to 1.4.1.
- Documentation: new lateration diagrams, expanded frames, GNSS, lateration and reference pages, and API reference
  links on the geodesic pages. Documentation site upgraded to Antora 3.2.2 with Pagefind search.

### Fixed

- Documentation: corrected vector and matrix notation; bibliography entries now link to official sources.

## [1.8.1] - 2026-07-25

### Changed

- Minimum/target Java version raised from 17 to 21. Consumers must build and run with JDK 21 or later.
- Updated dependencies `irurueta-numerical` and `irurueta-geometry` from 1.5.0 to 1.6.0, and `irurueta-units` and
  `irurueta-algebra` from 1.3.2 to 1.4.0.

## [1.7.1] - 2026-03-04

### Changed

- Updated dependencies `irurueta-numerical` and `irurueta-geometry` from 1.4.0 to 1.5.0. No library source changes
  in this release (dependency maintenance only; there is no final `1.7.0` tag — development went straight from a
  `1.7.0-SNAPSHOT` to this `1.7.1` patch release).

## [1.6.0] - 2025-12-18

### Changed

- Updated dependencies `irurueta-numerical` and `irurueta-geometry` from 1.3.2 to 1.4.0. No library source changes
  in this release (dependency maintenance only).

## [1.5.2] - 2025-09-22

### Changed

- Updated dependencies `irurueta-numerical`, `irurueta-geometry`, and `irurueta-algebra` from 1.3.1 to 1.3.2. No
  library source changes in this release (dependency maintenance only).

## [1.5.1] - 2025-09-20

### Changed

- Build tooling and dependency maintenance only: cleaned up `pom.xml`, updated Maven plugins and GitHub Actions
  workflows, and removed the `junit-vintage` test dependency. No library source changes in this release.

## [1.5.0] - 2025-01-08

### Changed

- Raised the minimum/target Java version from 1.7 to Java 17 — consumers must now build and run with at least
  JDK 17.
- Migrated the test suite to JUnit 5.
- Large internal, non-behavioral refactor across nearly every source file: renamed Hungarian-notation fields
  (`mFoo` → `foo`), adopted `var` type inference, and converted `switch` statements to `switch` expressions.

## [1.4.1] - 2023-12-24

### Fixed

- `ECEFFrame.equals()` and `ECIFrame.equals()` (inherited from `ECIorECEFFrame`) now correctly override
  `Object.equals()`. Previously the base class only declared `equals(T other)`, which did not satisfy the
  `Object.equals()` contract, so equality comparisons (e.g. in collections or assertions) could silently fall back
  to reference equality.

## [1.4.0] - 2023-12-24

### Changed

- Updated dependencies `irurueta-numerical` (1.1.0 → 1.2.1), `irurueta-geometry` (1.1.0 → 1.2.0), `irurueta-units`
  (1.1.0 → 1.2.0), and `irurueta-algebra` (1.1.0 → 1.2.0), and adapted the `LaterationSolver`/
  `RobustLateration*Solver` classes to the renamed `RobustEstimatorMethod` enum constants `LMedS` → `LMEDS` and
  `PROMedS` → `PROMEDS` introduced by `irurueta-numerical`, which changes the values these methods return/accept.
- Widespread Javadoc wording/formatting fixes across the `frames`, `geodesic`, `gnss`, and `lateration` packages;
  no behavioral changes.

## [1.3.1] - 2022-10-07

### Fixed

- Corrected the sign convention of the rotation matrix produced by
  `CoordinateTransformation.ecefToEciMatrixFromAngle`, which had been given the wrong sign in 1.3.0.
- `eciToEcefMatrixFromAngle` is now computed directly instead of via the transpose of `ecefToEciMatrixFromAngle`,
  fixing incorrect results that the previous sign fix had introduced there.

## [1.3.0] - 2022-10-06

### Added

- Added convenience methods on `Frame` (and its `ECEFFrame`/`ECIFrame`/`NEDFrame` implementations) to get/set the
  coordinate transformation directly as a matrix (`getCoordinateTransformationMatrix`/
  `setCoordinateTransformationMatrix`) or as a `Rotation3D` (`getCoordinateTransformationRotation`/
  `setCoordinateTransformationRotation`), avoiding the overhead of copying a full `CoordinateTransformation`
  instance.

### Fixed

- Fixed `CoordinateTransformation.ecefToEciMatrixFromAngle`, which built the 3x3 rotation matrix with row/column
  indices swapped, producing an incorrectly transposed matrix instead of the intended rotation.

## [1.2.0] - 2022-07-30

### Added

- `CoordinateTransformation` gained a new constructor accepting a `Rotation3D`
  (`CoordinateTransformation(Rotation3D, FrameType, FrameType)`) and a new public `fromRotation(Rotation3D)` method
  to set the transformation directly from a 3D rotation.

## [1.1.0] - 2021-12-11

### Changed

- CI/tooling only: migrated the GitHub Actions setup and removed the legacy Travis CI configuration. No library
  source changes in this release.

## [1.0.0] - 2021-12-09

Initial public release. The library shipped with:

### Added

- **Reference frames** (`frames`): ECEF, ECI, and NED frame/position/velocity representations, converters between
  them, and `CoordinateTransformation` support.
- **Inertial navigation and kinematics**: body kinematics estimators/generators, ECEF/ECI/NED navigators,
  gravity/gravitation estimators, IMU noise and bias estimators, and Kalman-filter based drift/random-walk
  estimators.
- **GNSS**: least-squares and Kalman-filtered position/velocity estimators, GNSS measurement/bias generators, and
  satellite position/velocity generation.
- **Sensor calibration**: accelerometer, gyroscope, and magnetometer calibrators (known-frame, known-bias,
  known-position/gravity-norm, turntable, and "easy" gyroscope calibrators), each with robust-estimator variants
  (RANSAC, LMedS, MSAC, PROSAC, PROMedS) and factory methods.
- **Indoor positioning**: trilateration/lateration solvers (linear, non-linear, robust variants in 2D/3D),
  fingerprint-based position estimators, and RSSI/ranging radio-source (WiFi access point, beacon) position and
  power estimators, with robust variants and covariance/accuracy propagation support.
- **Supporting utilities**: geodesic calculations (Karney's algorithms), accuracy classes (`Accuracy`,
  `Accuracy2D`, `Accuracy3D`), and location utilities.

[Unreleased]: https://github.com/albertoirurueta/irurueta-navigation/compare/1.8.3...HEAD
[1.8.3]: https://github.com/albertoirurueta/irurueta-navigation/compare/1.8.2...1.8.3
[1.8.2]: https://github.com/albertoirurueta/irurueta-navigation/compare/1.8.1...1.8.2
[1.8.1]: https://github.com/albertoirurueta/irurueta-navigation/compare/1.7.1...1.8.1
[1.7.1]: https://github.com/albertoirurueta/irurueta-navigation/compare/1.6.0...1.7.1
[1.6.0]: https://github.com/albertoirurueta/irurueta-navigation/compare/1.5.2...1.6.0
[1.5.2]: https://github.com/albertoirurueta/irurueta-navigation/compare/1.5.1...1.5.2
[1.5.1]: https://github.com/albertoirurueta/irurueta-navigation/compare/1.5.0...1.5.1
[1.5.0]: https://github.com/albertoirurueta/irurueta-navigation/compare/1.4.1...1.5.0
[1.4.1]: https://github.com/albertoirurueta/irurueta-navigation/compare/1.4.0...1.4.1
[1.4.0]: https://github.com/albertoirurueta/irurueta-navigation/compare/1.3.1...1.4.0
[1.3.1]: https://github.com/albertoirurueta/irurueta-navigation/compare/1.3.0...1.3.1
[1.3.0]: https://github.com/albertoirurueta/irurueta-navigation/compare/1.2.0b...1.3.0
[1.2.0]: https://github.com/albertoirurueta/irurueta-navigation/compare/1.1.0...1.2.0b
[1.1.0]: https://github.com/albertoirurueta/irurueta-navigation/compare/1.0.0...1.1.0
[1.0.0]: https://github.com/albertoirurueta/irurueta-navigation/releases/tag/1.0.0
