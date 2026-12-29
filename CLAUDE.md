# irurueta-navigation

Java 21 GNSS/INS navigation library built with Maven (no wrapper). Packages under `com.irurueta.navigation`: `frames`
(ECI, ECEF and NED frames and their `converters`), `geodesic`, `gnss`, `lateration` (linear, non-linear and robust
solvers) and `utils`.

## irurueta dependencies

This library depends on other `com.irurueta` libraries. Their classes must be reused whenever possible, never
reimplemented here.

- **Check the dependencies before writing any class, algorithm or utility.** Before implementing linear algebra,
  decompositions, points, rotations, transformations, circles/spheres/ellipsoids, measurement units and conversions,
  polynomials, root finding, optimization, fitting, interpolation, robust estimation, sorting/selection/median,
  statistics or random number generation code, search the source code of the irurueta dependencies listed below for an
  implementation that covers the need.
- **Reuse what exists, both in main and test code.** For example, use `Matrix` for matrices, `Point3D` for positions,
  `Rotation3D`/`Quaternion` for attitudes, and `Distance`, `Speed`, `Angle`, `Time` and their converters for units.
- **Only write your own implementation when the dependency cannot be used:** it lacks the algorithm, its behavior does
  not fit (e.g. an absolute tolerance unsuitable for the data) or it is measurably slower in a hot path. Justify the
  reason in a comment or Javadoc.
- **Report missing or limited dependency features.** When an algorithm had to be written here (or a dependency had to
  be worked around), tell the user explicitly which change belongs in which library (e.g. "a symmetric
  eigen-decomposition in irurueta-algebra") so they can file a GitHub issue in that repository.

### Where to find their source code

Always read the sources of the exact version in use. Versions are kept in `pom.xml`, not here; get those of transitive
dependencies with `mvn dependency:tree -Dincludes=com.irurueta`.

- Released versions are published in Maven Central with a `-sources.jar` next to each binary (group `com.irurueta`).
  Once resolved they are in `~/.m2/repository/com/irurueta/<artifact>/<version>/`; if the `-sources.jar` is missing,
  download it with `mvn dependency:resolve-sources -DincludeGroupIds=com.irurueta` (all irurueta dependencies,
  transitive ones included) or `mvn dependency:get -Dartifact=com.irurueta:<artifact>:<version>:jar:sources`. Unzip it
  into the scratchpad to explore it.
- `SNAPSHOT` versions are resolved, sources included, from the Central Portal snapshots repository declared in
  `pom.xml` (`https://central.sonatype.com/repository/maven-snapshots/`) with the same commands.
- As a fallback, use the GitHub repository `https://github.com/albertoirurueta/<artifact>` at the tag or branch
  matching the version in use.

### Current dependencies

Keep this list up to date when an irurueta dependency is added or removed (all are currently `compile` scope).

Declared in `pom.xml`:

- `com.irurueta:irurueta-algebra`: `Matrix`, `Utils` (`solve`, `inverse`, `pseudoInverse`, `det`, `normF`,
  `skewMatrix`, `crossProduct`...), `ArrayUtils`, LU/QR/economy QR/RQ/SVD/Cholesky decomposers, norm computers,
  `Complex`, `MultivariateNormalDist` and `MultivariateGaussianRandomizer`.
- `com.irurueta:irurueta-geometry`: 2D/3D points, lines and planes, `Circle`, `Sphere`, `Ellipse`, `Ellipsoid`, conics
  and quadrics, polygons and triangulators, `Rotation2D`, `Rotation3D` (`Quaternion`, `MatrixRotation3D`,
  `AxisRotation3D`), Euclidean/metric/affine/projective transformations, their robust estimators and refiners,
  `Accuracy2D`/`Accuracy3D`, k-d trees and pinhole cameras.
- `com.irurueta:irurueta-numerical`: linear and Levenberg-Marquardt fitters, the robust estimation framework
  (`RobustEstimator`, RANSAC, LMedS, MSAC, PROSAC, PROMedS, `InliersData`, subset selectors) that the robust lateration
  solvers are built on, `Polynomial` and polynomial root estimators, single-root estimators, single and
  multi-dimensional optimizers, interpolators, integrators, derivative/gradient/Jacobian estimators and
  `KalmanFilter`.
- `com.irurueta:irurueta-units`: measurements with their units, converters and formatters: distance, surface, volume,
  speed, acceleration, angle, angular speed and acceleration, time, frequency, magnetic flux density, temperature,
  pressure, weight, force, energy and power.

Transitive, through the libraries above:

- `com.irurueta:irurueta-statistics`: randomizers (`UniformRandomizer` and `GaussianRandomizer` are used in the tests),
  probability distributions (normal, chi-square, Student's t, gamma...) and their estimators, `Erf`, `Gamma` and
  Gauss-Legendre quadrature.
- `com.irurueta:irurueta-sorting`: sorters (quicksort, heapsort, Shell, straight insertion, system), sorting with
  indices, `select` and `median` for primitive and comparable arrays.
