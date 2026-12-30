# irurueta-navigation

Java 21 GNSS/INS navigation library built with Maven (no wrapper). Packages under `com.irurueta.navigation`: `averaging`
(weighted average of positions and its covariance), `clustering` (grid and DBSCAN clustering of positions), `frames`
(ECI, ECEF and NED frames and their `converters`), `geodesic`, `gnss`, `lateration` (linear, non-linear and robust
solvers) and `utils`.

## Coding conventions

- **Order members by visibility**, in main and test code: within each kind of member (fields, constructors, methods and
  nested types), declare `public` first, then `protected`, then package-private, then `private`. For example, in tests
  the `public` listener callbacks go before the package-private `setUp` and `@Test` methods. Checkstyle enforces it for
  methods, constructors and nested types (`MethodVisibilityOrder`, `ConstructorVisibilityOrder` and
  `NestedTypeVisibilityOrder`) and for fields (`DeclarationOrder`), in `checkstyle.xml` and `checkstyle-test.xml`.
- **Declare the overloads of a method next to each other**, in main and test code. Ordering by visibility still applies,
  so keep overloads in the same visibility band. Checkstyle enforces contiguity (`OverloadMethodsDeclarationOrder` in
  `checkstyle.xml` and `checkstyle-test.xml`).
- **Use type inference for local variables**, as `final var` when they are never reassigned. Keep the explicit type for
  declarations without initializer or initialized to `null`, array initializers (`{...}`), several variables in one
  declaration, a required type other than the inferred one (a supertype or a different numeric width), and right-hand
  sides that do not convey the type (including generic mocks, where `var` would infer a raw type). Not enforced by
  Checkstyle.
- **Declare parameters and never reassigned local variables `final`.** Not enforced by Checkstyle.
- **No Hungarian notation:** never prefix fields with `m` (use `listener`, not `mListener`). Checkstyle enforces it
  (`MemberName` in `checkstyle.xml` and `checkstyle-test.xml`).
- **Name test methods `methodBeingTested_whenCondition_expectedResult`**, each part in `lowerCamelCase`, e.g.
  `setThreshold_whenValid_getThresholdReturnsSameValue`. Use `constructor` as the first part for constructor tests and
  `constants` for constant checks. Tell apart similar tests with a more precise condition, never a numeric suffix.
  Test methods are package-private. Checkstyle enforces the pattern and the visibility on annotated test methods only
  (`@Test`, `@ParameterizedTest`, `@RepeatedTest`, `@TestFactory` and `@TestTemplate`), with `TestMethodName` and
  `TestMethodVisibility` in `checkstyle-test.xml`; `setUp`, helpers and callbacks keep plain `camelCase` names.
- **Give new optional inputs to the builder and the setters, not to new constructors** or `create(...)` overloads, in the
  classes that have a `Builder`. Builder methods only store values, and `build()` creates the instance with the
  no-argument constructor (or `create(method)`) and calls the setters in a fixed order, so validation stays in the
  setters and the call order does not matter. Not enforced by Checkstyle.

Checkstyle runs at `mvn verify`, on main sources with `checkstyle.xml` and on test sources with `checkstyle-test.xml`,
and fails the build on violations. `-Dquality.skip=true` skips both, together with PMD, CPD and SpotBugs.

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
