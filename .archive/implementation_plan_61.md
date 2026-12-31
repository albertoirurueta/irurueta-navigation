# Implementation Plan

## Task summary

Source: GitHub issue #61
Base branch: develop
Evidence: text; target: pr

Average an unbounded number of positions, and cluster them, without holding the positions in memory. Four pieces:
a mergeable one-pass `PositionAccumulator`, `PositionAverager` over a source that can be read again, a one-pass grid
clusterer, and an in-memory DBSCAN clusterer behind the same interface. The findings, formulas, tests and references are
in the issue: **read it before each task** (`gh issue view 61`). Where this plan and the issue differ, this plan wins;
the differences are listed here.

Scope, agreed with the user: points 1 to 4 of the issue and its documentation, in one pull request. Point 5 (BIRCH) is
only documented as a follow-up, and point 6 (one-pass geodesic mean) is not implemented.

Differences with the issue, found while planning:

- **The number of passes is not `getIterations() + 1` for every method.** `getMaxDistance()` is measured from the final
  mean, so `ECEF` needs a second pass, as `N_VECTOR` does for its covariance. Passes are: 1 for a single effective
  position, 2 for `ECEF` and `N_VECTOR`, and `getIterations() + 1` for `GEODESIC`. A new `getPasses()` reports them.
- **Results of the list input change in their last bits.** The list and the source share one implementation, built on
  `PositionAccumulator`, so that they are bit-identical to each other. The list no longer normalizes weights in a first
  pass, because a source would need one more pass for it.
- **`KDTree3D` needs at least 3 points** (`KDTree.MIN_PTS`). With fewer, DBSCAN and the nearest-cluster query use a
  plain scan.
- **Citations.** The issue says the papers were not read. Section, equation and algorithm numbers are only written when
  they have been read in the paper. Otherwise the paper is cited without numbers, and the final report lists which ones.

Choices made without asking:

- **Clustering goes in a new package, `com.irurueta.navigation.clustering`.** The accumulator stays in `averaging`.
- **Density is measured with the sum of weights**, which is the count when no weights are given. `minCount` is a
  `double`.
- **Non-dense cells are noise, also next to a dense cell**, as the issue states. DBSCAN has border positions; the grid
  does not.
- **The exact refinement of the grid runs one `PositionAverager` per cluster over a filtered view of the source.** It is
  simple and reuses point 2, at the cost of `clusters x passes` readings of the source. The Javadoc says so.
- **Of the two uses of `KDTree3D` on cluster means, only the nearest-cluster query is implemented.** Merging clusters
  whose means are closer than a distance is left out: it is not in the acceptance criteria.
- **An undefined average does not fail a clustering.** A cluster or global summary whose mean is undefined (for example
  positions around the whole Earth) reports its count and weights, and `null` for its position and covariance.
- **Invalid positions from a source fail in `estimate()`** with `IllegalArgumentException`, since they cannot be
  validated when the source is set. A source that changes between passes raises `PositionAveragingException`.
- **Tolerances of the one-pass surface result are three times the values of the table of the issue.** If one cannot be
  met, do not loosen it: write the measured value in the Javadoc table and report it.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "AC-1: Positions can be averaged one by one, in constant memory, with `ECEF` and `N_VECTOR` results equal to `PositionAverager` and the surface results within the documented tolerances." | unit test `PositionAccumulatorTest` | Task 1 | text |
| 2 | "AC-2: Partial results can be merged, giving the same result as a single accumulation." | unit test `PositionAccumulatorMergeTest` | Task 1 | text |
| 3 | "AC-3: `PositionAverager` computes exact results for the three methods from a source that is read several times and never copied." | unit tests `PositionAveragerSourceTest` and `PositionAveragerSourceHeapTest` (child JVM with a restricted heap) | Task 2 | text |
| 4 | "AC-4: Positions are clustered in one pass without being stored, and each cluster reports its count, mean and covariance, plus the global average and the noise count." | unit test `GridPositionClustererTest` | Task 3, Task 4 | text |
| 5 | "AC-5: Neither clustering fails at the ±180º meridian or at the poles. The grid is independent of the input order, and DBSCAN depends on it only for border positions." | unit tests `GridPositionClustererTest`, `DbscanPositionClustererTest` | Task 4, Task 5 | text |
| 6 | "AC-6: Positions held in memory are clustered with DBSCAN over `KDTree3D`, behind the same interface and result type as the grid, with exact count, mean and covariance per cluster." | unit test `DbscanPositionClustererTest` | Task 3, Task 5 | text |
| 7 | "AC-7: On well separated clusters the grid and DBSCAN agree, within the documented tolerances." | unit test `PositionClustererComparisonTest` | Task 6 | text |
| 8 | "AC-8: `mvn verify` passes with Checkstyle, PMD, CPD and SpotBugs enabled, and coverage of the new code is not below the project's level." | `mvn clean verify` and JaCoCo report | Task 8 | text |
| 9 | "AC-DOC: The documentation described in \"Documentation\" below is written, and the Antora site builds without warnings with every equation and figure rendering." | `/iru-update-docs`; `iru-build-docs` | Task 7, Task 9 | none |

## Current code state

- Java 21 Maven library, single module, no wrapper, no `module-info.java`. Tests run in the Surefire JVM with no heap
  setting in `pom.xml`.
- `averaging/PositionAverager`: settings `positions` (copied list), `weights`, `method`, `geodesic`, `tolerance`,
  `maxIterations`, `unbiasedCovariance`, with a `Builder` of `Consumer<PositionAverager>` fields applied in a fixed order.
  `estimate()` builds `effectiveSamples()` (drops zero weights and normalizes the rest to add up to one, which is a pass
  over the data), then `estimateSingle`, `estimateEcef`, `estimateNVector` or `estimateGeodesic`. All of them work on
  `double[]` arrays of every position. Results live in a private record `Result`.
- `averaging/WeightedStatistics`: package-private batch helper (`normalization`, `meanFactor`, `mean`, `covariance`).
  It needs every sample in arrays.
- `averaging/PositionWithCovariance` (issue #60): immutable position with covariance, built from a `NEDPosition` or an
  `ECEFPosition`, a 3x3 covariance and an optional `Geodesic`. It rejects positions within 43 km of the center of the
  Earth. `PositionAverager.getPositionWithCovariance()` and `getPositionWithAverageCovariance()` return it.
- `averaging/PositionAveragingException` (checked, extends `NavigationException`) and `PositionAveragingMethod`.
- `frames/converters`: `NEDtoECEFPositionConverter`, `ECEFtoNEDPositionConverter` (with
  `MIN_DISTANCE_TO_EARTH_CENTER`), `NEDtoECEFPositionCovarianceConverter.convertCovarianceNEDtoECEF` and
  `ECEFtoNEDPositionCovarianceConverter.convertCovarianceECEFtoNED`. `CoordinateTransformation.ecefToNedMatrix`.
- irurueta-geometry `KDTree3D(Collection<Point3D>)`: built once, at least 3 points. `locateNear(point, radius, int[]
  list, nmax)` returns how many indices it wrote, at most `nmax`. `nearestIndex(point)`.
- Docs: Antora in `docs/`, pages in `docs/modules/ROOT/pages` (`averaging.adoc` is the model), figures as hand-written
  SVG in `docs/modules/ROOT/images/averaging` (`viewBox`, Helvetica, colors `#4a5568` and `#2b6cb0`), `nav.adoc`,
  bibliography with `[[bib-...]]` anchors in `reference.adoc`. Equations use `stem` blocks (MathJax).
- Quality gates at `mvn verify`: Checkstyle (120 columns, Javadoc on every member, `MagicNumber`, visibility order,
  contiguous overloads, `package-info.java`), PMD, CPD (`cpd-exclusions.txt`) and SpotBugs.
- Precedents: `.archive/implementation_plan_48.md` (the averager) and `.archive/implementation_plan_60.md`.

## Implementation steps

For every task: follow `CLAUDE.md` (member order, `final`, `var`, test names `methodBeingTested_whenCondition_expectedResult`,
package-private tests, builders for optional settings) and add the license header used by the rest of the files. Use
fixed seeds. Run tests through the `iru-gate-runner` agent with the `iru-java-test` skill, scoped to the classes of the
task.

### Group 1 — Parallelizable: yes

- [x] Task 1. **Add `PositionAccumulator` and `WeightedPosition`** _(java)_
  - [x] Task 1.1. Create `averaging/WeightedPosition.java`: a public record `WeightedPosition(NEDPosition position,
    double weight)`. It does not copy or validate; consumers do. The Javadoc says that a source may reuse one instance.
  - [x] Task 1.2. Create `averaging/PositionAccumulator.java`, public and final. Its state is primitive fields only (no
    arrays, matrices or positions), so that an instance takes about 300 bytes: count (`long`), sum of weights `W`, sum
    of squared weights, mean and scatter (6 unique elements) of the ECEF coordinates, mean and scatter of the height,
    cross scatter between the ECEF coordinates and the height (3), and the weighted sum of n-vectors (3).
    ```java
    public PositionAccumulator();                        // unbiased covariances
    public PositionAccumulator(PositionAccumulator other); // copy
    public void add(NEDPosition position);
    public void add(NEDPosition position, double weight);
    public void add(ECEFPosition position);
    public void add(ECEFPosition position, double weight);
    public void merge(PositionAccumulator other);        // other is not modified; merging with itself is allowed
    public void reset();
    public boolean isUnbiasedCovariance();
    public void setUnbiasedCovariance(boolean unbiasedCovariance); // applied when results are read
    public long getCount();                              // positions of non-zero weight
    public double getSumOfWeights();
    public boolean isEmpty();
    ```
    Validation as in `PositionAverager` (`IllegalArgumentException`): position not null, finite, latitude within
    [-π/2, π/2]; ECEF positions with a finite distance to the center of the Earth of at least 43 km; weight finite and
    not negative. A position of zero weight is ignored and not counted.
  - [x] Task 1.3. Incremental update (Welford 1962; West 1979, with weights), for each accumulated quantity `x`:
    `W' = W + w`, `d = x - m`, `m' = m + (w / W') d`, `S' = S + w d (x - m')ᵀ`. The cross scatter uses the ECEF `d` and
    the height `(h - m_h')`. Never accumulate plain sums of coordinates or of their products. Merge (Chan, Golub and
    LeVeque 1983): `m = m_a + (W_b / W)(m_b - m_a)`, `S = S_a + S_b + (W_a W_b / W)(m_b - m_a)(m_b - m_a)ᵀ`, and sums for
    the count, the weights and the n-vectors. Merging an empty accumulator changes nothing.
  - [x] Task 1.4. Results. They are `null` (or `NaN`) while empty, and getters of a mean throw
    `PositionAveragingException` when it is undefined, with the limits of `PositionAverager` (centroid within 43 km of the
    center of the Earth, mean resultant length below 1e-12; define each constant once in the package).
    - `getMeanResultantLength()`.
    - Exact, equal to the `ECEF` method: `getCentroid()` (`ECEFPosition`), `getCentroidPosition()` (`NEDPosition`),
      `getEcefCovariance()` (ECEF axes) and `getCentroidCovariance()` (NED axes at the centroid).
    - Exact, equal to the `N_VECTOR` method: `getNVectorAveragePosition()`.
    - Approximate surface result: `getAveragePosition()` (latitude and longitude of the centroid, mean height),
      `getAverageEcefPosition()`, `getCovariance()`, `getAverageCovariance()` (covariance of the mean),
      `getPositionWithCovariance()` and `getPositionWithAverageCovariance()`.
    - Normalization `D = W` (population) or `W - Σw² / W` (unbiased); covariances are zero when the count is 1 or
      `D <= 0`. The covariance of the mean is the covariance times `Σw² / W²`. Give package-private access to both
      factors, for Task 2.
  - [x] Task 1.5. Surface covariance, in NED axes at `getAveragePosition()`, with `C = ecefToNedMatrix` there, `Σ_e` the
    ECEF covariance and `c` the cross-covariance between ECEF coordinates and height: the north and east block is the
    one of `C Σ_e Cᵀ`; the down variance is the variance of the height; the north-down and east-down terms are minus the
    north and east components of `C c`. Fill both triangles from the same values.
  - [x] Task 1.6. Javadoc: which results are exact and which approximate, the accuracy table of the issue, that the
    surface result is meant for spreads up to about 100 km, the factor `(1 + h / R)²` of distances at height, WGS84, not
    thread safe, and the sources.
  - [x] Task 1.7. Add `PositionAccumulatorTest`: `ECEF` and `N_VECTOR` results against `PositionAverager` (relative
    1e-9); surface mean and covariance against the in-memory `GEODESIC` result for east spreads of 10 m, 1 km, 10 km and
    100 km with a north spread three times larger (mean within 3e-6 m, 2e-5 m, 2e-3 m and 1.5 m; horizontal covariance
    within 1e-4, 1e-4, 1e-4 and 6e-3 relative; height variance within 1e-9 relative); cross terms with the height
    recovered from a known covariance at a 1 km spread, where rotating the ECEF covariance alone is wrong; weights;
    population and unbiased; one position; zero weights; NED and ECEF inputs agree; antipodal positions; empty results;
    every invalid argument; `reset`; copy; a 10 m cluster of one million positions recovers its covariance within 1%.
  - [x] Task 1.8. Add `PositionAccumulatorMergeTest`: random splits into 2 to 10 parts, merged in random orders, equal
    one accumulator within rounding error (relative 1e-9), for every result; empty accumulators on either side; merging
    with itself equals adding every position twice; the argument is not modified.

  Task 1 done: `WeightedPosition`, `PositionAccumulator`; `PositionAverager` now takes the mean resultant length limit
  from the accumulator. Tests in `PositionAccumulatorTest`, `PositionAccumulatorMergeTest` and `WeightedPositionTest`;
  `mvn clean verify` passes (2271 tests, no Checkstyle, PMD, CPD or SpotBugs violation). Line/branch coverage:
  `PositionAccumulator` 218/219 and 71/74, `WeightedPosition` 100%. All surface tolerances met. Note for Task 2: use
  `meanFactor()` and `normalization()`; the normalization of `WeightedStatistics` cancels for very unequal weights
  (1 and 1e-20 give half the value), while the one of the accumulator does not.

### Group 2 — Parallelizable: yes

- [x] Task 2. **Compute `PositionAverager` over a source that can be read again** _(java)_ — implemented in `PositionAverager`, `WeightedStatistics` and its test removed, `PositionAveragerSourceTest`, `PositionAveragerSourceHeapTest` and `PositionAveragerSourceHeapMain` added; group validated: `mvn clean verify` passes (2306 tests, no Checkstyle, PMD, CPD or SpotBugs violation), `PositionAverager` line 100%, branch 148/149.
  - [x] Task 2.1. Add to `PositionAverager` and its `Builder`: `setPositionSource(Iterable<NEDPosition>)` /
    `positionSource(...)` and `setWeightedPositionSource(Iterable<WeightedPosition>)` / `weightedPositionSource(...)`.
    A source replaces the positions and the weights, and `setPositions` or `setEcefPositions` replace a source. With a
    source, `getPositions()` and `getWeights()` return `null`, `setWeights` with a non-null value throws
    `IllegalArgumentException`, and `isReady()` is true. In the builder the last of the four inputs wins.
  - [x] Task 2.2. Rewrite `estimate()` as passes over one private abstraction that yields a fresh iteration of
    position and weight, backed by the copied list or by the source. Both inputs run the same code. No pass keeps the
    positions or one value per position. Zero weights are skipped in every pass.
    - Pass 1, every method: a `PositionAccumulator`, and a copy of the first effective position. A count of 1 gives the
      single position result, an exact copy of it, as today.
    - `ECEF`: mean and covariance from the accumulator; pass 2 for the maximum distance.
    - `N_VECTOR`: mean from the accumulator; pass 2 for the residuals, which gives the covariance and maximum distance.
    - `GEODESIC`: starts at the n-vector mean; one pass per iteration accumulates the weighted mean of the north and
      east residuals, their second moments and the maximum distance. The pass that converges gives the covariance, not
      centered again, as today. Down residuals use the mean height of the accumulator.
    - Positions of a source are validated as `setPositions` does, with `IllegalArgumentException`. A pass with a
      different count or sum of weights than the first one, or a source without positions of non-zero weight, throws
      `PositionAveragingException`.
  - [x] Task 2.3. Add `getPasses()` (0 before estimating). Update the class Javadoc: the table of passes per method, that
    the source must return the same positions in the same order on every pass, that it is never copied, and that a
    source may reuse one `NEDPosition` or `WeightedPosition` instance.
  - [x] Task 2.4. Remove `WeightedStatistics` and its test if nothing uses them any more. Existing tests must pass.
    Where a test compared with exact equality a value that now differs by rounding, use a tolerance of a few ulps and
    list it in the report.
  - [x] Task 2.5. Add `PositionAveragerSourceTest`: list and source give bit-identical results for the three methods,
    with and without weights, for every result getter; `getPasses()` is 1, 2, 2 and `getIterations() + 1`; the source is
    iterated exactly that many times; a generator that reuses one position instance; replacing rules between the four
    inputs, also in the builder; invalid positions in a source; an empty source; a source that changes between passes.
  - [x] Task 2.6. Add `PositionAveragerSourceHeapTest` with a helper class with a `main` in the test sources. The test
    starts a child JVM (`java.home`, the `java.class.path` of the test, `-Xmx24m -XX:+UseSerialGC`) through
    `ProcessBuilder`, with a timeout. In "source" mode the child averages one million generated positions with
    `GEODESIC` and must exit with 0. In "list" mode it first builds the list and must fail with `OutOfMemoryError`.
- [x] Task 3. **Add the clustering contracts and result types** _(java)_ — implemented in `clustering`, tests added; group validated: `mvn clean verify` passes (no new quality violation), 100% line and branch coverage.
  - [x] Task 3.1. Create the package `com.irurueta.navigation.clustering` with `package-info.java` and:
    ```java
    public interface PositionClusterer {
        PositionClustering cluster(Iterable<NEDPosition> positions) throws PositionClusteringException;
        PositionClustering clusterWeighted(Iterable<WeightedPosition> positions) throws PositionClusteringException;
    }
    ```
    `PositionClusteringException` extends `NavigationException`, with the four constructors of `GNSSException`.
  - [x] Task 3.2. `PositionCluster`, public, final and immutable, with package-private factories from a
    `PositionAccumulator` and from an estimated `PositionAverager`: `getCount()`, `getSumOfWeights()`,
    `getAveragePosition()`, `getAverageEcefPosition()`, `getCovariance()`, `getAverageCovariance()`,
    `getPositionWithCovariance()`, `getPositionWithAverageCovariance()`, `getMeanResultantLength()`,
    `getMinEcefBound()` and `getMaxEcefBound()` (the cells of the cluster, or the box of its positions), `isExact()`
    and `isAverageDefined()`. Position and covariance getters return `null` when the average is undefined.
  - [x] Task 3.3. `PositionClustering`, public, final and immutable: `getClusters()` (unmodifiable, sorted by count
    descending, then by sum of weights descending, then by ECEF mean x, y, z), `getNoiseCount()`,
    `getNoiseSumOfWeights()`, `getGlobal()` (a `PositionCluster` of everything, or `null` without positions) and
    `nearestCluster(NEDPosition)` / `nearestCluster(ECEFPosition)`: the cluster whose mean is nearest in ECEF, with a
    `KDTree3D` of the means built once when there are at least 3 defined means and a scan otherwise; `null` without
    clusters.
  - [x] Task 3.4. Create the package-private test helper `clustering/ClusterTestData` (test sources): seeded generators
    of Gaussian clusters with a known center, count and NED covariance, of uniform background noise, and shuffling.
  - [x] Task 3.5. Add `PositionClusteringExceptionTest`, `PositionClusterTest` and `PositionClusteringTest` (sorting and
    its ties, nearest cluster with 0, 1, 2, 3 and 50 clusters against a scan, undefined averages, immutability).

### Group 3 — Parallelizable: yes

- [x] Task 4. **Add the one-pass grid clusterer** _(java)_ — implemented in `GridPositionClusterer` (shared checks in `ClusteringUtils`), tests in `GridPositionClustererTest`; group validated: `mvn clean verify` passes (2368 tests, no Checkstyle, PMD, CPD or SpotBugs violation), line 165/167, branch 66/66. The pole cases use a 0.15 m mean tolerance (bound of `ECEFtoNEDPositionConverter` near the polar axis; about 9 mm measured).
  - [x] Task 4.1. Create `clustering/GridPositionClusterer.java`, implementing `PositionClusterer`, with a `Builder` and
    setters for `cellSize` (meters, finite and positive), `minCount` (finite and positive), `maxCells` (positive, no
    limit by default), `unbiasedCovariance`, `exactRefinement` (false by default) and `refinementMethod` (`GEODESIC` by
    default, not null).
  - [x] Task 4.2. Incremental use: `add(NEDPosition)`, `add(NEDPosition, double)`, `add(ECEFPosition)`,
    `add(ECEFPosition, double)`, `getCellCount()`, `reset()` and `cluster()`, which can be called more than once. Each
    position goes to the cell `(floor(x / c), floor(y / c), floor(z / c))` of its ECEF coordinates, a private record of
    three `long` used as the key of a `HashMap` of `PositionAccumulator`. A new cell beyond `maxCells` throws
    `PositionClusteringException` and adds nothing. Positions are never stored.
  - [x] Task 4.3. `cluster()`: a cell is dense when its sum of weights plus that of its 26 neighbours reaches
    `minCount`; dense cells that touch (26-neighbourhood) are joined with a union-find; the accumulators of each
    component are merged into a `PositionCluster`; the other cells add up to the noise; the merge of every cell is the
    global summary. Iterate cells in the order of their keys, so that the result does not depend on the input order.
  - [x] Task 4.4. `cluster(Iterable)` and `clusterWeighted(Iterable)`: reset, add every position in one pass and
    cluster. With `exactRefinement` they then read the source again: for each cluster, a `PositionAverager` with
    `refinementMethod` over a view of the source that keeps the positions whose cell belongs to it, which replaces its
    summary by an exact one. The global summary is refined in the same way.
  - [x] Task 4.5. Javadoc: the algorithm as this library's own design, with the idea it takes from DBSCAN (Ester et al.
    1996); how to choose `cellSize` and `minCount`; memory per occupied cell and an estimate; the known limits of the
    issue; the cost of the refinement; that summaries are approximate unless refined.
  - [x] Task 4.6. Add `GridPositionClustererTest` with the grid cases of the issue: three synthetic clusters with the
    right count, mean and covariance; noise; a cluster across the ±180º meridian and one around each pole in one piece;
    the same clusters for shuffled input; two clusters closer than `cellSize` joined; a cluster on a corner shared by
    eight cells with fewer than `minCount` positions in each; `maxCells`; the global summary equal to one accumulator
    over all positions; weights; no positions; incremental use equal to `cluster(Iterable)`; the refinement equal to
    `PositionAverager` over the positions of each cluster; builder and setters.
- [x] Task 5. **Add the in-memory DBSCAN clusterer** _(java)_ — implemented in `DbscanPositionClusterer` (shared checks in `ClusteringUtils`), tests in `DbscanPositionClustererTest`; group validated: `mvn clean verify` passes (no quality violation), line 137/139, branch 52/52. The chord difference at 10 km is about 1 mm, not the 0.1 mm of the issue (for Task 9).
  - [x] Task 5.1. Create `clustering/DbscanPositionClusterer.java`, implementing `PositionClusterer`, with a `Builder`
    and setters for `radius` (meters, finite and positive), `minCount` (finite and positive), `averagingMethod`
    (`GEODESIC` by default), `geodesic` and `unbiasedCovariance`.
  - [x] Task 5.2. `cluster` copies the positions and weights, validates them as `PositionAverager` does, converts them
    to ECEF `Point3D` and builds one `KDTree3D`. Before relying on it, check with a test that `locateNear` returns
    indices in the order of the given collection and includes points at exactly the radius; if not, map the points back
    and say so in the Javadoc. Use one reusable `int[]` of the size of the input. With fewer than 3 positions use a scan.
  - [x] Task 5.3. DBSCAN (Ester et al. 1996), visiting positions in input order: a position is a core position when the
    sum of weights within `radius` of it, itself included, reaches `minCount`; a cluster grows from a core position
    through the core positions within `radius`, with a queue and not recursion; a position that is not core joins the
    first cluster that reaches it; the rest is noise. Positions of zero weight are dropped.
  - [x] Task 5.4. Summaries: one `PositionAverager` per cluster over its positions and weights, with the settings of the
    clusterer, and one over all positions for the global summary. `PositionAveragingException` gives an undefined
    average, not a failure.
  - [x] Task 5.5. Javadoc: core, border and noise positions; that distances are chords in ECEF, which differ from the
    geodesic distance by about `d³ / (24 R²)`; that border positions are the only dependence on the input order; that
    its result can differ from the grid; its memory and practical limit, pointing to the grid beyond it.
  - [x] Task 5.6. Add `DbscanPositionClustererTest` with the DBSCAN cases of the issue: the synthetic clusters with
    count, mean and covariance equal to `PositionAverager` over each cluster's positions; noise; clusters across the
    ±180º meridian and around a pole; a chain of positions closer than `radius` in one cluster, split by a wider gap;
    weights; fewer positions than `minCount`; 0, 1 and 2 positions; a border position between two clusters assigned by
    input order, with the core positions unchanged when the input is shuffled; builder and setters.

### Group 4 — Parallelizable: yes

- [x] Task 6. **Compare both clusterers** _(java)_ — tests in `clustering/PositionClustererComparisonTest` (5 run, all pass; test-only, no main code changed so no coverage target); full `mvn clean verify` passes (2373 tests), no Checkstyle/PMD/CPD/SpotBugs issues.
  - [x] Task 6.1. Add `clustering/PositionClustererComparisonTest`: for clusters well separated compared with the cell
    size, a method taking a `PositionClusterer` gives, with either implementation, the same number of clusters, equal
    counts, and means and covariances within the tolerances of the one-pass approximation; with the exact refinement
    of the grid they agree within rounding error; a case where they differ on purpose (two clusters closer than one
    cell and farther than `radius`).

### Group 5 — Parallelizable: no — the build of Task 8 checks the Javadoc fixed by Task 7

- [x] Task 7. **Audit the Javadoc and the citations of the new code** _(java)_
  - [x] Task 7.1. Run `iru-java-javadoc` on the new and changed classes. Every result states whether it is exact or
    approximate, and with what accuracy.
  - [x] Task 7.2. For Welford (1962), West (1979), Chan, Golub and LeVeque (1983) and Ester et al. (1996), look for the
    paper (the `web-fetch` agent, open copies) and take equation, section or algorithm numbers from it. Cite without
    numbers what could not be read, never from memory, and list it in the report.

  Task 7 done (comments only). Ester et al. 1996 read in full (https://cdn.aaai.org/KDD/1996/KDD96-037.pdf):
  Definitions 1-6, Lemmas 1-2, Sections 3, 4, 4.1 and 4.2. Welford 1962, West 1979 and Chan et al. 1983 could not be
  read (publisher and repository 403 or TLS errors), so they are cited without numbers. Measured accuracy table, for
  Task 9 (east 10 m, 1 km, 10 km, 100 km): mean 0.8 um, 3.7 um, 0.5 mm, 0.33 m; horizontal covariance 3.1e-5, 3.1e-5,
  9e-6, 2.3e-3. An accumulator takes about 200 bytes; a grid cell and a DBSCAN position about 300 bytes. Within about
  1 m of the polar axis results converted from ECEF can be off by about 15 cm.
- [x] Task 8. **Run the full build**
  - [x] Task 8.1. Run `mvn clean verify` through `iru-gate-runner`: all tests pass, and Checkstyle, PMD, CPD and SpotBugs
    report no violation. Do not use `-Dquality.skip`. Prefer fixing CPD duplications to excluding them.
  - [x] Task 8.2. Check in the JaCoCo report that the new classes have at least 95% line and 85% branch coverage.

  Task 8 done: `mvn clean verify` passes (2375 tests; 0 Checkstyle, PMD, CPD and SpotBugs findings). Line/branch per
  top-level class with nested types: `PositionAccumulator` 218/219 and 72/74, `PositionAverager` 284/284 and 152/153,
  `WeightedPosition` 1/1, `GridPositionClusterer` 225/228 and 93/94, `DbscanPositionClusterer` 157/159 and 54/54,
  `PositionCluster` 38/38 and 16/16, `PositionClustering` 41/41 and 22/22, `ClusteringUtils` 12/12 and 6/6,
  `PositionClusteringException` 8/8. Two tests added to `GridPositionClustererTest` for the filtered view.

### Group 6 — Parallelizable: yes

- [x] Task 9. **Write the documentation**
  - [x] Task 9.1. Run `/iru-update-docs` for the changes of this branch (target: antora), following the "Documentation"
    section of the issue item by item:
    - `averaging.adoc`: the table "Which approach for which data"; the incremental update and why plain sums fail, with
      the measured numbers; the merge; the one-pass surface mean and covariance with the cross terms and the accuracy
      table; exact results from a source, with the passes of each method. Say that the one-pass geodesic mean is not
      implemented.
    - New `clustering.adoc`, in `nav.adoc` after `averaging.adoc` and linked from `index.adoc`: the grid, DBSCAN, their
      comparison, how to choose the parameters, a memory estimate, and BIRCH as a follow-up.
    - A `stem` block for every formula. No formula only in words.
    - SVG figures in the style of the existing ones: in `images/averaging`, merging accumulators and the curvature
      leaking into "down"; in a new `images/clustering`, the grid with dense cells, neighbourhoods, clusters and noise,
      a cluster straddling cell borders, DBSCAN core, border and noise positions, and the same data clustered by both.
    - The five code examples of the issue, compiled against the final API.
    - `reference.adoc`: entries with anchors for Welford, West, Chan et al., Ester et al., Zhang et al. (BIRCH),
      Bonnabel and Sculley, linked from the pages that use them, with the citation rule of Task 7.2.
  - [x] Task 9.2. `CHANGELOG.md`, Unreleased: Added, the new classes and package; Changed, that `PositionAverager`
    results can differ in their last bits. Add `clustering` to the package lists of `CLAUDE.md` and `README.md`. Leave
    `whats-new.adoc` for the release.
  - [x] Task 9.3. Build the site with `iru-build-docs`. It must have no warnings, and every equation and figure must
    render: open the two pages and check them, and say in the report how it was checked.

  Task 9 done: new `clustering.adoc` (nav, index), streaming section of `averaging.adoc`, six SVG figures, `reference.adoc`
  entries, `CHANGELOG.md`, package lists of `CLAUDE.md` and `README.md`. The code examples of both pages compile with
  `javac` against `target/classes`. Antora builds with no warning; equations and figures checked in a browser (no
  `merror`, no raw TeX). Three older equations of `averaging.adoc` are wider than the column at a 1024 px window.

## Execution notes

- Task 9.2: the `CLAUDE.md` package-list line (add `clustering`) was reverted before archiving, pending the user's
  explicit approval. The `README.md` one is done.
- Full verification: `mvn clean jacoco:prepare-agent install jacoco:report javadoc:jar -P '!build-extras'` passes with
  2375 tests and no Checkstyle, PMD, CPD or SpotBugs violation. `source:jar` was dropped from the command because
  `pom.xml` already binds that plugin.
