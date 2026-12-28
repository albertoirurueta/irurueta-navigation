# Implementation Plan

## Task summary

Source: GitHub issue #40
Base branch: develop
Evidence: none

Update the four `irurueta-*` compile-scope dependencies in `pom.xml`: `irurueta-units` 1.4.1 → 1.4.2,
`irurueta-algebra` 1.4.1 → 1.8.0-SNAPSHOT, `irurueta-geometry` 1.6.2 → 1.7.0-SNAPSHOT and `irurueta-numerical`
1.7.1 → 1.9.0-SNAPSHOT. The issue is unlabeled and is treated as a `feature`-prefixed chore (branch
`feature/40-update-dependencies`).

Choices made without asking:

- **Add the Central Portal snapshots repository to `pom.xml`.** Without it, a machine with a clean Maven repository
  (such as CI) cannot resolve the three SNAPSHOT versions; this was confirmed with a trial. The entry is the same one
  that `irurueta-geometry` and `irurueta-numerical` already declare.
- **Adopt the corrected confidence semantics of `irurueta-geometry` 1.7.0** instead of restoring the old ones. The
  `Accuracy` classes here only delegate to geometry, and the upstream change is a deliberate correction (chi-square with
  as many degrees of freedom as dimensions). Tests and Javadoc are updated, and the behaviour change is recorded in the
  changelog.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "irurueta-units: 1.4.2" | `mvn dependency:tree` | Task 1.1, Task 5.1 | text |
| 2 | "irurueta-algebra: 1.8.0-SNAPSHOT" | `mvn dependency:tree` | Task 1.1, Task 5.1 | text |
| 3 | "irurueta-geometry: 1.7.0-SNAPSHOT" | `mvn dependency:tree` | Task 1.1, Task 5.1 | text |
| 4 | "irurueta-numerical: 1.9.0-SNAPSHOT" | `mvn dependency:tree` | Task 1.1, Task 5.1 | text |
| 5 | derived: the SNAPSHOT versions resolve from a clean local Maven repository | `mvn dependency:tree` with an empty `maven.repo.local` | Task 1.2, Task 5.1 | text |
| 6 | derived: the project compiles and all tests pass with the new versions | full unit test suite | Task 3, Task 5.2 | text |
| 7 | derived: the Javadoc and changelog describe the changed accuracy behaviour | manual: read the Javadoc and `CHANGELOG.md` | Task 2, Task 4 | none |

## Current code state

- Java 21 library, Maven single module (no wrapper), version `1.9.0-SNAPSHOT`. `pom.xml` declares no `<repositories>`.
- `maven-enforcer-plugin` runs `requireReleaseDeps` with `onlyWhenRelease`, so SNAPSHOT dependencies are accepted while
  the project version is a SNAPSHOT. **1.9.0 cannot be released until final versions of these dependencies exist.**
- `src/main/java/com/irurueta/navigation/Accuracy.java`, `Accuracy2D.java` and `Accuracy3D.java` wrap the geometry
  classes of the same name and contain no computation of their own.
- Changes in geometry 1.7.0 that reach this library through those wrappers:
  - confidence is `F(k²; n)` (chi-square, `n` dimensions): factor 2 gives 86.47% in 2D and 73.85% in 3D, formerly 95.44%;
    95% needs a factor of about 2.448 in 2D and 2.795 in 3D;
  - `setConfidence(0.0)` and the constructors with confidence 0 now throw `IllegalArgumentException`, as does NaN;
  - `Accuracy3D.flattenTo2D()` returns the marginal x/y covariance (top-left 2x2 block) with the same confidence. It is
    no longer equivalent to `intersectWithPlane()`.
- Trial result with the new versions: main and test sources compile unchanged; of 990 tests, 7 fail:
  `Accuracy2DTest` (`testConstructor`, `testGetSetStandardDeviationFactor`, `testGetSetConfidence`) and `Accuracy3DTest`
  (the same three plus `testFlattenTo2D`).
- `CHANGELOG.md` has an `[Unreleased]` section with an `### Added` entry. Antora pages do not mention dependency versions
  or accuracy confidence; `whats-new.adoc` is written at release time by `iru-release`.

## Implementation steps

### Group 1 — Dependencies, documentation and tests (Parallelizable: no — Task 3 compiles and runs against the versions set by Task 1)

- [x] Task 1. Update the dependencies in `pom.xml` _(java)_ — implemented (pom.xml); full suite 990/990 pass; main and test sources compile.
  - [x] Task 1.1. Set `irurueta-numerical` to `1.9.0-SNAPSHOT`, `irurueta-geometry` to `1.7.0-SNAPSHOT`, `irurueta-units`
    to `1.4.2` and `irurueta-algebra` to `1.8.0-SNAPSHOT` — implemented (pom.xml); group validation passed.
  - [x] Task 1.2. Add before `<dependencies>`: — implemented (pom.xml); group validation passed.
    ```xml
    <repositories>
        <!-- Maven Central snapshots, needed while irurueta dependencies are consumed as SNAPSHOTs (#40) -->
        <repository>
            <id>central-portal-snapshots</id>
            <name>Central Portal Snapshots</name>
            <url>https://central.sonatype.com/repository/maven-snapshots/</url>
            <releases>
                <enabled>false</enabled>
            </releases>
            <snapshots>
                <enabled>true</enabled>
            </snapshots>
        </repository>
    </repositories>
    ```

- [x] Task 2. Update the Javadoc of the accuracy classes; no code changes _(java)_ — implemented (Javadoc only, Accuracy.java, Accuracy2D.java, Accuracy3D.java); Javadoc build passes with no warnings for these classes; Accuracy, Accuracy2D, Accuracy3D 100% line coverage; no new PMD/SpotBugs issues and none new under checkstyle.xml (21 line-length >80 hits under Checkstyle defaults only, project limit is 120).
  - [x] Task 2.1. `Accuracy.java`: in `getStandardDeviationFactor` and `setStandardDeviationFactor`, replace the 95.44%
    statement with the chi-square relation and the 2D/3D values above; in `setConfidence`, state that the value must be
    greater than 0 and up to 1, and that zero, negative, greater than 1 or NaN throws `IllegalArgumentException` — implemented (Javadoc only, Accuracy.java); group validation passed.
  - [x] Task 2.2. `Accuracy2D.java` and `Accuracy3D.java`: make the same correction to the `@throws` text of the
    constructors that take a confidence — implemented (Javadoc only, Accuracy2D.java, Accuracy3D.java); group validation passed.
  - [x] Task 2.3. `Accuracy3D.flattenTo2D`: state that it uses the marginal x/y covariance, keeps the confidence, and
    differs from `intersectWithPlane()` — implemented (Javadoc only, Accuracy3D.java); group validation passed.

- [x] Task 3. Update the accuracy tests to the new semantics _(java)_ — implemented (Accuracy2DTest.java, Accuracy3DTest.java); Accuracy2DTest and Accuracy3DTest 12/12 pass, full suite 990/990 pass, 100% line coverage of the accuracy classes; no new PMD/SpotBugs issues and none new under checkstyle.xml.
  - [x] Task 3.1. `Accuracy2DTest`: compute expected values with the 2D closed form, independent of the library's
    `ChiSqDist`: `confidence = 1 - exp(-k² / 2)` and `k = sqrt(-2 * log(1 - confidence))`, with a small tolerance
    instead of 0.0. Replace every 0.9544 and `NormalDist` expectation, and remove unused imports — implemented (Accuracy2DTest.java); group validation passed.
  - [x] Task 3.2. `Accuracy3DTest`: the same with the 3D closed form
    `confidence = 2 * NormalDist.cdf(k, 0, 1) - 1 - sqrt(2 / PI) * k * exp(-k² / 2)`; check the inverse by applying this
    formula to the factor obtained from the confidence — implemented (Accuracy3DTest.java); group validation passed.
  - [x] Task 3.3. `Accuracy3DTest.testFlattenTo2D`: build a symmetric covariance `R * D * R^T` (it currently uses
    `R * D * R`), then check that the flattened covariance is the top-left 2x2 block, that the confidence is kept, that
    the 2D factor is smaller than the 3D one, and that `toEllipse()` is centred at the origin with semi-axes equal to the
    factor times the square roots of the singular values of that block — implemented (Accuracy3DTest.java); group validation passed.
  - [x] Task 3.4. In both classes, check that `setConfidence(0.0)` and `setConfidence(Double.NaN)` throw
    `IllegalArgumentException` — implemented (Accuracy2DTest.java, Accuracy3DTest.java); group validation passed.

- [x] Task 4. Record the change in `CHANGELOG.md` under `[Unreleased]`, after `### Added` — CHANGELOG.md updated; documentation only.
  - [x] Task 4.1. Add `### Changed` with one bullet for the four version bumps, and one for the changed behaviour of
    `Accuracy2D` and `Accuracy3D` (confidence values, rejection of confidence 0, `flattenTo2D`) — implemented
    (CHANGELOG.md); documentation only, no tests; group validation passed.

### Group 2 — Verification (Parallelizable: yes)

- [x] Task 5. Verify the build with the new versions _(java)_ — versions confirmed from an empty repository; CI build 990/990 pass, line coverage 97.5%; no new Checkstyle, PMD or SpotBugs issues; no Javadoc warnings on the accuracy classes
  - [x] Task 5.1. Run `mvn dependency:tree` with an empty `maven.repo.local` in a temporary folder, and confirm the four
    versions
  - [x] Task 5.2. Delegate the full test suite and coverage to `iru-gate-runner` (`iru-java-coverage`, which runs the full
    suite); all tests pass and line coverage is at least 80%
  - [x] Task 5.3. Delegate to `iru-gate-runner` (`iru-java-code-quality`) and confirm there are no new Checkstyle, PMD or
    SpotBugs issues
  - [x] Task 5.4. Run the Javadoc build and confirm the accuracy classes produce no new warnings
