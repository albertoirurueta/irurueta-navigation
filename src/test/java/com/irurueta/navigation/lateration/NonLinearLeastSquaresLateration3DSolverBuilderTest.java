/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *         http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
package com.irurueta.navigation.lateration;

import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Sphere;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.NotReadyException;
import java.util.Arrays;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests of the builder of {@link NonLinearLeastSquaresLateration3DSolver}.
 */
@ExtendWith(MockitoExtension.class)
class NonLinearLeastSquaresLateration3DSolverBuilderTest {

    /**
     * Number of samples which is not enough to solve the problem.
     */
    private static final int TOO_FEW = 1;

    /**
     * Tolerance to compare estimated positions.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Standard deviation of distances.
     */
    private static final double STANDARD_DEVIATION = 0.5;

    /**
     * Listener of the solvers.
     */
    @Mock
    private LaterationSolverListener<Point3D> listener;

    /**
     * An empty builder creates the same solver as the default constructor.
     */
    @Test
    void build_whenNothingSet_returnsSolverEqualToDefaultConstructed() {
        assertEquivalent(new NonLinearLeastSquaresLateration3DSolver(), NonLinearLeastSquaresLateration3DSolver.builder().build());
    }

    /**
     * Positions and distances reach their getters.
     */
    @Test
    void positionsAndDistances_whenValid_gettersReturnSameValues() {
        final var positions = positions();
        final var distances = distances(positions);

        final var solver = NonLinearLeastSquaresLateration3DSolver.builder().positionsAndDistances(positions, distances).build();

        assertSame(positions, solver.getPositions());
        assertSame(distances, solver.getDistances());
        assertTrue(solver.isReady());
    }

    /**
     * Spheres reach the solver as positions and distances.
     */
    @Test
    void spheres_whenValid_gettersReturnTheirCentersAndRadii() {
        final var positions = positions();
        final var distances = distances(positions);

        final var solver = NonLinearLeastSquaresLateration3DSolver.builder().spheres(spheres(positions, distances)).build();

        assertSamples(positions, distances, solver);
    }

    /**
     * The listener reaches its getter.
     */
    @Test
    void listener_whenValid_getListenerReturnsSameValue() {
        assertSame(listener, NonLinearLeastSquaresLateration3DSolver.builder().listener(listener).build().getListener());
    }

    /**
     * A null listener replaces a previously given one.
     */
    @Test
    void listener_whenNull_getListenerReturnsNull() {
        assertNull(NonLinearLeastSquaresLateration3DSolver.builder().listener(listener).listener(null).build().getListener());
    }

    /**
     * Null positions are rejected.
     */
    @Test
    void build_whenPositionsAreNull_throwsIllegalArgumentException() {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = NonLinearLeastSquaresLateration3DSolver.builder().positionsAndDistances(null, distances);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Null distances are rejected.
     */
    @Test
    void build_whenDistancesAreNull_throwsIllegalArgumentException() {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = NonLinearLeastSquaresLateration3DSolver.builder().positionsAndDistances(positions, null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Different lengths are rejected.
     */
    @Test
    void build_whenLengthsDiffer_throwsIllegalArgumentException() {
        final var positions = positions();

        final var builder = NonLinearLeastSquaresLateration3DSolver.builder().positionsAndDistances(positions, new double[positions.length + 1]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Too few positions are rejected.
     */
    @Test
    void build_whenTooFewPositions_throwsIllegalArgumentException() {
        final var builder = NonLinearLeastSquaresLateration3DSolver.builder().positionsAndDistances(new Point3D[TOO_FEW], new double[TOO_FEW]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Null spheres are rejected.
     */
    @Test
    void build_whenSpheresAreNull_throwsIllegalArgumentException() {
        final var builder = NonLinearLeastSquaresLateration3DSolver.builder().spheres(null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Too few spheres are rejected.
     */
    @Test
    void build_whenTooFewSpheres_throwsIllegalArgumentException() {
        final var builder = NonLinearLeastSquaresLateration3DSolver.builder().spheres(new Sphere[TOO_FEW]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * The last call wins when spheres are given after positions and distances.
     */
    @Test
    void spheres_whenCalledAfterPositionsAndDistances_replacesThem() {
        final var positions = positions();
        final var distances = distances(positions);
        final var others = otherPositions();

        final var solver = NonLinearLeastSquaresLateration3DSolver.builder()
                .positionsAndDistances(others, distances(others))
                .spheres(spheres(positions, distances))
                .build();

        assertSamples(positions, distances, solver);
    }

    /**
     * The last call wins when positions and distances are given after spheres.
     */
    @Test
    void positionsAndDistances_whenCalledAfterSpheres_replacesThem() {
        final var positions = positions();
        final var distances = distances(positions);
        final var others = otherPositions();

        final var solver = NonLinearLeastSquaresLateration3DSolver.builder()
                .spheres(spheres(others, distances(others)))
                .positionsAndDistances(positions, distances)
                .build();

        assertSame(positions, solver.getPositions());
        assertSame(distances, solver.getDistances());
    }

    /**
     * The order of the calls to the builder does not change the result.
     */
    @Test
    void build_whenCallOrderChanges_returnsEquivalentSolvers() {
        final var positions = positions();
        final var distances = distances(positions);

        final var solver1 = NonLinearLeastSquaresLateration3DSolver.builder()
                .positionsAndDistances(positions, distances)
                .listener(listener)
                .build();
        final var solver2 = NonLinearLeastSquaresLateration3DSolver.builder()
                .listener(listener)
                .positionsAndDistances(positions, distances)
                .build();

        assertEquivalent(solver1, solver2);
    }

    /**
     * Each call to build creates a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsDifferentInstances() {
        final var builder = NonLinearLeastSquaresLateration3DSolver.builder().listener(listener);

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * A built solver solves the lateration problem.
     */
    @Test
    void build_whenValidSamples_solverEstimatesPosition() throws LaterationException, NotReadyException, LockedException {
        final var positions = positions();

        final var solver = NonLinearLeastSquaresLateration3DSolver.builder().positionsAndDistances(positions, distances(positions)).build();
        solver.solve();

        assertEquals(0.0, solver.getEstimatedPosition().distanceTo(new InhomogeneousPoint3D(3.0, 4.0, 5.0)), ABSOLUTE_ERROR);
    }

    /**
     * Standard deviations reach the solver when given before the samples.
     */
    @Test
    void distanceStandardDeviations_whenGivenBeforePositionsAndDistances_getterReturnsSameValue() {
        final var positions = positions();
        final var distances = distances(positions);
        final var deviations = deviations(positions.length);

        final var solver = NonLinearLeastSquaresLateration3DSolver.builder()
                .distanceStandardDeviations(deviations)
                .positionsAndDistances(positions, distances)
                .build();

        assertSame(deviations, solver.getDistanceStandardDeviations());
        assertSamples(positions, distances, solver);
    }

    /**
     * Standard deviations reach the solver when given after the samples.
     */
    @Test
    void distanceStandardDeviations_whenGivenAfterPositionsAndDistances_getterReturnsSameValue() {
        final var positions = positions();
        final var distances = distances(positions);
        final var deviations = deviations(positions.length);

        final var solver = NonLinearLeastSquaresLateration3DSolver.builder()
                .positionsAndDistances(positions, distances)
                .distanceStandardDeviations(deviations)
                .build();

        assertSame(deviations, solver.getDistanceStandardDeviations());
        assertSamples(positions, distances, solver);
    }

    /**
     * Standard deviations reach the solver when given before the samples.
     */
    @Test
    void distanceStandardDeviations_whenGivenBeforeSpheres_getterReturnsSameValue() {
        final var positions = positions();
        final var distances = distances(positions);
        final var deviations = deviations(positions.length);

        final var solver = NonLinearLeastSquaresLateration3DSolver.builder()
                .distanceStandardDeviations(deviations)
                .spheres(spheres(positions, distances))
                .build();

        assertSame(deviations, solver.getDistanceStandardDeviations());
        assertSamples(positions, distances, solver);
    }

    /**
     * Standard deviations reach the solver when given after the samples.
     */
    @Test
    void distanceStandardDeviations_whenGivenAfterSpheres_getterReturnsSameValue() {
        final var positions = positions();
        final var distances = distances(positions);
        final var deviations = deviations(positions.length);

        final var solver = NonLinearLeastSquaresLateration3DSolver.builder()
                .spheres(spheres(positions, distances))
                .distanceStandardDeviations(deviations)
                .build();

        assertSame(deviations, solver.getDistanceStandardDeviations());
        assertSamples(positions, distances, solver);
    }

    /**
     * Default standard deviations are used when none are given.
     */
    @Test
    void distanceStandardDeviations_whenAbsent_solverUsesDefaults() {
        final var positions = positions();
        final var distances = distances(positions);
        final var expected = new double[positions.length];
        Arrays.fill(expected, NonLinearLeastSquaresLateration3DSolver.DEFAULT_DISTANCE_STANDARD_DEVIATION);

        final var solver = NonLinearLeastSquaresLateration3DSolver.builder().positionsAndDistances(positions, distances).build();

        assertArrayEquals(expected, solver.getDistanceStandardDeviations());
    }

    /**
     * Standard deviations with a wrong length are rejected.
     */
    @Test
    void build_whenStandardDeviationsHaveWrongLength_throwsIllegalArgumentException() {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = NonLinearLeastSquaresLateration3DSolver.builder()
                .positionsAndDistances(positions, distances)
                .distanceStandardDeviations(new double[positions.length + 1]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Standard deviations with a wrong length for the spheres are rejected.
     */
    @Test
    void build_whenStandardDeviationsHaveWrongLengthForSpheres_throwsIllegalArgumentException() {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = NonLinearLeastSquaresLateration3DSolver.builder()
                .spheres(spheres(positions, distances))
                .distanceStandardDeviations(new double[positions.length + 1]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Explicitly null standard deviations are rejected.
     */
    @Test
    void build_whenStandardDeviationsAreNull_throwsIllegalArgumentException() {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = NonLinearLeastSquaresLateration3DSolver.builder()
                .positionsAndDistances(positions, distances)
                .distanceStandardDeviations(null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Explicitly null standard deviations are rejected with spheres.
     */
    @Test
    void build_whenStandardDeviationsAreNullForSpheres_throwsIllegalArgumentException() {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = NonLinearLeastSquaresLateration3DSolver.builder()
                .spheres(spheres(positions, distances))
                .distanceStandardDeviations(null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Standard deviations cannot be set without samples.
     */
    @Test
    void build_whenStandardDeviationsWithoutSamples_throwsIllegalArgumentException() {

        final var builder = NonLinearLeastSquaresLateration3DSolver.builder()
                .distanceStandardDeviations(new double[TOO_FEW]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * The last samples are the ones combined with the standard deviations.
     */
    @Test
    void positionsAndDistances_whenCalledAfterSpheresWithStandardDeviations_replacesThem() {
        final var positions = positions();
        final var distances = distances(positions);
        final var others = otherPositions();
        final var deviations = deviations(positions.length);

        final var solver = NonLinearLeastSquaresLateration3DSolver.builder()
                .spheres(spheres(others, distances(others)))
                .distanceStandardDeviations(deviations)
                .positionsAndDistances(positions, distances)
                .build();

        assertSame(positions, solver.getPositions());
        assertSame(deviations, solver.getDistanceStandardDeviations());
    }

    /**
     * The initial position reaches its getter.
     */
    @Test
    void initialPosition_whenValid_getInitialPositionReturnsSameValue() {
        final var initialPosition = new InhomogeneousPoint3D();

        final var solver = NonLinearLeastSquaresLateration3DSolver.builder().initialPosition(initialPosition).build();

        assertSame(initialPosition, solver.getInitialPosition());
    }

    /**
     * A null initial position replaces a previously given one.
     */
    @Test
    void initialPosition_whenNull_getInitialPositionReturnsNull() {
        final var solver = NonLinearLeastSquaresLateration3DSolver.builder()
                .initialPosition(new InhomogeneousPoint3D())
                .initialPosition(null)
                .build();

        assertNull(solver.getInitialPosition());
    }

    /**
     * The order of all the settings does not change the result.
     */
    @Test
    void build_whenAllSettingsGivenInDifferentOrder_returnsEquivalentSolvers() {
        final var positions = positions();
        final var distances = distances(positions);
        final var deviations = deviations(positions.length);
        final var initialPosition = new InhomogeneousPoint3D();

        final var solver1 = NonLinearLeastSquaresLateration3DSolver.builder()
                .positionsAndDistances(positions, distances)
                .distanceStandardDeviations(deviations)
                .initialPosition(initialPosition)
                .listener(listener)
                .build();
        final var solver2 = NonLinearLeastSquaresLateration3DSolver.builder()
                .listener(listener)
                .initialPosition(initialPosition)
                .distanceStandardDeviations(deviations)
                .positionsAndDistances(positions, distances)
                .build();

        assertEquivalent(solver1, solver2);
    }

    /**
     * Creates the known positions.
     *
     * @return known positions.
     */
    private static Point3D[] positions() {
        return new Point3D[]{
                new InhomogeneousPoint3D(0.0, 0.0, 0.0),
                new InhomogeneousPoint3D(10.0, 0.0, 0.0),
                new InhomogeneousPoint3D(0.0, 10.0, 0.0),
                new InhomogeneousPoint3D(0.0, 0.0, 10.0),
                new InhomogeneousPoint3D(7.0, 8.0, 9.0)
        };
    }

    /**
     * Creates positions different from the ones returned by {@link #positions()}.
     *
     * @return other positions.
     */
    private static Point3D[] otherPositions() {
        return new Point3D[]{
                new InhomogeneousPoint3D(1.0, 1.0, 1.0),
                new InhomogeneousPoint3D(11.0, 2.0, 1.0),
                new InhomogeneousPoint3D(2.0, 12.0, 3.0),
                new InhomogeneousPoint3D(1.0, 2.0, 13.0),
                new InhomogeneousPoint3D(8.0, 9.0, 7.0)
        };
    }

    /**
     * Computes the distances from the provided positions to the true position.
     *
     * @param positions known positions.
     * @return distances.
     */
    private static double[] distances(final Point3D[] positions) {
        final var target = new InhomogeneousPoint3D(3.0, 4.0, 5.0);
        final var distances = new double[positions.length];
        for (var i = 0; i < positions.length; i++) {
            distances[i] = positions[i].distanceTo(target);
        }
        return distances;
    }

    /**
     * Creates spheres with the provided centers and radii.
     *
     * @param positions centers.
     * @param distances radii.
     * @return spheres.
     */
    private static Sphere[] spheres(final Point3D[] positions, final double[] distances) {
        final var spheres = new Sphere[positions.length];
        for (var i = 0; i < positions.length; i++) {
            spheres[i] = new Sphere(positions[i], distances[i]);
        }
        return spheres;
    }

    /**
     * Checks that the solver contains the provided positions and distances.
     *
     * @param positions expected positions.
     * @param distances expected distances.
     * @param solver    solver to be checked.
     */
    private static void assertSamples(
            final Point3D[] positions, final double[] distances, final NonLinearLeastSquaresLateration3DSolver solver) {
        assertArrayEquals(positions, solver.getPositions());
        assertArrayEquals(distances, solver.getDistances());
    }

    /**
     * Compares two solvers through all their getters.
     *
     * @param expected expected solver.
     * @param actual   actual solver.
     */
    private static void assertEquivalent(
            final NonLinearLeastSquaresLateration3DSolver expected, final NonLinearLeastSquaresLateration3DSolver actual) {
        assertSame(expected.getListener(), actual.getListener());
        assertArrayEquals(expected.getPositions(), actual.getPositions());
        assertArrayEquals(expected.getDistances(), actual.getDistances());
        assertEquals(expected.isReady(), actual.isReady());
        assertEquals(expected.isLocked(), actual.isLocked());
        assertArrayEquals(expected.getEstimatedPositionCoordinates(), actual.getEstimatedPositionCoordinates());
        assertEquals(expected.getEstimatedPosition(), actual.getEstimatedPosition());
        assertEquals(expected.getNumberOfDimensions(), actual.getNumberOfDimensions());
        assertEquals(expected.getType(), actual.getType());
        assertEquals(expected.getMinRequiredPositionsAndDistances(), actual.getMinRequiredPositionsAndDistances());
        assertEquals(expected.getSpheres() == null, actual.getSpheres() == null);
        assertArrayEquals(expected.getDistanceStandardDeviations(), actual.getDistanceStandardDeviations());
        assertEquals(expected.getInitialPosition(), actual.getInitialPosition());
        assertEquals(expected.getCovariance(), actual.getCovariance());
        assertEquals(expected.getChiSq(), actual.getChiSq(), 0.0);
    }

    /**
     * Creates standard deviations for the provided number of samples.
     *
     * @param length number of samples.
     * @return standard deviations.
     */
    private static double[] deviations(final int length) {
        final var deviations = new double[length];
        Arrays.fill(deviations, STANDARD_DEVIATION);
        return deviations;
    }
}
