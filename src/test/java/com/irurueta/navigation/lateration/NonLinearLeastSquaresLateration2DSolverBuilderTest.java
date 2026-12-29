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

import com.irurueta.geometry.Circle;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.NotReadyException;
import java.util.Arrays;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests of the builder of {@link NonLinearLeastSquaresLateration2DSolver}.
 */
@ExtendWith(MockitoExtension.class)
class NonLinearLeastSquaresLateration2DSolverBuilderTest {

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
    private LaterationSolverListener<Point2D> listener;

    /**
     * An empty builder creates the same solver as the default constructor.
     */
    @Test
    void build_whenNothingSet_returnsSolverEqualToDefaultConstructed() {
        assertEquivalent(new NonLinearLeastSquaresLateration2DSolver(), NonLinearLeastSquaresLateration2DSolver.builder().build());
    }

    /**
     * Positions and distances reach their getters.
     */
    @Test
    void positionsAndDistances_whenValid_gettersReturnSameValues() {
        final var positions = positions();
        final var distances = distances(positions);

        final var solver = NonLinearLeastSquaresLateration2DSolver.builder().positionsAndDistances(positions, distances).build();

        assertSame(positions, solver.getPositions());
        assertSame(distances, solver.getDistances());
        assertTrue(solver.isReady());
    }

    /**
     * Circles reach the solver as positions and distances.
     */
    @Test
    void circles_whenValid_gettersReturnTheirCentersAndRadii() {
        final var positions = positions();
        final var distances = distances(positions);

        final var solver = NonLinearLeastSquaresLateration2DSolver.builder().circles(circles(positions, distances)).build();

        assertSamples(positions, distances, solver);
    }

    /**
     * The listener reaches its getter.
     */
    @Test
    void listener_whenValid_getListenerReturnsSameValue() {
        assertSame(listener, NonLinearLeastSquaresLateration2DSolver.builder().listener(listener).build().getListener());
    }

    /**
     * A null listener replaces a previously given one.
     */
    @Test
    void listener_whenNull_getListenerReturnsNull() {
        assertNull(NonLinearLeastSquaresLateration2DSolver.builder().listener(listener).listener(null).build().getListener());
    }

    /**
     * Null positions are rejected.
     */
    @Test
    void build_whenPositionsAreNull_throwsIllegalArgumentException() {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = NonLinearLeastSquaresLateration2DSolver.builder().positionsAndDistances(null, distances);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Null distances are rejected.
     */
    @Test
    void build_whenDistancesAreNull_throwsIllegalArgumentException() {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = NonLinearLeastSquaresLateration2DSolver.builder().positionsAndDistances(positions, null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Different lengths are rejected.
     */
    @Test
    void build_whenLengthsDiffer_throwsIllegalArgumentException() {
        final var positions = positions();

        final var builder = NonLinearLeastSquaresLateration2DSolver.builder().positionsAndDistances(positions, new double[positions.length + 1]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Too few positions are rejected.
     */
    @Test
    void build_whenTooFewPositions_throwsIllegalArgumentException() {
        final var builder = NonLinearLeastSquaresLateration2DSolver.builder().positionsAndDistances(new Point2D[TOO_FEW], new double[TOO_FEW]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Null circles are rejected.
     */
    @Test
    void build_whenCirclesAreNull_throwsIllegalArgumentException() {
        final var builder = NonLinearLeastSquaresLateration2DSolver.builder().circles(null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Too few circles are rejected.
     */
    @Test
    void build_whenTooFewCircles_throwsIllegalArgumentException() {
        final var builder = NonLinearLeastSquaresLateration2DSolver.builder().circles(new Circle[TOO_FEW]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * The last call wins when circles are given after positions and distances.
     */
    @Test
    void circles_whenCalledAfterPositionsAndDistances_replacesThem() {
        final var positions = positions();
        final var distances = distances(positions);
        final var others = otherPositions();

        final var solver = NonLinearLeastSquaresLateration2DSolver.builder()
                .positionsAndDistances(others, distances(others))
                .circles(circles(positions, distances))
                .build();

        assertSamples(positions, distances, solver);
    }

    /**
     * The last call wins when positions and distances are given after circles.
     */
    @Test
    void positionsAndDistances_whenCalledAfterCircles_replacesThem() {
        final var positions = positions();
        final var distances = distances(positions);
        final var others = otherPositions();

        final var solver = NonLinearLeastSquaresLateration2DSolver.builder()
                .circles(circles(others, distances(others)))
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

        final var solver1 = NonLinearLeastSquaresLateration2DSolver.builder()
                .positionsAndDistances(positions, distances)
                .listener(listener)
                .build();
        final var solver2 = NonLinearLeastSquaresLateration2DSolver.builder()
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
        final var builder = NonLinearLeastSquaresLateration2DSolver.builder().listener(listener);

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * A built solver solves the lateration problem.
     */
    @Test
    void build_whenValidSamples_solverEstimatesPosition() throws LaterationException, NotReadyException, LockedException {
        final var positions = positions();

        final var solver = NonLinearLeastSquaresLateration2DSolver.builder().positionsAndDistances(positions, distances(positions)).build();
        solver.solve();

        assertEquals(0.0, solver.getEstimatedPosition().distanceTo(new InhomogeneousPoint2D(3.0, 4.0)), ABSOLUTE_ERROR);
    }

    /**
     * Standard deviations reach the solver when given before the samples.
     */
    @Test
    void distanceStandardDeviations_whenGivenBeforePositionsAndDistances_getterReturnsSameValue() {
        final var positions = positions();
        final var distances = distances(positions);
        final var deviations = deviations(positions.length);

        final var solver = NonLinearLeastSquaresLateration2DSolver.builder()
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

        final var solver = NonLinearLeastSquaresLateration2DSolver.builder()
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
    void distanceStandardDeviations_whenGivenBeforeCircles_getterReturnsSameValue() {
        final var positions = positions();
        final var distances = distances(positions);
        final var deviations = deviations(positions.length);

        final var solver = NonLinearLeastSquaresLateration2DSolver.builder()
                .distanceStandardDeviations(deviations)
                .circles(circles(positions, distances))
                .build();

        assertSame(deviations, solver.getDistanceStandardDeviations());
        assertSamples(positions, distances, solver);
    }

    /**
     * Standard deviations reach the solver when given after the samples.
     */
    @Test
    void distanceStandardDeviations_whenGivenAfterCircles_getterReturnsSameValue() {
        final var positions = positions();
        final var distances = distances(positions);
        final var deviations = deviations(positions.length);

        final var solver = NonLinearLeastSquaresLateration2DSolver.builder()
                .circles(circles(positions, distances))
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
        Arrays.fill(expected, NonLinearLeastSquaresLateration2DSolver.DEFAULT_DISTANCE_STANDARD_DEVIATION);

        final var solver = NonLinearLeastSquaresLateration2DSolver.builder().positionsAndDistances(positions, distances).build();

        assertArrayEquals(expected, solver.getDistanceStandardDeviations());
    }

    /**
     * Standard deviations with a wrong length are rejected.
     */
    @Test
    void build_whenStandardDeviationsHaveWrongLength_throwsIllegalArgumentException() {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = NonLinearLeastSquaresLateration2DSolver.builder()
                .positionsAndDistances(positions, distances)
                .distanceStandardDeviations(new double[positions.length + 1]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Standard deviations with a wrong length for the circles are rejected.
     */
    @Test
    void build_whenStandardDeviationsHaveWrongLengthForCircles_throwsIllegalArgumentException() {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = NonLinearLeastSquaresLateration2DSolver.builder()
                .circles(circles(positions, distances))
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

        final var builder = NonLinearLeastSquaresLateration2DSolver.builder()
                .positionsAndDistances(positions, distances)
                .distanceStandardDeviations(null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Explicitly null standard deviations are rejected with circles.
     */
    @Test
    void build_whenStandardDeviationsAreNullForCircles_throwsIllegalArgumentException() {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = NonLinearLeastSquaresLateration2DSolver.builder()
                .circles(circles(positions, distances))
                .distanceStandardDeviations(null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Standard deviations cannot be set without samples.
     */
    @Test
    void build_whenStandardDeviationsWithoutSamples_throwsIllegalArgumentException() {

        final var builder = NonLinearLeastSquaresLateration2DSolver.builder()
                .distanceStandardDeviations(new double[TOO_FEW]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * The last samples are the ones combined with the standard deviations.
     */
    @Test
    void positionsAndDistances_whenCalledAfterCirclesWithStandardDeviations_replacesThem() {
        final var positions = positions();
        final var distances = distances(positions);
        final var others = otherPositions();
        final var deviations = deviations(positions.length);

        final var solver = NonLinearLeastSquaresLateration2DSolver.builder()
                .circles(circles(others, distances(others)))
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
        final var initialPosition = new InhomogeneousPoint2D();

        final var solver = NonLinearLeastSquaresLateration2DSolver.builder().initialPosition(initialPosition).build();

        assertSame(initialPosition, solver.getInitialPosition());
    }

    /**
     * A null initial position replaces a previously given one.
     */
    @Test
    void initialPosition_whenNull_getInitialPositionReturnsNull() {
        final var solver = NonLinearLeastSquaresLateration2DSolver.builder()
                .initialPosition(new InhomogeneousPoint2D())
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
        final var initialPosition = new InhomogeneousPoint2D();

        final var solver1 = NonLinearLeastSquaresLateration2DSolver.builder()
                .positionsAndDistances(positions, distances)
                .distanceStandardDeviations(deviations)
                .initialPosition(initialPosition)
                .listener(listener)
                .build();
        final var solver2 = NonLinearLeastSquaresLateration2DSolver.builder()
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
    private static Point2D[] positions() {
        return new Point2D[]{
                new InhomogeneousPoint2D(0.0, 0.0),
                new InhomogeneousPoint2D(10.0, 0.0),
                new InhomogeneousPoint2D(0.0, 10.0),
                new InhomogeneousPoint2D(7.0, 8.0)
        };
    }

    /**
     * Creates positions different from the ones returned by {@link #positions()}.
     *
     * @return other positions.
     */
    private static Point2D[] otherPositions() {
        return new Point2D[]{
                new InhomogeneousPoint2D(1.0, 1.0),
                new InhomogeneousPoint2D(11.0, 2.0),
                new InhomogeneousPoint2D(2.0, 12.0),
                new InhomogeneousPoint2D(8.0, 9.0)
        };
    }

    /**
     * Computes the distances from the provided positions to the true position.
     *
     * @param positions known positions.
     * @return distances.
     */
    private static double[] distances(final Point2D[] positions) {
        final var target = new InhomogeneousPoint2D(3.0, 4.0);
        final var distances = new double[positions.length];
        for (var i = 0; i < positions.length; i++) {
            distances[i] = positions[i].distanceTo(target);
        }
        return distances;
    }

    /**
     * Creates circles with the provided centers and radii.
     *
     * @param positions centers.
     * @param distances radii.
     * @return circles.
     */
    private static Circle[] circles(final Point2D[] positions, final double[] distances) {
        final var circles = new Circle[positions.length];
        for (var i = 0; i < positions.length; i++) {
            circles[i] = new Circle(positions[i], distances[i]);
        }
        return circles;
    }

    /**
     * Checks that the solver contains the provided positions and distances.
     *
     * @param positions expected positions.
     * @param distances expected distances.
     * @param solver    solver to be checked.
     */
    private static void assertSamples(
            final Point2D[] positions, final double[] distances, final NonLinearLeastSquaresLateration2DSolver solver) {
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
            final NonLinearLeastSquaresLateration2DSolver expected, final NonLinearLeastSquaresLateration2DSolver actual) {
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
        assertEquals(expected.getCircles() == null, actual.getCircles() == null);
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
