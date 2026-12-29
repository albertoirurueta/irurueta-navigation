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
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests of the builder of {@link InhomogeneousLinearLeastSquaresLateration2DSolver}.
 */
@ExtendWith(MockitoExtension.class)
class InhomogeneousLinearLeastSquaresLateration2DSolverBuilderTest {

    /**
     * Number of samples which is not enough to solve the problem.
     */
    private static final int TOO_FEW = 1;

    /**
     * Tolerance to compare estimated positions.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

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
        assertEquivalent(new InhomogeneousLinearLeastSquaresLateration2DSolver(), InhomogeneousLinearLeastSquaresLateration2DSolver.builder().build());
    }

    /**
     * Positions and distances reach their getters.
     */
    @Test
    void positionsAndDistances_whenValid_gettersReturnSameValues() {
        final var positions = positions();
        final var distances = distances(positions);

        final var solver = InhomogeneousLinearLeastSquaresLateration2DSolver.builder().positionsAndDistances(positions, distances).build();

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

        final var solver = InhomogeneousLinearLeastSquaresLateration2DSolver.builder().circles(circles(positions, distances)).build();

        assertSamples(positions, distances, solver);
    }

    /**
     * The listener reaches its getter.
     */
    @Test
    void listener_whenValid_getListenerReturnsSameValue() {
        assertSame(listener, InhomogeneousLinearLeastSquaresLateration2DSolver.builder().listener(listener).build().getListener());
    }

    /**
     * A null listener replaces a previously given one.
     */
    @Test
    void listener_whenNull_getListenerReturnsNull() {
        assertNull(InhomogeneousLinearLeastSquaresLateration2DSolver.builder().listener(listener).listener(null).build().getListener());
    }

    /**
     * Null positions are rejected.
     */
    @Test
    void build_whenPositionsAreNull_throwsIllegalArgumentException() {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = InhomogeneousLinearLeastSquaresLateration2DSolver.builder().positionsAndDistances(null, distances);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Null distances are rejected.
     */
    @Test
    void build_whenDistancesAreNull_throwsIllegalArgumentException() {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = InhomogeneousLinearLeastSquaresLateration2DSolver.builder().positionsAndDistances(positions, null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Different lengths are rejected.
     */
    @Test
    void build_whenLengthsDiffer_throwsIllegalArgumentException() {
        final var positions = positions();

        final var builder = InhomogeneousLinearLeastSquaresLateration2DSolver.builder().positionsAndDistances(positions, new double[positions.length + 1]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Too few positions are rejected.
     */
    @Test
    void build_whenTooFewPositions_throwsIllegalArgumentException() {
        final var builder = InhomogeneousLinearLeastSquaresLateration2DSolver.builder().positionsAndDistances(new Point2D[TOO_FEW], new double[TOO_FEW]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Null circles are rejected.
     */
    @Test
    void build_whenCirclesAreNull_throwsIllegalArgumentException() {
        final var builder = InhomogeneousLinearLeastSquaresLateration2DSolver.builder().circles(null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Too few circles are rejected.
     */
    @Test
    void build_whenTooFewCircles_throwsIllegalArgumentException() {
        final var builder = InhomogeneousLinearLeastSquaresLateration2DSolver.builder().circles(new Circle[TOO_FEW]);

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

        final var solver = InhomogeneousLinearLeastSquaresLateration2DSolver.builder()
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

        final var solver = InhomogeneousLinearLeastSquaresLateration2DSolver.builder()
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

        final var solver1 = InhomogeneousLinearLeastSquaresLateration2DSolver.builder()
                .positionsAndDistances(positions, distances)
                .listener(listener)
                .build();
        final var solver2 = InhomogeneousLinearLeastSquaresLateration2DSolver.builder()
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
        final var builder = InhomogeneousLinearLeastSquaresLateration2DSolver.builder().listener(listener);

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * A built solver solves the lateration problem.
     */
    @Test
    void build_whenValidSamples_solverEstimatesPosition() throws LaterationException, NotReadyException, LockedException {
        final var positions = positions();

        final var solver = InhomogeneousLinearLeastSquaresLateration2DSolver.builder().positionsAndDistances(positions, distances(positions)).build();
        solver.solve();

        assertEquals(0.0, solver.getEstimatedPosition().distanceTo(new InhomogeneousPoint2D(3.0, 4.0)), ABSOLUTE_ERROR);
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
            final Point2D[] positions, final double[] distances, final InhomogeneousLinearLeastSquaresLateration2DSolver solver) {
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
            final InhomogeneousLinearLeastSquaresLateration2DSolver expected, final InhomogeneousLinearLeastSquaresLateration2DSolver actual) {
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
    }
}
