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
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests of the builder of {@link InhomogeneousLinearLeastSquaresLateration3DSolver}.
 */
@ExtendWith(MockitoExtension.class)
class InhomogeneousLinearLeastSquaresLateration3DSolverBuilderTest {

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
    private LaterationSolverListener<Point3D> listener;

    /**
     * An empty builder creates the same solver as the default constructor.
     */
    @Test
    void build_whenNothingSet_returnsSolverEqualToDefaultConstructed() {
        assertEquivalent(new InhomogeneousLinearLeastSquaresLateration3DSolver(), InhomogeneousLinearLeastSquaresLateration3DSolver.builder().build());
    }

    /**
     * Positions and distances reach their getters.
     */
    @Test
    void positionsAndDistances_whenValid_gettersReturnSameValues() {
        final var positions = positions();
        final var distances = distances(positions);

        final var solver = InhomogeneousLinearLeastSquaresLateration3DSolver.builder().positionsAndDistances(positions, distances).build();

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

        final var solver = InhomogeneousLinearLeastSquaresLateration3DSolver.builder().spheres(spheres(positions, distances)).build();

        assertSamples(positions, distances, solver);
    }

    /**
     * The listener reaches its getter.
     */
    @Test
    void listener_whenValid_getListenerReturnsSameValue() {
        assertSame(listener, InhomogeneousLinearLeastSquaresLateration3DSolver.builder().listener(listener).build().getListener());
    }

    /**
     * A null listener replaces a previously given one.
     */
    @Test
    void listener_whenNull_getListenerReturnsNull() {
        assertNull(InhomogeneousLinearLeastSquaresLateration3DSolver.builder().listener(listener).listener(null).build().getListener());
    }

    /**
     * Null positions are rejected.
     */
    @Test
    void build_whenPositionsAreNull_throwsIllegalArgumentException() {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = InhomogeneousLinearLeastSquaresLateration3DSolver.builder().positionsAndDistances(null, distances);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Null distances are rejected.
     */
    @Test
    void build_whenDistancesAreNull_throwsIllegalArgumentException() {
        final var positions = positions();
        final var distances = distances(positions);

        final var builder = InhomogeneousLinearLeastSquaresLateration3DSolver.builder().positionsAndDistances(positions, null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Different lengths are rejected.
     */
    @Test
    void build_whenLengthsDiffer_throwsIllegalArgumentException() {
        final var positions = positions();

        final var builder = InhomogeneousLinearLeastSquaresLateration3DSolver.builder().positionsAndDistances(positions, new double[positions.length + 1]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Too few positions are rejected.
     */
    @Test
    void build_whenTooFewPositions_throwsIllegalArgumentException() {
        final var builder = InhomogeneousLinearLeastSquaresLateration3DSolver.builder().positionsAndDistances(new Point3D[TOO_FEW], new double[TOO_FEW]);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Null spheres are rejected.
     */
    @Test
    void build_whenSpheresAreNull_throwsIllegalArgumentException() {
        final var builder = InhomogeneousLinearLeastSquaresLateration3DSolver.builder().spheres(null);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Too few spheres are rejected.
     */
    @Test
    void build_whenTooFewSpheres_throwsIllegalArgumentException() {
        final var builder = InhomogeneousLinearLeastSquaresLateration3DSolver.builder().spheres(new Sphere[TOO_FEW]);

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

        final var solver = InhomogeneousLinearLeastSquaresLateration3DSolver.builder()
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

        final var solver = InhomogeneousLinearLeastSquaresLateration3DSolver.builder()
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

        final var solver1 = InhomogeneousLinearLeastSquaresLateration3DSolver.builder()
                .positionsAndDistances(positions, distances)
                .listener(listener)
                .build();
        final var solver2 = InhomogeneousLinearLeastSquaresLateration3DSolver.builder()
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
        final var builder = InhomogeneousLinearLeastSquaresLateration3DSolver.builder().listener(listener);

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * A built solver solves the lateration problem.
     */
    @Test
    void build_whenValidSamples_solverEstimatesPosition() throws LaterationException, NotReadyException, LockedException {
        final var positions = positions();

        final var solver = InhomogeneousLinearLeastSquaresLateration3DSolver.builder().positionsAndDistances(positions, distances(positions)).build();
        solver.solve();

        assertEquals(0.0, solver.getEstimatedPosition().distanceTo(new InhomogeneousPoint3D(3.0, 4.0, 5.0)), ABSOLUTE_ERROR);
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
            final Point3D[] positions, final double[] distances, final InhomogeneousLinearLeastSquaresLateration3DSolver solver) {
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
            final InhomogeneousLinearLeastSquaresLateration3DSolver expected, final InhomogeneousLinearLeastSquaresLateration3DSolver actual) {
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
    }
}
