/*
 * Copyright (C) 2018 Alberto Irurueta Carro (alberto@irurueta.com)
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

/**
 * Solves a Trilateration problem with an instance of the least squares optimizer.
 */
public class NonLinearLeastSquaresLateration3DSolver extends NonLinearLeastSquaresLaterationSolver<Point3D> {

    /**
     * Constructor.
     */
    public NonLinearLeastSquaresLateration3DSolver() {
        super();
    }

    /**
     * Constructor.
     *
     * @param positions known positions of static nodes.
     * @param distances euclidean distances from static nodes to mobile node.
     * @throws IllegalArgumentException if either positions or distances are null, don't have the same length or their
     *                                  length is smaller than required (3 for 2D points or 4 for 3D points) or fitter
     *                                  is null.
     */
    public NonLinearLeastSquaresLateration3DSolver(final Point3D[] positions, final double[] distances) {
        super(positions, distances);
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events raised by this instance.
     */
    public NonLinearLeastSquaresLateration3DSolver(final LaterationSolverListener<Point3D> listener) {
        super(listener);
    }

    /**
     * Constructor.
     *
     * @param positions known positions of static nodes.
     * @param distances euclidean distances from static nodes to mobile node.
     * @param listener  listener to be notified of events raised by this instance.
     * @throws IllegalArgumentException if either positions or distances are null, don't have the same length or their
     *                                  length is smaller than required (3 for 2D points or 4 for 3D points) or fitter
     *                                  is null.
     */
    public NonLinearLeastSquaresLateration3DSolver(
            final Point3D[] positions, final double[] distances, final LaterationSolverListener<Point3D> listener) {
        super(positions, distances, listener);
    }

    /**
     * Creates a builder of this solver.
     *
     * @return a new builder.
     */
    public static Builder builder() {
        return new Builder();
    }

    /**
     * Gets spheres defined by provided positions and distances.
     *
     * @return spheres defined by provided positions and distances.
     */
    public Sphere[] getSpheres() {
        if (positions == null) {
            return null;
        }

        return LaterationConversions.toSpheres(positions, distances);
    }

    /**
     * Sets spheres defining positions and Euclidean distances.
     *
     * @param spheres spheres defining positions and distances.
     * @throws IllegalArgumentException if spheres is null or length of array of spheres
     *                                  is less than 2.
     * @throws LockedException          if instance is busy solving the lateration problem.
     */
    public void setSpheres(final Sphere[] spheres) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetSpheres(spheres);
    }

    /**
     * Sets spheres defining positions and Euclidean distances along with the standard
     * deviations of provided spheres radii.
     *
     * @param spheres                  spheres defining positions and distances.
     * @param radiusStandardDeviations standard deviations of circles radii.
     * @throws IllegalArgumentException if spheres is null, length of arrays is less than
     *                                  2 or don't have the same length.
     * @throws LockedException          if instance is busy solving the lateration problem.
     */
    public void setSpheresAndStandardDeviations(final Sphere[] spheres, final double[] radiusStandardDeviations)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetSpheresAndStandardDeviations(spheres, radiusStandardDeviations);
    }

    /**
     * Gets number of dimensions of provided points.
     *
     * @return always returns 3 dimensions.
     */
    @Override
    public int getNumberOfDimensions() {
        return Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH;
    }

    /**
     * Minimum required number of positions and distances.
     * At least 4 positions and distances will be required to solve a 3D problem.
     *
     * @return minimum required number of positions and distances.
     */
    @Override
    public int getMinRequiredPositionsAndDistances() {
        return Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH + 1;
    }

    /**
     * Gets estimated position.
     *
     * @return estimated position.
     */
    @Override
    public Point3D getEstimatedPosition() {
        return buildEstimatedPosition(InhomogeneousPoint3D::new);
    }

    /**
     * Internally sets spheres defining positions and Euclidean distances.
     *
     * @param spheres spheres defining positions and distances.
     * @throws IllegalArgumentException if spheres is null or length of array of spheres
     *                                  is less than 2.
     */
    public void internalSetSpheres(final Sphere[] spheres) {
        LaterationConversions.checkShapes(spheres, getMinRequiredPositionsAndDistances());

        final var positions = LaterationConversions.centers(spheres);
        final var distances = LaterationConversions.radii(spheres);

        internalSetPositionsAndDistances(positions, distances);
    }

    /**
     * Internally sets spheres defining positions and Euclidean distances along with the standard
     * deviations of provided spheres radii.
     *
     * @param spheres                  spheres defining positions and distances.
     * @param radiusStandardDeviations standard deviations of circles radii.
     * @throws IllegalArgumentException if spheres is null, length of arrays is less than
     *                                  2 or don't have the same length.
     */
    private void internalSetSpheresAndStandardDeviations(
            final Sphere[] spheres, final double[] radiusStandardDeviations) {
        LaterationConversions.checkShapesAndStandardDeviations(
                spheres, radiusStandardDeviations, getMinRequiredPositionsAndDistances());

        final var positions = LaterationConversions.centers(spheres);
        final var distances = LaterationConversions.radii(spheres);

        internalSetPositionsDistancesAndStandardDeviations(positions, distances, radiusStandardDeviations);
    }

    /**
     * Builder of {@link NonLinearLeastSquaresLateration3DSolver}.
     */
    public static final class Builder extends
            NonLinearLeastSquaresLaterationSolver.Builder<Point3D, NonLinearLeastSquaresLateration3DSolver, Builder> {

        /**
         * Constructor.
         */
        private Builder() {
        }

        /**
         * Sets spheres defining positions and Euclidean distances.
         * The last call setting spheres or positions and distances wins.
         *
         * @param spheres spheres defining positions and distances.
         * @return this builder.
         */
        public Builder spheres(final Sphere[] spheres) {
            return samples(
                    solver -> solver.setSpheres(spheres),
                    deviations -> solver -> solver.setSpheresAndStandardDeviations(spheres, deviations));
        }

        /**
         * Gets this builder.
         *
         * @return this builder.
         */
        @Override
        Builder self() {
            return this;
        }

        /**
         * Creates a solver with default settings.
         *
         * @return a new solver.
         */
        @Override
        NonLinearLeastSquaresLateration3DSolver create() {
            return new NonLinearLeastSquaresLateration3DSolver();
        }
    }
}
