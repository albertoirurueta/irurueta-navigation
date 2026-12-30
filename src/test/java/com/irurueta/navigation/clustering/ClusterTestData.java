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
package com.irurueta.navigation.clustering;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.navigation.frames.CoordinateTransformation;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.frames.converters.ECEFtoNEDPositionConverter;
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter;
import com.irurueta.statistics.InvalidCovarianceMatrixException;
import com.irurueta.statistics.MultivariateGaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;

/**
 * Seeded generators of positions for the tests of clustering. Offsets from a center are straight lines in its NED axes,
 * so they can be used at the &plusmn;180&deg; meridian and at the poles.
 */
final class ClusterTestData {

    /**
     * Number of components of a position.
     */
    private static final int COMPONENTS = 3;

    /**
     * Prevents instantiation.
     */
    private ClusterTestData() {
    }

    /**
     * Creates a position from angles in degrees.
     *
     * @param latitude  latitude, in degrees.
     * @param longitude longitude, in degrees.
     * @param height    height, in meters.
     * @return a new position.
     */
    static NEDPosition degrees(final double latitude, final double longitude, final double height) {
        return new NEDPosition(Math.toRadians(latitude), Math.toRadians(longitude), height);
    }

    /**
     * Creates the covariance of independent north, east and down errors.
     *
     * @param north north standard deviation, in meters.
     * @param east  east standard deviation, in meters.
     * @param down  down standard deviation, in meters.
     * @return a new 3x3 matrix, in square meters.
     */
    static Matrix covariance(final double north, final double east, final double down) {
        return Matrix.diagonal(new double[]{north * north, east * east, down * down});
    }

    /**
     * Generates a Gaussian cluster of positions.
     *
     * @param center     center of the cluster.
     * @param count      number of positions.
     * @param covariance covariance in the NED axes at the center, in square meters.
     * @param seed       seed of the random generator.
     * @return the positions.
     * @throws AlgebraException                 if the covariance cannot be decomposed.
     * @throws InvalidCovarianceMatrixException if the covariance is not valid.
     */
    static List<NEDPosition> gaussianCluster(final NEDPosition center, final int count, final Matrix covariance,
                                             final long seed)
            throws AlgebraException, InvalidCovarianceMatrixException {
        final var randomizer = new MultivariateGaussianRandomizer(new Random(seed), new double[COMPONENTS],
                covariance);
        final var offset = new double[COMPONENTS];
        final var result = new ArrayList<NEDPosition>(count);
        for (var i = 0; i < count; i++) {
            randomizer.next(offset);
            result.add(offset(center, offset[0], offset[1], offset[2]));
        }
        return result;
    }

    /**
     * Generates positions uniformly distributed in a box centered at a position and aligned with its NED axes.
     *
     * @param center     center of the box.
     * @param count      number of positions.
     * @param halfSide   half of the north and east sides of the box, in meters.
     * @param halfHeight half of the down side of the box, in meters.
     * @param seed       seed of the random generator.
     * @return the positions.
     */
    static List<NEDPosition> uniformNoise(final NEDPosition center, final int count, final double halfSide,
                                          final double halfHeight, final long seed) {
        final var randomizer = new UniformRandomizer(new Random(seed));
        final var result = new ArrayList<NEDPosition>(count);
        for (var i = 0; i < count; i++) {
            result.add(offset(center, randomizer.nextDouble(-halfSide, halfSide),
                    randomizer.nextDouble(-halfSide, halfSide), randomizer.nextDouble(-halfHeight, halfHeight)));
        }
        return result;
    }

    /**
     * Moves a position by a straight line expressed in its NED axes.
     *
     * @param center position to be moved.
     * @param north  north offset, in meters.
     * @param east   east offset, in meters.
     * @param down   down offset, in meters.
     * @return a new position.
     */
    static NEDPosition offset(final NEDPosition center, final double north, final double east, final double down) {
        final var ecefCenter = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(center, ecefCenter);
        // the transpose of this rotation takes NED offsets into ECEF ones
        final var rotation = CoordinateTransformation.ecefToNedMatrix(center.getLatitude(), center.getLongitude());
        final var offset = new double[]{north, east, down};
        final var coordinates = ecefCenter.asArray();
        for (var i = 0; i < COMPONENTS; i++) {
            for (var j = 0; j < COMPONENTS; j++) {
                coordinates[i] += rotation.getElementAt(j, i) * offset[j];
            }
        }
        final var result = new NEDPosition();
        ECEFtoNEDPositionConverter.convertECEFtoNED(
                new ECEFPosition(coordinates[0], coordinates[1], coordinates[2]), result);
        return result;
    }

    /**
     * Shuffles a list.
     *
     * @param <T>      type of the elements.
     * @param elements elements, which are not modified.
     * @param seed     seed of the random generator.
     * @return a new shuffled list.
     */
    static <T> List<T> shuffled(final List<T> elements, final long seed) {
        final var result = new ArrayList<>(elements);
        Collections.shuffle(result, new Random(seed));
        return result;
    }
}
