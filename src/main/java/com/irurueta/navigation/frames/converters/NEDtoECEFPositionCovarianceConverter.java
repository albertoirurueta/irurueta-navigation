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
package com.irurueta.navigation.frames.converters;

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.navigation.frames.CoordinateTransformation;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;

/**
 * Converts a curvilinear (geodetic) position and its covariance to a cartesian position and its covariance,
 * resolving axes from NED to ECEF.
 * <p>
 * Latitude and longitude are expressed in radians (rad), height and cartesian coordinates in meters (m), and
 * covariances are 3x3 matrices expressed in square meters (m&sup2;). The covariance of the source is resolved in the
 * local NED (north, east, down) axes at the source position, and the covariance of the destination in ECEF
 * (x, y, z) axes. The WGS84 ellipsoid is used.
 * <p>
 * The covariance is rotated as {@code Ce = C Cn C'}, where {@code C} is the NED to ECEF rotation matrix, which is the
 * transpose of the matrix of equation (2.150) of Groves, P. D., "Principles of GNSS, Inertial, and Multi-sensor
 * Integrated Navigation Systems, Second Edition", 2013. The result is exactly symmetric.
 */
public class NEDtoECEFPositionCovarianceConverter {

    /**
     * Number of rows and columns of a position covariance.
     */
    private static final int SIZE = 3;

    /**
     * Converts a position and its covariance, resolving axes from NED to ECEF.
     *
     * @param source                source position resolved on NED frame.
     * @param sourceCovariance      3x3 covariance of the source position in NED axes (m&sup2;).
     * @param destination           instance where the position resolved on ECEF frame will be stored.
     * @param destinationCovariance instance where the covariance in ECEF axes (m&sup2;) will be stored. It is resized
     *                              if needed and can be the source covariance.
     * @throws IllegalArgumentException if the covariance is not 3x3, or the position is within 43 km of the center of
     *                                  the Earth, or its distance to it is not finite.
     */
    public void convert(final NEDPosition source, final Matrix sourceCovariance, final ECEFPosition destination,
                        final Matrix destinationCovariance) {
        convertNEDtoECEF(source, sourceCovariance, destination, destinationCovariance);
    }

    /**
     * Converts a position and its covariance, resolving axes from NED to ECEF. Nothing is written if an argument is
     * rejected.
     *
     * @param source                source position resolved on NED frame.
     * @param sourceCovariance      3x3 covariance of the source position in NED axes (m&sup2;).
     * @param destination           instance where the position resolved on ECEF frame will be stored.
     * @param destinationCovariance instance where the covariance in ECEF axes (m&sup2;) will be stored. It is resized
     *                              if needed and can be the source covariance.
     * @throws IllegalArgumentException if the covariance is not 3x3, or the position is within
     *                                  {@link ECEFtoNEDPositionConverter#MIN_DISTANCE_TO_EARTH_CENTER} of the center
     *                                  of the Earth, or its distance to it is not finite.
     */
    public static void convertNEDtoECEF(final NEDPosition source, final Matrix sourceCovariance,
                                        final ECEFPosition destination, final Matrix destinationCovariance) {
        checkSize(sourceCovariance);

        final var position = new ECEFPosition();
        NEDtoECEFPositionConverter.convertNEDtoECEF(source, position);
        checkDistanceToEarthCenter(position);

        convertCovarianceNEDtoECEF(source.getLatitude(), source.getLongitude(), sourceCovariance,
                destinationCovariance);
        destination.copyFrom(position);
    }

    /**
     * Rotates only a covariance, from the NED axes at the given latitude and longitude to ECEF axes.
     *
     * @param latitude    latitude of the NED axes expressed in radians (rad).
     * @param longitude   longitude of the NED axes expressed in radians (rad).
     * @param source      3x3 covariance in NED axes (m&sup2;).
     * @param destination instance where the covariance in ECEF axes (m&sup2;) will be stored. It is resized if needed
     *                    and can be the source covariance.
     * @throws IllegalArgumentException if the source covariance is not 3x3.
     */
    public static void convertCovarianceNEDtoECEF(final double latitude, final double longitude, final Matrix source,
                                                  final Matrix destination) {
        checkSize(source);
        rotate(CoordinateTransformation.nedToEcefMatrix(latitude, longitude), source, destination);
    }

    /**
     * Checks that a covariance has the size of a position covariance.
     *
     * @param covariance covariance to be checked.
     * @throws IllegalArgumentException if the covariance is not 3x3.
     */
    static void checkSize(final Matrix covariance) {
        if (covariance.getRows() != SIZE || covariance.getColumns() != SIZE) {
            throw new IllegalArgumentException("covariance must be 3x3");
        }
    }

    /**
     * Checks that a position is far enough from the center of the Earth to have meaningful NED axes, and that its
     * distance to the center is finite. Coordinates above about 1e154 m are finite, but their distance overflows and
     * they cannot be converted.
     *
     * @param position position to be checked.
     * @throws IllegalArgumentException if the distance to the center of the Earth is not finite or is smaller than
     *                                  {@link ECEFtoNEDPositionConverter#MIN_DISTANCE_TO_EARTH_CENTER}.
     */
    static void checkDistanceToEarthCenter(final ECEFPosition position) {
        final var norm = position.getNorm();
        if (!Double.isFinite(norm) || norm < ECEFtoNEDPositionConverter.MIN_DISTANCE_TO_EARTH_CENTER) {
            throw new IllegalArgumentException(
                    "distance of the position to the center of the Earth must be finite and at least 43 km");
        }
    }

    /**
     * Computes {@code R S R'} and symmetrizes it.
     *
     * @param rotation    3x3 rotation matrix.
     * @param source      3x3 covariance matrix.
     * @param destination instance where the rotated covariance will be stored. It is resized if needed and can be the
     *                    source covariance.
     * @throws IllegalStateException if the sizes of the matrices do not match, which the callers rule out.
     */
    static void rotate(final Matrix rotation, final Matrix source, final Matrix destination) {
        try {
            final var rotated = rotation.multiplyAndReturnNew(source)
                    .multiplyAndReturnNew(rotation.transposeAndReturnNew());
            rotated.symmetrize();
            destination.copyFrom(rotated);
        } catch (final WrongSizeException e) {
            throw new IllegalStateException(e);
        }
    }
}
