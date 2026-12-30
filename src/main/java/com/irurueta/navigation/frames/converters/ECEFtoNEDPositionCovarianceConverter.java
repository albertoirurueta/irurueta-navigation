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
import com.irurueta.navigation.frames.CoordinateTransformation;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;

/**
 * Converts a cartesian position and its covariance to a curvilinear (geodetic) position and its covariance,
 * resolving axes from ECEF to NED.
 * <p>
 * Cartesian coordinates and height are expressed in meters (m), latitude and longitude in radians (rad), and
 * covariances are 3x3 matrices expressed in square meters (m&sup2;). The covariance of the source is resolved in
 * ECEF (x, y, z) axes, and the covariance of the destination in the local NED (north, east, down) axes at the
 * converted position. The WGS84 ellipsoid is used.
 * <p>
 * The covariance is rotated as {@code Cn = C Ce C'}, where {@code C} is the ECEF to NED rotation matrix of equation
 * (2.150) of Groves, P. D., "Principles of GNSS, Inertial, and Multi-sensor Integrated Navigation Systems, Second
 * Edition", 2013. The result is exactly symmetric.
 * <p>
 * At a pole the north and east directions are not defined by the position: the NED axes are those of the longitude
 * obtained in the conversion.
 */
public class ECEFtoNEDPositionCovarianceConverter {

    /**
     * Converts a position and its covariance, resolving axes from ECEF to NED.
     *
     * @param source                source position resolved on ECEF frame.
     * @param sourceCovariance      3x3 covariance of the source position in ECEF axes (m&sup2;).
     * @param destination           instance where the position resolved on NED frame will be stored.
     * @param destinationCovariance instance where the covariance in NED axes (m&sup2;) will be stored. It is resized
     *                              if needed and can be the source covariance.
     * @throws IllegalArgumentException if the covariance is not 3x3, or the position is within 43 km of the center of
     *                                  the Earth, or its distance to it is not finite.
     */
    public void convert(final ECEFPosition source, final Matrix sourceCovariance, final NEDPosition destination,
                        final Matrix destinationCovariance) {
        convertECEFtoNED(source, sourceCovariance, destination, destinationCovariance);
    }

    /**
     * Converts a position and its covariance, resolving axes from ECEF to NED. Nothing is written if an argument is
     * rejected.
     *
     * @param source                source position resolved on ECEF frame.
     * @param sourceCovariance      3x3 covariance of the source position in ECEF axes (m&sup2;).
     * @param destination           instance where the position resolved on NED frame will be stored.
     * @param destinationCovariance instance where the covariance in NED axes (m&sup2;) will be stored. It is resized
     *                              if needed and can be the source covariance.
     * @throws IllegalArgumentException if the covariance is not 3x3, or the position is within
     *                                  {@link ECEFtoNEDPositionConverter#MIN_DISTANCE_TO_EARTH_CENTER} of the center
     *                                  of the Earth, or its distance to it is not finite.
     */
    public static void convertECEFtoNED(final ECEFPosition source, final Matrix sourceCovariance,
                                        final NEDPosition destination, final Matrix destinationCovariance) {
        NEDtoECEFPositionCovarianceConverter.checkSize(sourceCovariance);
        NEDtoECEFPositionCovarianceConverter.checkDistanceToEarthCenter(source);

        ECEFtoNEDPositionConverter.convertECEFtoNED(source, destination);
        convertCovarianceECEFtoNED(destination.getLatitude(), destination.getLongitude(), sourceCovariance,
                destinationCovariance);
    }

    /**
     * Rotates only a covariance, from ECEF axes to the NED axes at the given latitude and longitude.
     *
     * @param latitude    latitude of the NED axes expressed in radians (rad).
     * @param longitude   longitude of the NED axes expressed in radians (rad).
     * @param source      3x3 covariance in ECEF axes (m&sup2;).
     * @param destination instance where the covariance in NED axes (m&sup2;) will be stored. It is resized if needed
     *                    and can be the source covariance.
     * @throws IllegalArgumentException if the source covariance is not 3x3.
     */
    public static void convertCovarianceECEFtoNED(final double latitude, final double longitude, final Matrix source,
                                                  final Matrix destination) {
        NEDtoECEFPositionCovarianceConverter.checkSize(source);
        NEDtoECEFPositionCovarianceConverter.rotate(CoordinateTransformation.ecefToNedMatrix(latitude, longitude),
                source, destination);
    }
}
