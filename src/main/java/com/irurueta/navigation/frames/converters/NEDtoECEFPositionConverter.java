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

import com.irurueta.navigation.Constants;
import com.irurueta.navigation.frames.ECEFPosition;
import com.irurueta.navigation.frames.NEDPosition;

/**
 * Converts curvilinear (geodetic) position to cartesian position resolving axes from NED to ECEF.
 * <p>
 * Latitude and longitude are expressed in radians (rad). Height and cartesian coordinates are expressed in
 * meters (m). The WGS84 ellipsoid is used.
 * <p>
 * The transverse radius of curvature is obtained with equation (2.105), and the position with equation (2.112) of
 * "Principles of GNSS, Inertial, and Multi-sensor Integrated Navigation Systems, Second Edition".
 * <p>
 * At the poles (latitude &plusmn;PI/2) the resulting x and y coordinates are zero up to rounding errors, whatever
 * the longitude is.
 * <p>
 * Conversions store their result into the provided instance and create no object per call.
 */
public class NEDtoECEFPositionConverter {

    /**
     * The equatorial radius of WGS84 ellipsoid (6378137 m) defining Earth's shape.
     */
    public static final double EARTH_EQUATORIAL_RADIUS_WGS84 = Constants.EARTH_EQUATORIAL_RADIUS_WGS84;

    /**
     * Earth eccentricity as defined on the WGS84 ellipsoid.
     */
    public static final double EARTH_ECCENTRICITY_WGS84 = Constants.EARTH_ECCENTRICITY_WGS84;

    /**
     * Converts curvilinear position to cartesian position resolving axes from NED to ECEF.
     * No object is created.
     *
     * @param source      source position resolved on NED frame, with latitude and longitude expressed in
     *                    radians (rad) and height expressed in meters (m).
     * @param destination instance where position resolved on ECEF frame, expressed in meters (m), will be stored.
     */
    public void convert(final NEDPosition source, final ECEFPosition destination) {
        convertNEDtoECEF(source, destination);
    }

    /**
     * Converts curvilinear position to cartesian position resolving axes from NED to ECEF.
     * No object is created.
     *
     * @param latitude    latitude expressed in radians (rad).
     * @param longitude   longitude expressed in radians (rad).
     * @param height      height expressed in meters (m).
     * @param destination instance where position resolved on ECEF frame, expressed in meters (m), will be stored.
     */
    public void convert(final double latitude, final double longitude, final double height,
                        final ECEFPosition destination) {
        convertNEDtoECEF(latitude, longitude, height, destination);
    }

    /**
     * Converts curvilinear position to cartesian position resolving axes from NED to ECEF.
     * No object is created.
     *
     * @param source      source position resolved on NED frame, with latitude and longitude expressed in
     *                    radians (rad) and height expressed in meters (m).
     * @param destination instance where position resolved on ECEF frame, expressed in meters (m), will be stored.
     */
    public static void convertNEDtoECEF(final NEDPosition source, final ECEFPosition destination) {
        convertNEDtoECEF(source.getLatitude(), source.getLongitude(), source.getHeight(), destination);
    }

    /**
     * Converts curvilinear position to cartesian position resolving axes from NED to ECEF, using equations
     * (2.105) and (2.112). At the poles x and y are zero up to rounding errors, whatever the longitude is.
     * No object is created.
     *
     * @param latitude    latitude expressed in radians (rad).
     * @param longitude   longitude expressed in radians (rad).
     * @param height      height expressed in meters (m).
     * @param destination instance where position resolved on ECEF frame, expressed in meters (m), will be stored.
     */
    @SuppressWarnings("DuplicatedCode")
    public static void convertNEDtoECEF(final double latitude, final double longitude, final double height,
                                        final ECEFPosition destination) {
        // Calculate transverse radius of curvature using (2.105)
        final var re = EARTH_EQUATORIAL_RADIUS_WGS84
                / Math.sqrt(1.0 - Math.pow(EARTH_ECCENTRICITY_WGS84 * Math.sin(latitude), 2.0));

        // Convert position using (2.112)
        final var cosLat = Math.cos(latitude);
        final var sinLat = Math.sin(latitude);
        final var cosLong = Math.cos(longitude);
        final var sinLong = Math.sin(longitude);

        final var x = (re + height) * cosLat * cosLong;
        final var y = (re + height) * cosLat * sinLong;
        final var z = ((1.0 - EARTH_ECCENTRICITY_WGS84 * EARTH_ECCENTRICITY_WGS84) * re + height) * sinLat;

        destination.setCoordinates(x, y, z);
    }
}
