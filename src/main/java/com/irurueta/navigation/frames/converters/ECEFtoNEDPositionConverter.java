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
 * Converts cartesian position to curvilinear (geodetic) position resolving axes from ECEF to NED.
 * <p>
 * Cartesian coordinates and height are expressed in meters (m). Latitude and longitude are expressed in radians
 * (rad). The WGS84 ellipsoid is used.
 * <p>
 * The longitude is obtained with equation (2.113), and latitude and height with the Borkowski closed-form exact
 * solution of equations (C.29) to (C.38) of "Principles of GNSS, Inertial, and Multi-sensor Integrated Navigation
 * Systems, Second Edition".
 * <p>
 * Behaviour at the poles: on the polar axis (x = y = 0) the latitude is &plusmn;PI/2 (with the sign of z), the
 * height is measured along the axis, and the longitude is arbitrary but finite ({@code Math.atan2(y, x)}). The
 * center of the Earth is resolved as a point of the polar axis. Close to the axis, but not on it, cancellation
 * reduces accuracy: within about 1 m of it the horizontal position error can reach about 15 cm near the surface of
 * the Earth, and more at larger heights (about 0.5 m at 20000 km).
 * <p>
 * Limits of the solution: the closed form is not valid deep inside the Earth. Within about 43 km of its center,
 * other than on the polar axis, the resulting latitude and height can be NaN.
 * <p>
 * Conversions store their result into the provided instance and create no object per call.
 */
public class ECEFtoNEDPositionConverter {

    /**
     * The equatorial radius of WGS84 ellipsoid (6378137 m) defining Earth's shape.
     */
    public static final double EARTH_EQUATORIAL_RADIUS_WGS84 = Constants.EARTH_EQUATORIAL_RADIUS_WGS84;

    /**
     * Earth eccentricity as defined on the WGS84 ellipsoid.
     */
    public static final double EARTH_ECCENTRICITY_WGS84 = Constants.EARTH_ECCENTRICITY_WGS84;

    /**
     * Minimum distance to the center of the Earth, expressed in meters (m), of ECEF positions and centroids. Within
     * about 43 km of the center, latitude and height obtained from ECEF coordinates can be NaN, and exactly at the
     * center they are finite but meaningless.
     */
    public static final double MIN_DISTANCE_TO_EARTH_CENTER = 43000.0;

    /**
     * Distance to the polar axis, expressed in meters (m), below which a point is considered to be on the axis.
     * It is far smaller than any meaningful distance, and prevents overflows in equations (C.29) to (C.38).
     */
    private static final double POLAR_AXIS_THRESHOLD = 1e-30;

    /**
     * Converts cartesian position to curvilinear position resolving axes from ECEF to NED.
     * No object is created.
     *
     * @param source      source position resolved on ECEF frame, expressed in meters (m).
     * @param destination instance where position resolved on NED frame will be stored, with latitude and
     *                    longitude expressed in radians (rad) and height expressed in meters (m).
     */
    public void convert(final ECEFPosition source, final NEDPosition destination) {
        convertECEFtoNED(source, destination);
    }

    /**
     * Converts cartesian position to curvilinear position resolving axes from ECEF to NED.
     * No object is created.
     *
     * @param x           x cartesian coordinate expressed in meters (m).
     * @param y           y cartesian coordinate expressed in meters (m).
     * @param z           z cartesian coordinate expressed in meters (m).
     * @param destination instance where position resolved on NED frame will be stored, with latitude and
     *                    longitude expressed in radians (rad) and height expressed in meters (m).
     */
    public void convert(final double x, final double y, final double z, final NEDPosition destination) {
        convertECEFtoNED(x, y, z, destination);
    }

    /**
     * Converts cartesian position to curvilinear position resolving axes from ECEF to NED.
     * No object is created.
     *
     * @param source      source position resolved on ECEF frame, expressed in meters (m).
     * @param destination instance where position resolved on NED frame will be stored, with latitude and
     *                    longitude expressed in radians (rad) and height expressed in meters (m).
     */
    public static void convertECEFtoNED(final ECEFPosition source, final NEDPosition destination) {
        convertECEFtoNED(source.getX(), source.getY(), source.getZ(), destination);
    }

    /**
     * Converts cartesian position to curvilinear position resolving axes from ECEF to NED, using equations (2.113)
     * and (C.29) to (C.38). On the polar axis (x = y = 0, which includes the center of the Earth) the latitude is
     * &plusmn;PI/2, the height is measured along the axis and the longitude is arbitrary but finite. Within about
     * 1 m of the axis, but not on it, the horizontal position error can reach about 15 cm near the surface of the
     * Earth, and more at larger heights. Within about 43 km of the center of the Earth, other than on the polar
     * axis, latitude and height can be NaN. No object is created.
     *
     * @param x           x cartesian coordinate expressed in meters (m).
     * @param y           y cartesian coordinate expressed in meters (m).
     * @param z           z cartesian coordinate expressed in meters (m).
     * @param destination instance where position resolved on NED frame will be stored, with latitude and
     *                    longitude expressed in radians (rad) and height expressed in meters (m).
     */
    @SuppressWarnings("DuplicatedCode")
    public static void convertECEFtoNED(final double x, final double y, final double z,
                                        final NEDPosition destination) {
        // Convert position using Borkowski closed-form exact solution
        // From (2.113)
        final var longitude = Math.atan2(y, x);

        // From (C.29) and (C.30)
        final var ecc2 = EARTH_ECCENTRICITY_WGS84 * EARTH_ECCENTRICITY_WGS84;
        final var k1 = Math.sqrt(1.0 - ecc2) * Math.abs(z);
        final var k2 = ecc2 * EARTH_EQUATORIAL_RADIUS_WGS84;
        final var beta = Math.sqrt(x * x + y * y);
        if (beta < POLAR_AXIS_THRESHOLD) {
            // On the polar axis equations (C.29) to (C.38) are singular, and next to it they overflow
            final var polarRadius = EARTH_EQUATORIAL_RADIUS_WGS84 * Math.sqrt(1.0 - ecc2);
            destination.setCoordinates(Math.copySign(Math.PI / 2.0, z), longitude, Math.abs(z) - polarRadius);
            return;
        }

        final var e = (k1 - k2) / beta;
        final var f = (k1 + k2) / beta;

        // From (C.31)
        final var p = 4.0 / 3.0 * (e * f + 1.0);

        // From (C.32)
        final var e2 = e * e;
        final var f2 = f * f;
        final var q = 2.0 * (e2 - f2);

        // From (C.33)
        final var p3 = p * p * p;
        final var q2 = q * q;
        final var d = p3 + q2;

        // From (C.34)
        final var v = Math.pow(Math.sqrt(d) - q, 1.0 / 3.0) - Math.pow(Math.sqrt(d) + q, 1.0 / 3.0);

        // From (C.35)
        final var g = 0.5 * (Math.sqrt(e2 + v) + e);

        // From (C.36)
        final var g2 = g * g;
        final var t = Math.sqrt(g2 + (f - v * g) / (2.0 * g - e)) - g;

        // From (C.37)
        final var t2 = t * t;
        final var latitude = Math.signum(z) * Math.atan((1 - t2) / (2.0 * t * Math.sqrt(1.0 - ecc2)));

        // From (C.38)
        final var height = (beta - EARTH_EQUATORIAL_RADIUS_WGS84 * t)
                * Math.cos(latitude) + (z - Math.signum(z)
                * EARTH_EQUATORIAL_RADIUS_WGS84 * Math.sqrt(1.0 - ecc2))
                * Math.sin(latitude);

        destination.setCoordinates(latitude, longitude, height);
    }
}
