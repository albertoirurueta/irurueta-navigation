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

/**
 * Independent copy of the position formulas that the position and velocity converters had before delegating to the
 * position converters. It is used as a reference in tests and must not call the converters under test.
 */
final class ReferencePositionFormulas {

    /**
     * Equatorial radius of WGS84 ellipsoid expressed in meters.
     */
    private static final double RADIUS = 6378137.0;

    /**
     * Eccentricity of WGS84 ellipsoid.
     */
    private static final double ECCENTRICITY = 0.0818191908425;

    /**
     * Constructor. Prevents instantiation.
     */
    private ReferencePositionFormulas() {
    }

    /**
     * Converts a geodetic position to ECEF.
     *
     * @param latitude  latitude expressed in radians.
     * @param longitude longitude expressed in radians.
     * @param height    height expressed in meters.
     * @return x, y and z coordinates expressed in meters.
     */
    static double[] nedToEcef(final double latitude, final double longitude, final double height) {
        final var re = RADIUS / Math.sqrt(1.0 - Math.pow(ECCENTRICITY * Math.sin(latitude), 2.0));
        final var cosLat = Math.cos(latitude);
        return new double[]{
                (re + height) * cosLat * Math.cos(longitude),
                (re + height) * cosLat * Math.sin(longitude),
                ((1.0 - ECCENTRICITY * ECCENTRICITY) * re + height) * Math.sin(latitude)
        };
    }

    /**
     * Converts an ECEF position to geodetic. It is not valid on the polar axis.
     *
     * @param x x coordinate expressed in meters.
     * @param y y coordinate expressed in meters.
     * @param z z coordinate expressed in meters.
     * @return latitude and longitude expressed in radians, and height expressed in meters.
     */
    static double[] ecefToNed(final double x, final double y, final double z) {
        final var ecc2 = ECCENTRICITY * ECCENTRICITY;
        final var k1 = Math.sqrt(1.0 - ecc2) * Math.abs(z);
        final var k2 = ecc2 * RADIUS;
        final var beta = Math.sqrt(x * x + y * y);
        final var e = (k1 - k2) / beta;
        final var f = (k1 + k2) / beta;
        final var p = 4.0 / 3.0 * (e * f + 1.0);
        final var q = 2.0 * (e * e - f * f);
        final var d = p * p * p + q * q;
        final var v = Math.pow(Math.sqrt(d) - q, 1.0 / 3.0) - Math.pow(Math.sqrt(d) + q, 1.0 / 3.0);
        final var g = 0.5 * (Math.sqrt(e * e + v) + e);
        final var t = Math.sqrt(g * g + (f - v * g) / (2.0 * g - e)) - g;
        final var latitude = Math.signum(z) * Math.atan((1.0 - t * t) / (2.0 * t * Math.sqrt(1.0 - ecc2)));
        final var height = (beta - RADIUS * t) * Math.cos(latitude)
                + (z - Math.signum(z) * RADIUS * Math.sqrt(1.0 - ecc2)) * Math.sin(latitude);
        return new double[]{latitude, Math.atan2(y, x), height};
    }
}
