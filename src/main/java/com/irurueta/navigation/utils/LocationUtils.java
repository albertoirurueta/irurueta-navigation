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
package com.irurueta.navigation.utils;

import com.irurueta.navigation.geodesic.Geodesic;
import com.irurueta.navigation.geodesic.GeodesicData;
import com.irurueta.units.Angle;
import com.irurueta.units.AngleUnit;
import com.irurueta.units.Distance;
import com.irurueta.units.DistanceUnit;

import java.text.DecimalFormat;
import java.util.StringTokenizer;

/**
 * Location utility class based on Android's SDK Location class.
 */
public final class LocationUtils {
    /**
     * Constant used to specify formatting of a latitude or longitude
     * in the form "[+-]DDD.DDDDD where D indicates degrees.
     */
    public static final int FORMAT_DEGREES = 0;

    /**
     * Constant used to specify formatting of a latitude or longitude
     * in the form "[+-]DDD:MM.MMMMM" where D indicates degrees and
     * M indicates minutes of arc (1 minute = 1/60th of a degree).
     */
    public static final int FORMAT_MINUTES = 1;

    /**
     * Constant used to specify formatting of a latitude or longitude
     * in the form "DDD:MM:SS.SSSSS" where D indicates degrees, M
     * indicates minutes of arc, and S indicates seconds of arc (1
     * minute = 1/60th of a degree, 1 second = 1/3600th of a degree).
     */
    public static final int FORMAT_SECONDS = 2;

    /**
     * Maximum absolute value of a coordinate expressed in degrees.
     */
    private static final int MAX_DEGREES = 180;

    /**
     * Number of minutes of arc contained in one degree.
     */
    private static final double MINUTES_PER_DEGREE = 60.0;

    /**
     * Number of seconds of arc contained in one minute of arc.
     */
    private static final double SECONDS_PER_MINUTE = 60.0;

    /**
     * Number of seconds of arc contained in one degree.
     */
    private static final double SECONDS_PER_DEGREE = 3600.0;

    /**
     * Constructor.
     * Prevents public instantiation.
     */
    private LocationUtils() {
    }

    /**
     * Converts a coordinate to a String representation. The outputType
     * may be one of FORMAT_DEGREES, FORMAT_MINUTES, or FORMAT_SECONDS.
     * The coordinate must be a valid double between -180.0 and 180.0.
     * This conversion is performed in a method that is dependent on the
     * default locale, and so is not guaranteed to round-trip with
     * {@link #convert(String)}.
     *
     * @param coordinate coordinate to be converted (degrees).
     * @param outputType output format.
     * @return converted coordinate.
     * @throws IllegalArgumentException if coordinate is less than
     *                                  -180.0, greater than 180.0, or is not a number.
     * @throws IllegalArgumentException if outputType is not one of
     *                                  FORMAT_DEGREES, FORMAT_MINUTES, or FORMAT_SECONDS.
     */
    public static String convert(final double coordinate, final int outputType) {
        if (coordinate < -MAX_DEGREES || coordinate > MAX_DEGREES || Double.isNaN(coordinate)) {
            throw new IllegalArgumentException();
        }
        if ((outputType != FORMAT_DEGREES) && (outputType != FORMAT_MINUTES) && (outputType != FORMAT_SECONDS)) {
            throw new IllegalArgumentException();
        }

        final var sb = new StringBuilder();

        // Handle negative values
        var value = coordinate;
        if (value < 0) {
            sb.append('-');
            value = -value;
        }

        final var df = new DecimalFormat("###.#####");
        if (outputType == FORMAT_MINUTES || outputType == FORMAT_SECONDS) {
            final var degrees = (int) Math.floor(value);
            sb.append(degrees);
            sb.append(':');
            value -= degrees;
            value *= MINUTES_PER_DEGREE;
            if (outputType == FORMAT_SECONDS) {
                final var minutes = (int) Math.floor(value);
                sb.append(minutes);
                sb.append(':');
                value -= minutes;
                value *= SECONDS_PER_MINUTE;
            }
        }
        sb.append(df.format(value));
        return sb.toString();
    }

    /**
     * Converts a String in one of the formats described by
     * FORMAT_DEGREES, FORMAT_MINUTES, or FORMAT_SECONDS into a
     * double. This conversion is performed in a locale agnostic
     * method, and so is not guaranteed to round-trip with
     * {@link #convert(double, int)}.
     *
     * @param coordinate coordinate to be parsed.
     * @return parsed value (degrees).
     * @throws NullPointerException     if coordinate is null
     * @throws IllegalArgumentException if the coordinate is not
     *                                  in one of the valid formats.
     */
    public static double convert(final String coordinate) {
        // IllegalArgumentException if bad syntax
        if (coordinate == null) {
            throw new NullPointerException();
        }

        var text = coordinate;
        var negative = false;
        if (text.charAt(0) == '-') {
            text = text.substring(1);
            negative = true;
        }

        final var st = new StringTokenizer(text, ":");
        final var tokens = st.countTokens();
        if (tokens < 1) {
            throw new IllegalArgumentException();
        }
        try {
            final var degrees = st.nextToken();
            double val;
            if (tokens == 1) {
                val = Double.parseDouble(degrees);
                return negative ? -val : val;
            }

            final var minutes = st.nextToken();
            final var deg = Integer.parseInt(degrees);
            final double min;
            var sec = 0.0;
            var secPresent = false;

            if (st.hasMoreTokens()) {
                min = Integer.parseInt(minutes);
                final var seconds = st.nextToken();
                sec = Double.parseDouble(seconds);
                secPresent = true;
            } else {
                min = Double.parseDouble(minutes);
            }

            final var isNegative180 = negative && (deg == MAX_DEGREES) && (min == 0) && (sec == 0);

            // deg must be in [0, 179] except for the case of -180 degrees
            if ((deg < 0.0) || (deg > MAX_DEGREES - 1 && !isNegative180)) {
                throw new IllegalArgumentException();
            }

            // min must be in [0, 59] if seconds are present, otherwise [0.0, 60.0)
            if (min < 0 || min >= MINUTES_PER_DEGREE || (secPresent && (min > MINUTES_PER_DEGREE - 1))) {
                throw new IllegalArgumentException();
            }

            // sec must be in [0.0, 60.0)
            if (sec < 0 || sec >= SECONDS_PER_MINUTE) {
                throw new IllegalArgumentException();
            }

            val = deg * SECONDS_PER_DEGREE + min * SECONDS_PER_MINUTE + sec;
            val /= SECONDS_PER_DEGREE;
            return negative ? -val : val;
        } catch (final NumberFormatException nfe) {
            throw new IllegalArgumentException(nfe);
        }
    }

    /**
     * Computes the approximate distance in meters between two locations, and the initial and final bearings of the
     * shortest path between them. Distance and bearing are defined using the WGS84 ellipsoid.
     * <p>
     * Latitudes outside [&minus;90&deg;, 90&deg;] are not rejected. An invalid starting latitude produces {@code NaN}
     * distance and bearings, but an invalid ending latitude can produce finite values that are meaningless, so
     * latitudes must be checked before calling this method.
     *
     * @param startLatitude  the starting latitude (degrees).
     * @param startLongitude the starting longitude (degrees).
     * @param endLatitude    the ending latitude (degrees).
     * @param endLongitude   the ending longitude (degrees).
     * @param results        instance where results are stored: distance in meters, coordinates and bearings in
     *                       degrees.
     * @deprecated use {@link Geodesic#inverse(double, double, double, double)} of {@link Geodesic#WGS84}, which takes
     * degrees and returns a {@link GeodesicData} with the distance (meters) and azimuths (degrees).
     */
    @Deprecated(since = "1.9.0")
    public static void distanceAndBearing(
            final double startLatitude, final double startLongitude, final double endLatitude,
            final double endLongitude, final BearingDistance results) {
        final var data = Geodesic.WGS84.inverse(startLatitude, startLongitude, endLatitude, endLongitude);
        results.startLatitude = data.getLat1();
        results.startLongitude = data.getLon1();
        results.endLatitude = data.getLat2();
        results.endLongitude = data.getLon2();
        results.distance = data.getS12();
        results.initialBearing = data.getAzi1();
        results.finalBearing = data.getAzi2();
    }

    /**
     * Computes the approximate distance in meters between two locations, and the initial and final bearings of the
     * shortest path between them. Distance and bearing are defined using the WGS84 ellipsoid.
     * <p>
     * Latitudes outside [&minus;90&deg;, 90&deg;] are not rejected. An invalid starting latitude produces {@code NaN}
     * distance and bearings, but an invalid ending latitude can produce finite values that are meaningless, so
     * latitudes must be checked before calling this method.
     *
     * @param startLatitude  the starting latitude (degrees).
     * @param startLongitude the starting longitude (degrees).
     * @param endLatitude    the ending latitude (degrees).
     * @param endLongitude   the ending longitude (degrees).
     * @return bearing and distance results: distance in meters, coordinates and bearings in degrees.
     * @deprecated use {@link Geodesic#inverse(double, double, double, double)} of {@link Geodesic#WGS84}, which takes
     * degrees and returns a {@link GeodesicData} with the distance (meters) and azimuths (degrees).
     */
    @Deprecated(since = "1.9.0")
    public static BearingDistance distanceAndBearing(
            final double startLatitude, final double startLongitude, final double endLatitude,
            final double endLongitude) {
        final var results = new BearingDistance();
        distanceAndBearing(startLatitude, startLongitude, endLatitude, endLongitude, results);
        return results;
    }

    /**
     * Computes the approximate distance in meters between two locations, and the initial and final bearings of the
     * shortest path between them. Distance and bearing are defined using the WGS84 ellipsoid.
     * <p>
     * Latitudes outside [&minus;90&deg;, 90&deg;] are not rejected. An invalid starting latitude produces {@code NaN}
     * distance and bearings, but an invalid ending latitude can produce finite values that are meaningless, so
     * latitudes must be checked before calling this method.
     *
     * @param startLatitude  the starting latitude (degrees).
     * @param startLongitude the starting longitude (degrees).
     * @param endLatitude    the ending latitude (degrees).
     * @param endLongitude   the ending longitude (degrees).
     * @param results        array containing results. First element will contain distance (meters). Second element will
     *                       contain initial bearing (degrees, optional). Third element will contain ending bearing
     *                       (degrees, optional).
     * @throws IllegalArgumentException if results does not have at least 1 element.
     * @deprecated use {@link Geodesic#inverse(double, double, double, double)} of {@link Geodesic#WGS84}, which takes
     * degrees and returns a {@link GeodesicData} with the distance (meters) and azimuths (degrees).
     */
    @Deprecated(since = "1.9.0")
    public static void distanceAndBearing(
            final double startLatitude, final double startLongitude, final double endLatitude,
            final double endLongitude, final double[] results) {
        if (results.length == 0) {
            throw new IllegalArgumentException();
        }
        final var data = Geodesic.WGS84.inverse(startLatitude, startLongitude, endLatitude, endLongitude);
        results[0] = data.getS12();
        if (results.length > 1) {
            results[1] = data.getAzi1();
            if (results.length > 2) {
                results[2] = data.getAzi2();
            }
        }
    }

    /**
     * Computes the approximate distance in meters between two locations, using the WGS84 ellipsoid.
     *
     * @param startLatitude  the starting latitude (degrees).
     * @param startLongitude the starting longitude (degrees).
     * @param endLatitude    the ending latitude (degrees).
     * @param endLongitude   the ending longitude (degrees).
     * @return distance in meters between two locations.
     * @throws IllegalArgumentException if a latitude is outside [&minus;90&deg;, 90&deg;] or an input is not finite.
     */
    public static double distanceBetweenMeters(
            final double startLatitude, final double startLongitude, final double endLatitude,
            final double endLongitude) {
        return distanceBetween(startLatitude, startLongitude, endLatitude, endLongitude).getValue().doubleValue();
    }

    /**
     * Computes the approximate distance between two locations, using the WGS84 ellipsoid.
     *
     * @param startLatitude  the starting latitude (degrees).
     * @param startLongitude the starting longitude (degrees).
     * @param endLatitude    the ending latitude (degrees).
     * @param endLongitude   the ending longitude (degrees).
     * @return distance between two locations, expressed in meters.
     * @throws IllegalArgumentException if a latitude is outside [&minus;90&deg;, 90&deg;] or an input is not finite.
     */
    public static Distance distanceBetween(
            final double startLatitude, final double startLongitude, final double endLatitude,
            final double endLongitude) {
        return Geodesic.WGS84.distance(degrees(startLatitude), degrees(startLongitude), degrees(endLatitude),
                degrees(endLongitude));
    }

    /**
     * Computes the approximate distance between two locations, using the WGS84 ellipsoid.
     *
     * @param startLatitude  the starting latitude (degrees).
     * @param startLongitude the starting longitude (degrees).
     * @param endLatitude    the ending latitude (degrees).
     * @param endLongitude   the ending longitude (degrees).
     * @param result         instance where distance between two locations is stored, expressed in meters.
     * @return provided result instance.
     * @throws IllegalArgumentException if a latitude is outside [&minus;90&deg;, 90&deg;] or an input is not finite.
     */
    public static Distance distanceBetween(
            final double startLatitude, final double startLongitude, final double endLatitude,
            final double endLongitude, final Distance result) {
        return Geodesic.WGS84.distance(degrees(startLatitude), degrees(startLongitude), degrees(endLatitude),
                degrees(endLongitude), result);
    }

    /**
     * Creates an angle from a value expressed in degrees.
     *
     * @param value angle value (degrees).
     * @return a new angle expressed in degrees.
     */
    private static Angle degrees(final double value) {
        return new Angle(value, AngleUnit.DEGREES);
    }

    /**
     * Contains distance (meters), coordinates and bearings (degrees).
     *
     * @deprecated use {@link Geodesic#inverse(double, double, double, double)} of {@link Geodesic#WGS84}, which takes
     * degrees and returns a {@link GeodesicData} with the distance (meters) and azimuths (degrees).
     */
    @Deprecated(since = "1.9.0")
    public static class BearingDistance {
        /**
         * Starting latitude (degrees).
         */
        private double startLatitude;

        /**
         * Starting longitude (degrees).
         */
        private double startLongitude;

        /**
         * Ending latitude (degrees).
         */
        private double endLatitude;

        /**
         * Ending longitude (degrees).
         */
        private double endLongitude;

        /**
         * Distance (meters).
         */
        private double distance;

        /**
         * Initial bearing (degrees).
         */
        private double initialBearing;

        /**
         * Final bearing (degrees).
         */
        private double finalBearing;

        /**
         * Gets starting latitude expressed in degrees.
         *
         * @return starting latitude (degrees).
         */
        public double getStartLatitude() {
            return startLatitude;
        }

        /**
         * Gets starting longitude expressed in degrees.
         *
         * @return starting longitude (degrees).
         */
        public double getStartLongitude() {
            return startLongitude;
        }

        /**
         * Gets ending latitude expressed in degrees.
         *
         * @return ending latitude (degrees).
         */
        public double getEndLatitude() {
            return endLatitude;
        }

        /**
         * Gets ending longitude expressed in degrees.
         *
         * @return ending longitude (degrees).
         */
        public double getEndLongitude() {
            return endLongitude;
        }

        /**
         * Gets distance expressed in meters.
         *
         * @return distance (meters).
         */
        public double getDistanceMeters() {
            return distance;
        }

        /**
         * Gets distance, expressed in meters.
         *
         * @return distance (meters).
         */
        public Distance getDistance() {
            return new Distance(distance, DistanceUnit.METER);
        }

        /**
         * Gets distance, expressed in meters.
         *
         * @param result instance where result value is stored in meters.
         * @return provided distance instance.
         */
        public Distance getDistance(final Distance result) {
            result.setValue(distance);
            result.setUnit(DistanceUnit.METER);
            return result;
        }

        /**
         * Gets initial bearing/azimuth expressed in degrees.
         *
         * @return initial bearing/azimuth (degrees).
         */
        public double getInitialBearing() {
            return initialBearing;
        }

        /**
         * Gets final bearing/azimuth expressed in degrees.
         *
         * @return final bearing/azimuth (degrees).
         */
        public double getFinalBearing() {
            return finalBearing;
        }
    }
}
