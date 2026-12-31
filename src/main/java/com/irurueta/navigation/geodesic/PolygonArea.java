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
package com.irurueta.navigation.geodesic;

/**
 * Polygon areas.
 * This computes the area of a geodesic polygon using the method given Section 6 of
 * <ul>
 *     <li>
 *         C. F. F. Karney, <a href="https://doi.org/10.1007/s00190-012-0578-z">Algorithms for
 *         geodesics</a>,
 *         J. Geodesy <b>87</b>, 43&ndash;55 (2013)
 *     </li>
 * </ul>
 * This class lets you add vertices one at a time to the polygon. The area and perimeter are
 * accumulated at two times the standard floating point precision to guard against the loss of
 * accuracy with many-sided polygons.
 * At any point you can ask for the perimeter and area so far. There's an option to treat the
 * points as defining a polyline instead of a polygon; in that case, only the perimeter is
 * computed.
 * <p>
 * Instances are created with {@link #builder()}, which lets you choose the ellipsoid, whether the points define a
 * polyline, and how the area is signed.
 * <p>
 * Example of use:
 * <pre>
 * {@code
 * // Compute the area of a geodesic polygon.
 *
 * // This program reads lines with lat, lon (degrees) for each vertex of a polygon.
 * // At the end of input, the program prints the number of vertices,
 * // the perimeter of the polygon and its area (for the WGS84 ellipsoid).
 *
 * import java.util.*;
 * import com.irurueta.navigation.geodesic.*;
 *
 * public class Planimeter {
 *   public static void main(String[] args) {
 *     var polygon = PolygonArea.builder()
 *             .geodesic(Geodesic.WGS84)
 *             .polyline(false)
 *             .build();
 *     var in = new Scanner(System.in);
 *     while (in.hasNextDouble()) {
 *       var lat = in.nextDouble();
 *       var lon = in.nextDouble();
 *       polygon.addPoint(lat, lon);
 *     }
 *     var r = polygon.compute();
 *     System.out.println(r.getNum() + " " + r.getPerimeter() + " " + r.getArea());
 *   }
 * }}</pre>
 */
@SuppressWarnings("DuplicatedCode")
public final class PolygonArea {

    /**
     * Geodesic used for geodesic calculations.
     */
    private Geodesic earth;

    /**
     * Full ellipsoid area.
     */
    private double area0;

    /**
     * Whether points define a polyline (do not close it and skip the area).
     */
    private boolean polyline;

    /**
     * Whether clockwise (instead of counter-clockwise) traversal counts as a positive area.
     */
    private boolean clockwisePositive;

    /**
     * Whether the area of a polygon traversed in the "wrong" direction is returned as a negative value, instead of
     * returning the area of the rest of the earth.
     */
    private boolean signedArea;

    /**
     * Mask of the results requested to geodesic calculations.
     */
    private int mask;

    /**
     * Number of points added so far.
     */
    private int num;

    /**
     * Number of prime meridian crossings.
     */
    private int crossings;

    /**
     * Accumulated area.
     */
    private final Accumulator areasum;

    /**
     * Accumulated perimeter.
     */
    private final Accumulator perimetersum;

    /**
     * Latitude of the first point (degrees).
     */
    private double lat0;

    /**
     * Longitude of the first point (degrees).
     */
    private double lon0;

    /**
     * Latitude of the last point (degrees).
     */
    private double lat1;

    /**
     * Longitude of the last point (degrees).
     */
    private double lon1;

    /**
     * Constructor with default options: a polygon on the WGS84 ellipsoid, with a signed area where counter-clockwise
     * traversal is positive.
     */
    private PolygonArea() {
        earth = Geodesic.WGS84;
        area0 = earth.getEllipsoidArea();
        signedArea = true;
        mask = maskFor(false);
        perimetersum = new Accumulator(0);
        areasum = new Accumulator(0);
        clear();
    }

    /**
     * Creates a builder of instances of this class.
     *
     * @return a new builder.
     */
    public static Builder builder() {
        return new Builder();
    }

    /**
     * Gets the geodesic used for geodesic calculations.
     *
     * @return the geodesic defining the ellipsoid.
     */
    public Geodesic getGeodesic() {
        return earth;
    }

    /**
     * Sets the geodesic used for geodesic calculations.
     *
     * @param geodesic the geodesic defining the ellipsoid.
     * @throws IllegalArgumentException if the geodesic is null.
     * @throws IllegalStateException    if points have already been added. Call {@link #clear()} first.
     */
    public void setGeodesic(final Geodesic geodesic) {
        if (geodesic == null) {
            throw new IllegalArgumentException("Geodesic cannot be null");
        }
        requireNoPoints();
        earth = geodesic;
        area0 = earth.getEllipsoidArea();
    }

    /**
     * Indicates whether points define a polyline instead of a polygon.
     *
     * @return true for a polyline, whose area is not computed; false for a polygon.
     */
    public boolean isPolyline() {
        return polyline;
    }

    /**
     * Specifies whether points define a polyline instead of a polygon.
     *
     * @param polyline true for a polyline, whose area is not computed; false for a polygon.
     * @throws IllegalStateException if points have already been added. Call {@link #clear()} first.
     */
    public void setPolyline(final boolean polyline) {
        requireNoPoints();
        this.polyline = polyline;
        mask = maskFor(polyline);
    }

    /**
     * Indicates which traversal direction counts as a positive area.
     *
     * @return true if clockwise traversal is positive, false if counter-clockwise traversal is positive.
     */
    public boolean isClockwisePositive() {
        return clockwisePositive;
    }

    /**
     * Specifies which traversal direction counts as a positive area.
     *
     * @param clockwisePositive true if clockwise traversal is positive, false if counter-clockwise traversal is
     *                          positive.
     */
    public void setClockwisePositive(final boolean clockwisePositive) {
        this.clockwisePositive = clockwisePositive;
    }

    /**
     * Indicates whether areas are signed.
     *
     * @return true if a polygon traversed in the "wrong" direction has a negative area (meters<sup>2</sup>), false if
     * the area of the rest of the earth is returned instead.
     */
    public boolean isSignedArea() {
        return signedArea;
    }

    /**
     * Specifies whether areas are signed.
     *
     * @param signedArea true to return a negative area (meters<sup>2</sup>) for a polygon traversed in the "wrong"
     *                   direction, false to return the area of the rest of the earth instead.
     */
    public void setSignedArea(final boolean signedArea) {
        this.signedArea = signedArea;
    }

    /**
     * Clear PolygonArea, allowing a new polygon to be started.
     */
    public void clear() {
        num = 0;
        crossings = 0;
        perimetersum.set(0);
        areasum.set(0);
        lat0 = lon0 = lat1 = lon1 = Double.NaN;
    }

    /**
     * Add a point to the polygon or polyline.
     * <i>lat</i> should be in the range [&minus;90&deg;, 90&deg;].
     *
     * @param lat the latitude of the point (degrees).
     * @param lon the latitude of the point (degrees).
     */
    public void addPoint(final double lat, final double lon) {
        final var normalizedLon = GeoMath.angNormalize(lon);
        if (num == 0) {
            lat0 = lat1 = lat;
            lon0 = lon1 = normalizedLon;
        } else {
            final var g = earth.genInverse(lat1, lon1, lat, normalizedLon, mask);
            perimetersum.add(g.getS12());
            if (!polyline) {
                areasum.add(g.getAreaS12());
                crossings += transit(lon1, normalizedLon);
            }
            lat1 = lat;
            lon1 = normalizedLon;
        }
        ++num;
    }

    /**
     * Add an edge to the polygon or polyline.
     * This does nothing if no points have been added yet. Use PolygonArea.getCurrentPoint to
     * determine the position of the new vertex.
     *
     * @param azi azimuth at current point (degrees).
     * @param s   distance from current point to next point (meters).
     */
    public void addEdge(final double azi, final double s) {
        // do nothing if mNum is zero
        if (num > 0) {
            final var g = earth.genDirect(lat1, lon1, azi, false, s, mask);
            perimetersum.add(g.getS12());
            if (!polyline) {
                areasum.add(g.getAreaS12());
                crossings += transitDirect(lon1, g.getLon2());
            }
            lat1 = g.getLat2();
            lon1 = g.getLon2();
            ++num;
        }
    }

    /**
     * Return the results so far.
     * More points can be added to the polygon after this call.
     * The sign of the area depends on {@link #isClockwisePositive()} and {@link #isSignedArea()}. With the default
     * options, counter-clockwise traversal counts as a positive area.
     *
     * @return PolygonResult(<i>num</i>, <i>perimeter</i>, <i>area</i>) where
     * <i>num</i> is the number of vertices, <i>perimeter</i> is the perimeter of
     * the polygon or the length of the polyline (meters), and <i>area</i> is the
     * area of the polygon (meters<sup>2</sup>) or Double.NaN if this is a polyline.
     */
    public PolygonResult compute() {
        if (num < 2) {
            return new PolygonResult(num, 0, polyline ? Double.NaN : 0);
        }
        if (polyline) {
            return new PolygonResult(num, perimetersum.getSum(), Double.NaN);
        }

        final var g = earth.genInverse(lat1, lon1, lat0, lon0, mask);
        final var tempsum = new Accumulator(areasum);
        tempsum.add(g.getAreaS12());
        final var tcrossings = crossings + transit(lon1, lon0);
        if ((tcrossings & 1) != 0) {
            tempsum.add((tempsum.getSum() < 0 ? 1 : -1) * area0 / 2);
        }

        // area is with the clockwise sense. If !clockwisePositive convert to counter-clockwise convention
        if (!clockwisePositive) {
            tempsum.negate();
        }

        // if signedArea put area in (-rea0/2, area0/2], else put area in [0, area0)
        if (signedArea) {
            if (tempsum.getSum() > area0 / 2) {
                tempsum.add(-area0);
            } else if (tempsum.getSum() <= -area0 / 2) {
                tempsum.add(+area0);
            }
        } else {
            if (tempsum.getSum() >= area0) {
                tempsum.add(-area0);
            } else if (tempsum.getSum() < 0) {
                tempsum.add(+area0);
            }
        }
        return new PolygonResult(num, perimetersum.sum(g.getS12()), 0 + tempsum.getSum());
    }

    /**
     * Return the results assuming a tentative final test point is added;
     * however, the data for the test point is not saved. This lets you report a running result
     * for the perimeter and area as the user moves the mouse cursor. Ordinary floating point
     * arithmetic is used to accumulate the data for the test point; thus the area and perimeter
     * returned are less accurate than if addPoint and compute are used.
     * <i>lat</i> should be in the range [&minus;90&deg;, 90&deg;].
     *
     * @param lat     the latitude of the test point (degrees).
     * @param lon     the longitude of the test point (degrees).
     * @return PolygonResult(<i>num</i>, <i>perimeter</i>, <i>area</i>) where <i>num</i> is
     * the number of vertices, <i>perimeter</i> is the perimeter of the polygon or the length
     * of the polyline (meters), and <i>area</i> is the area of the polygon (meters<sup>2</sup>)
     * or Double.NaN if this is a polyline.
     */
    public PolygonResult testPoint(final double lat, final double lon) {
        if (num == 0) {
            return new PolygonResult(1, 0, polyline ? Double.NaN : 0);
        }

        var perimeter = perimetersum.getSum();
        var tempsum = polyline ? 0 : areasum.getSum();
        var tcrossings = crossings;
        final var tnum = num + 1;
        for (var i = 0; i < (polyline ? 1 : 2); ++i) {
            final var g = earth.genInverse(i == 0 ? lat1 : lat, i == 0 ? lon1 : lon, i != 0 ? lat0 : lat,
                    i != 0 ? lon0 : lon, mask);
            perimeter += g.getS12();
            if (!polyline) {
                tempsum += g.getAreaS12();
                tcrossings += transit(i == 0 ? lon1 : lon, i != 0 ? lon0 : lon);
            }
        }

        if (polyline) {
            return new PolygonResult(tnum, perimeter, Double.NaN);
        }

        return new PolygonResult(tnum, perimeter, adjustArea(tempsum, tcrossings));
    }

    /**
     * Return the results assuming a tentative final test point is added via an azimuth and distance;
     * however, the data for the test point is not saved.
     * This lets you report a running result for the perimeter and area as the user moves the mouse
     * cursor. Ordinary floating point arithmetic is used to accumulate the data for the test point;
     * thus the area and perimeter returned are less accurate than if addPoint and compute are used.
     *
     * @param azi     azimuth at current point (degrees).
     * @param s       distance from current point to final test point (meters).
     * @return PolygonResult(<i>num</i>, <i>perimeter</i>, <i>area</i>) where <i>num</i> is the
     * number of vertices, <i>perimeter</i> is the perimeter of the polygon or the length of the
     * polyline (meters), and <i>area</i> is the area of the polygon (meters<sup>2</sup>) or
     * Double.NaN if this is a polyline.
     */
    public PolygonResult testEdge(final double azi, final double s) {
        // we don't have a starting point!
        if (num == 0) {
            return new PolygonResult(0, Double.NaN, Double.NaN);
        }

        final var tnum = num + 1;
        var perimeter = perimetersum.getSum() + s;
        if (polyline) {
            return new PolygonResult(tnum, perimeter, Double.NaN);
        }

        var tempsum = areasum.getSum();
        var tcrossings = crossings;

        var g = earth.genDirect(lat1, lon1, azi, false, s, mask);
        tempsum += g.getAreaS12();
        // end of the tentative edge, kept because g is reused for the closing edge
        final var lat = g.getLat2();
        final var lon = g.getLon2();
        tcrossings += transitDirect(lon1, lon);
        g = earth.genInverse(lat, lon, lat0, lon0, mask);
        perimeter += g.getS12();
        tempsum += g.getAreaS12();
        tcrossings += transit(lon, lon0);

        return new PolygonResult(tnum, perimeter, adjustArea(tempsum, tcrossings));
    }

    /**
     * Gets the equatorial radius of the ellipsoid (meters).
     *
     * @return <i>a</i> the equatorial radius of the ellipsoid (meters). This is the value inherited
     * from the Geodesic object used for calculations.
     */
    public double getMajorRadius() {
        return earth.getMajorRadius();
    }

    /**
     * Gets the flattening of the ellipsoid.
     *
     * @return <i>f</i> the flattening of the ellipsoid (dimensionless). This is the value inherited from the Geodesic
     * object used for calculations.
     */
    public double getFlattening() {
        return earth.getFlattening();
    }

    /**
     * Report the previous vertex added to the polygon or polyline.
     * If no points have been added, then Double.NaN is returned. Otherwise, <i>lon</i> will be
     * in the range (&minus;180&deg;, 180&deg;], also after adding an edge that goes around the ellipsoid.
     *
     * @return Pair(<i>lat</i>, <i>lon</i>), the current latitude and longitude.
     */
    public Pair getCurrentPoint() {
        return new Pair(lat1, GeoMath.angNormalize(lon1));
    }

    /**
     * Adjusts the area accumulated for a tentative polygon according to the number of prime meridian crossings and
     * the configured orientation and range.
     *
     * @param area      accumulated area (meters<sup>2</sup>), in the clockwise sense.
     * @param crossings number of times the polygon crosses the prime meridian.
     * @return the adjusted area (meters<sup>2</sup>).
     */
    private double adjustArea(final double area, final int crossings) {
        var tempsum = area;
        if ((crossings & 1) != 0) {
            tempsum += (tempsum < 0 ? 1 : -1) * area0 / 2;
        }

        // area is with the clockwise sense. If !clockwisePositive convert to counter-clockwise convention
        if (!clockwisePositive) {
            tempsum *= -1;
        }

        // if signedArea put area in (-area0/2, area0/2], else put area in [0, area0)
        if (signedArea) {
            if (tempsum > area0 / 2) {
                tempsum -= area0;
            } else if (tempsum <= -area0 / 2) {
                tempsum += area0;
            }
        } else {
            if (tempsum >= area0) {
                tempsum -= area0;
            } else if (tempsum < 0) {
                tempsum += area0;
            }
        }
        return 0 + tempsum;
    }

    /**
     * Checks that no points have been added, so that accumulated values remain valid after changing an option.
     *
     * @throws IllegalStateException if points have already been added.
     */
    private void requireNoPoints() {
        if (num > 0) {
            throw new IllegalStateException("Option cannot be changed once points have been added; call clear first");
        }
    }

    /**
     * Gets the mask of the results requested to geodesic calculations.
     *
     * @param polyline whether points define a polyline.
     * @return bitor'ed combination of {@link GeodesicMask} values.
     */
    private static int maskFor(final boolean polyline) {
        return GeodesicMask.LATITUDE | GeodesicMask.LONGITUDE | GeodesicMask.DISTANCE
                | (polyline ? GeodesicMask.NONE : GeodesicMask.AREA | GeodesicMask.LONG_UNROLL);
    }

    /**
     * Determines whether the prime meridian is crossed between two longitudes.
     *
     * @param inputLon1 first longitude (degrees).
     * @param inputLon2 second longitude (degrees).
     * @return 1 or -1 if crossing the prime meridian in east or west direction respectively, otherwise zero.
     */
    private static int transit(final double inputLon1, final double inputLon2) {
        // Compute lon12 the same way as Geodesic.inverse.
        final var lon1 = GeoMath.angNormalize(inputLon1);
        final var lon2 = GeoMath.angNormalize(inputLon2);

        final var lon12 = GeoMath.angDiff(lon1, lon2).getFirst();
        if (lon1 <= 0 && lon2 > 0 && lon12 > 0) {
            return 1;
        } else {
            return lon2 <= 0 && lon1 > 0 && lon12 < 0 ? -1 : 0;
        }
    }

    /**
     * An alternate version of {@code transit} to deal with longitudes in the direct problem.
     * It is based on {@code int(floor(lon2 / 360)) - int(floor(lon1 / 360))}, of which only the parity matters.
     *
     * @param inputLon1 first longitude (degrees).
     * @param inputLon2 second longitude (degrees).
     * @return -1, 0 or 1, having the same parity as that difference.
     */
    private static int transitDirect(final double inputLon1, final double inputLon2) {
        // The remainders are in [-360, 360]. A longitude of exactly 0 counts as being on the western side, as in
        // transit, so that both methods agree for edges starting or ending on the prime meridian.
        final var lon1 = Math.IEEEremainder(inputLon1, 720.0);
        final var lon2 = Math.IEEEremainder(inputLon2, 720.0);
        return (lon2 <= 0 && lon2 > -360 ? 1 : 0) - (lon1 <= 0 && lon1 > -360 ? 1 : 0);
    }

    /**
     * Builder of {@link PolygonArea} instances.
     */
    public static final class Builder {

        /**
         * Geodesic used for geodesic calculations.
         */
        private Geodesic geodesic = Geodesic.WGS84;

        /**
         * Whether points define a polyline.
         */
        private boolean polyline;

        /**
         * Whether clockwise traversal counts as a positive area.
         */
        private boolean clockwisePositive;

        /**
         * Whether areas are signed.
         */
        private boolean signedArea = true;

        /**
         * Constructor.
         */
        private Builder() {
        }

        /**
         * Sets the geodesic used for geodesic calculations. {@link Geodesic#WGS84} by default.
         *
         * @param geodesic the geodesic defining the ellipsoid.
         * @return this builder.
         */
        public Builder geodesic(final Geodesic geodesic) {
            this.geodesic = geodesic;
            return this;
        }

        /**
         * Specifies whether points define a polyline instead of a polygon. False by default.
         *
         * @param polyline true for a polyline, whose area is not computed.
         * @return this builder.
         */
        public Builder polyline(final boolean polyline) {
            this.polyline = polyline;
            return this;
        }

        /**
         * Specifies whether clockwise (instead of counter-clockwise) traversal counts as a positive area. False by
         * default.
         *
         * @param clockwisePositive true if clockwise traversal is positive.
         * @return this builder.
         */
        public Builder clockwisePositive(final boolean clockwisePositive) {
            this.clockwisePositive = clockwisePositive;
            return this;
        }

        /**
         * Specifies whether areas are signed. True by default.
         *
         * @param signedArea true to return a negative area (meters<sup>2</sup>) for a polygon traversed in the
         *                   "wrong" direction, false to return the area of the rest of the earth instead.
         * @return this builder.
         */
        public Builder signedArea(final boolean signedArea) {
            this.signedArea = signedArea;
            return this;
        }

        /**
         * Builds a new instance.
         *
         * @return a new {@link PolygonArea} without points.
         * @throws IllegalArgumentException if the geodesic is null.
         */
        public PolygonArea build() {
            final var result = new PolygonArea();
            result.setGeodesic(geodesic);
            result.setPolyline(polyline);
            result.setClockwisePositive(clockwisePositive);
            result.setSignedArea(signedArea);
            return result;
        }
    }
}
