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

import com.irurueta.navigation.Constants;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class PolygonAreaTest {

    private static final double ABSOLUTE_ERROR = 1e-9;

    private static final double LARGE_ABSOLUTE_ERROR = 1e-6;

    private static final double AREA_ERROR = 10.0;

    @Test
    void builder_whenPolylineOrPolygon_hasEllipsoidParametersAndNoCurrentPoint() {
        //test with polyline
        var area = PolygonArea.builder().polyline(true).build();

        //check
        assertEquals(Constants.EARTH_EQUATORIAL_RADIUS_WGS84, area.getMajorRadius(), 0.0);
        assertEquals(Constants.EARTH_FLATTENING_WGS84, area.getFlattening(), 0.0);

        var p = area.getCurrentPoint();
        assertEquals(Double.NaN, p.getFirst(), 0.0);
        assertEquals(Double.NaN, p.getSecond(), 0.0);

        //test without polyline
        area = PolygonArea.builder().build();

        //check
        assertEquals(Constants.EARTH_EQUATORIAL_RADIUS_WGS84, area.getMajorRadius(), 0.0);
        assertEquals(Constants.EARTH_FLATTENING_WGS84, area.getFlattening(), 0.0);

        p = area.getCurrentPoint();
        assertEquals(Double.NaN, p.getFirst(), 0.0);
        assertEquals(Double.NaN, p.getSecond(), 0.0);
    }

    @Test
    void clear_whenNoPointsWereAdded_keepsEllipsoidParametersAndNoCurrentPoint() {
        final var area = PolygonArea.builder().polyline(true).build();

        area.clear();

        //check
        assertEquals(Constants.EARTH_EQUATORIAL_RADIUS_WGS84, area.getMajorRadius(), 0.0);
        assertEquals(Constants.EARTH_FLATTENING_WGS84, area.getFlattening(), 0.0);

        final var p = area.getCurrentPoint();
        assertEquals(Double.NaN, p.getFirst(), 0.0);
        assertEquals(Double.NaN, p.getSecond(), 0.0);
    }

    @Test
    void addPoint_whenVerticesDefinePolylineOrPolygon_computeReturnsExpectedResult() {
        //define polygon around Plaça Sant Jaume, Barcelona using the following coordinates:
        //41.382643,2.176700
        //41.382524,2.176861
        //41.382790,2.177210
        //41.382911,2.177009

        final var polyArea = PolygonArea.builder().polyline(true).build();
        final var area = PolygonArea.builder().build();

        final var lat1 = 41.382643;
        final var lon1 = 2.176700;
        polyArea.addPoint(lat1, lon1);
        area.addPoint(lat1, lon1);

        final var lat2 = 41.382524;
        final var lon2 = 2.176861;
        polyArea.addPoint(lat2, lon2);
        area.addPoint(lat2, lon2);

        final var lat3 = 41.382790;
        final var lon3 = 2.177210;
        polyArea.addPoint(lat3, lon3);
        area.addPoint(lat3, lon3);

        final var lat4 = 41.382911;
        final var lon4 = 2.177009;
        polyArea.addPoint(lat4, lon4);
        area.addPoint(lat4, lon4);

        polyArea.addPoint(lat1, lon1);
        area.addPoint(lat1, lon1);

        final var polyResult = polyArea.compute();
        final var areaResult = area.compute();

        assertEquals(5, polyResult.getNum());
        assertEquals(121.34, polyResult.getPerimeter(), 1.0);
        assertEquals(Double.NaN, polyResult.getArea(), 0.0);

        assertEquals(5, areaResult.getNum());
        assertEquals(121.34, areaResult.getPerimeter(), 1.0);
        assertEquals(815.72, areaResult.getArea(), 1.0);
    }

    @Test
    void addEdge_whenEdgesJoinSameVertices_computeReturnsSameResultAsAddPoint() {
        //define polygon around Plaça Sant Jaume, Barcelona using the following coordinates:
        //41.382643,2.176700
        //41.382524,2.176861
        //41.382790,2.177210
        //41.382911,2.177009

        final var lat1 = 41.382643;
        final var lon1 = 2.176700;

        final var lat2 = 41.382524;
        final var lon2 = 2.176861;

        final var lat3 = 41.382790;
        final var lon3 = 2.177210;

        final var lat4 = 41.382911;
        final var lon4 = 2.177009;

        final var data1 = Geodesic.WGS84.inverse(lat1, lon1, lat2, lon2);
        final var data2 = Geodesic.WGS84.inverse(lat2, lon2, lat3, lon3);
        final var data3 = Geodesic.WGS84.inverse(lat3, lon3, lat4, lon4);
        final var data4 = Geodesic.WGS84.inverse(lat4, lon4, lat1, lon1);

        final var polyArea = PolygonArea.builder().polyline(true).build();
        final var area = PolygonArea.builder().build();

        final var polyAreaEdge = PolygonArea.builder().polyline(true).build();
        final var areaEdge = PolygonArea.builder().build();

        polyArea.addPoint(lat1, lon1);
        area.addPoint(lat1, lon1);
        polyAreaEdge.addPoint(lat1, lon1);
        areaEdge.addPoint(lat1, lon1);

        polyArea.addPoint(lat2, lon2);
        area.addPoint(lat2, lon2);
        polyAreaEdge.addEdge(data1.getAzi1(), data1.getS12());
        areaEdge.addEdge(data1.getAzi1(), data1.getS12());

        polyArea.addPoint(lat3, lon3);
        area.addPoint(lat3, lon3);
        polyAreaEdge.addEdge(data2.getAzi1(), data2.getS12());
        areaEdge.addEdge(data2.getAzi1(), data2.getS12());

        polyArea.addPoint(lat4, lon4);
        area.addPoint(lat4, lon4);
        polyAreaEdge.addEdge(data3.getAzi1(), data3.getS12());
        areaEdge.addEdge(data3.getAzi1(), data3.getS12());

        polyArea.addPoint(lat1, lon1);
        area.addPoint(lat1, lon1);
        polyAreaEdge.addEdge(data4.getAzi1(), data4.getS12());
        areaEdge.addEdge(data4.getAzi1(), data4.getS12());

        final var polyResult = polyArea.compute();
        final var areaResult = area.compute();

        final var polyEdgeResult = polyAreaEdge.compute();
        final var areaEdgeResult = areaEdge.compute();

        assertEquals(5, polyResult.getNum());
        assertEquals(121.34, polyResult.getPerimeter(), 1.0);
        assertEquals(Double.NaN, polyResult.getArea(), 0.0);

        assertEquals(5, areaResult.getNum());
        assertEquals(121.34, areaResult.getPerimeter(), 1.0);
        assertEquals(815.72, areaResult.getArea(), 1.0);

        assertEquals(5, polyEdgeResult.getNum());
        assertEquals(121.34, polyEdgeResult.getPerimeter(), 1.0);
        assertEquals(Double.NaN, polyEdgeResult.getArea(), 0.0);

        assertEquals(5, areaEdgeResult.getNum());
        assertEquals(121.34, areaEdgeResult.getPerimeter(), 1.0);
        assertEquals(815.72, areaEdgeResult.getArea(), 1.0);
    }

    @Test
    void compute_whenTraversalIsReversed_returnsNegativeOrRemainingEarthArea() {
        //define polygon around Plaça Sant Jaume, Barcelona using the following coordinates:
        //41.382643,2.176700
        //41.382524,2.176861
        //41.382790,2.177210
        //41.382911,2.177009

        final var area = PolygonArea.builder().build();

        var lat = 41.382643;
        var lon = 2.176700;
        area.addPoint(lat, lon);

        lat = 41.382524;
        lon = 2.176861;
        area.addPoint(lat, lon);

        lat = 41.382790;
        lon = 2.177210;
        area.addPoint(lat, lon);

        lat = 41.382911;
        lon = 2.177009;
        area.addPoint(lat, lon);

        //compute reversed
        var result = configure(area, true, true).compute();

        assertEquals(121.34, result.getPerimeter(), 1.0);
        assertEquals(-815.72, result.getArea(), 1.0);

        //compute remaining earth surface
        result = configure(area, true, false).compute();

        final var earthArea = Geodesic.WGS84.getEllipsoidArea();

        assertEquals(earthArea - 815.72, result.getArea(), 1.0);
    }

    @Test
    void testPoint_whenLastVertexIsTentative_returnsSameResultAsAddingIt() {
        //define polygon around Plaça Sant Jaume, Barcelona using the following coordinates:
        //41.382643,2.176700
        //41.382524,2.176861
        //41.382790,2.177210
        //41.382911,2.177009

        final var polyArea = PolygonArea.builder().polyline(true).build();
        final var area = PolygonArea.builder().build();

        final var lat1 = 41.382643;
        final var lon1 = 2.176700;
        polyArea.addPoint(lat1, lon1);
        area.addPoint(lat1, lon1);

        final var lat2 = 41.382524;
        final var lon2 = 2.176861;
        polyArea.addPoint(lat2, lon2);
        area.addPoint(lat2, lon2);

        final var lat3 = 41.382790;
        final var lon3 = 2.177210;
        polyArea.addPoint(lat3, lon3);
        area.addPoint(lat3, lon3);

        final var lat4 = 41.382911;
        final var lon4 = 2.177009;
        polyArea.addPoint(lat4, lon4);
        area.addPoint(lat4, lon4);

        //test
        final var testPolyResult1 = configure(polyArea, false, true).testPoint(lat1, lon1);
        final var testAreaResult1 = configure(area, false, true).testPoint(lat1, lon1);

        //test reversed
        final var testPolyResult2 = configure(polyArea, true, true).testPoint(lat1, lon1);
        final var testAreaResult2 = configure(area, true, true).testPoint(lat1, lon1);

        //test remaining earth surface
        final var testPolyResult3 = configure(polyArea, true, false).testPoint(lat1, lon1);
        final var testAreaResult3 = configure(area, true, false).testPoint(lat1, lon1);

        final var testPolyResult4 = configure(polyArea, false, false).testPoint(lat1, lon1);
        final var testAreaResult4 = configure(area, false, false).testPoint(lat1, lon1);

        polyArea.addPoint(lat1, lon1);
        area.addPoint(lat1, lon1);

        //test
        final var polyResult1 = configure(polyArea, false, true).compute();
        final var areaResult1 = configure(area, false, true).compute();

        //test reversed
        final var polyResult2 = configure(polyArea, true, true).compute();
        final var areaResult2 = configure(area, true, true).compute();

        //test remaining earth surface
        final var polyResult3 = configure(polyArea, true, false).compute();
        final var areaResult3 = configure(area, true, false).compute();

        final var polyResult4 = configure(polyArea, false, false).compute();
        final var areaResult4 = configure(area, false, false).compute();

        assertEquals(polyResult1.getNum(), testPolyResult1.getNum());
        assertEquals(polyResult1.getArea(), testPolyResult1.getArea(), ABSOLUTE_ERROR);
        assertEquals(polyResult1.getPerimeter(), testPolyResult1.getPerimeter(), ABSOLUTE_ERROR);

        assertEquals(polyResult2.getNum(), testPolyResult2.getNum());
        assertEquals(polyResult2.getArea(), testPolyResult2.getArea(), ABSOLUTE_ERROR);
        assertEquals(polyResult2.getPerimeter(), testPolyResult2.getPerimeter(), ABSOLUTE_ERROR);

        assertEquals(polyResult3.getNum(), testPolyResult3.getNum());
        assertEquals(polyResult3.getArea(), testPolyResult3.getArea(), ABSOLUTE_ERROR);
        assertEquals(polyResult3.getPerimeter(), testPolyResult3.getPerimeter(), ABSOLUTE_ERROR);

        assertEquals(polyResult4.getNum(), testPolyResult4.getNum());
        assertEquals(polyResult4.getArea(), testPolyResult4.getArea(), ABSOLUTE_ERROR);
        assertEquals(polyResult4.getPerimeter(), testPolyResult4.getPerimeter(), ABSOLUTE_ERROR);

        assertEquals(areaResult1.getNum(), testAreaResult1.getNum());
        assertEquals(areaResult1.getArea(), testAreaResult1.getArea(), LARGE_ABSOLUTE_ERROR);
        assertEquals(areaResult1.getPerimeter(), testAreaResult1.getPerimeter(), LARGE_ABSOLUTE_ERROR);

        assertEquals(areaResult2.getNum(), testAreaResult2.getNum());
        assertEquals(areaResult2.getArea(), testAreaResult2.getArea(), LARGE_ABSOLUTE_ERROR);
        assertEquals(areaResult2.getPerimeter(), testAreaResult2.getPerimeter(), LARGE_ABSOLUTE_ERROR);

        assertEquals(areaResult3.getNum(), testAreaResult3.getNum());
        assertEquals(areaResult3.getArea(), testAreaResult3.getArea(), LARGE_ABSOLUTE_ERROR);
        assertEquals(areaResult3.getPerimeter(), testAreaResult3.getPerimeter(), LARGE_ABSOLUTE_ERROR);

        assertEquals(areaResult4.getNum(), testAreaResult4.getNum());
        assertEquals(areaResult4.getArea(), testAreaResult4.getArea(), LARGE_ABSOLUTE_ERROR);
        assertEquals(areaResult4.getPerimeter(), testAreaResult4.getPerimeter(), LARGE_ABSOLUTE_ERROR);
    }

    @Test
    void testEdge_whenLastEdgeIsTentative_returnsSameResultAsAddingIt() {
        //define polygon around Plaça Sant Jaume, Barcelona using the following coordinates:
        //41.382643,2.176700
        //41.382524,2.176861
        //41.382790,2.177210
        //41.382911,2.177009

        final var lat1 = 41.382643;
        final var lon1 = 2.176700;

        final var lat2 = 41.382524;
        final var lon2 = 2.176861;

        final var lat3 = 41.382790;
        final var lon3 = 2.177210;

        final var lat4 = 41.382911;
        final var lon4 = 2.177009;

        final var data1 = Geodesic.WGS84.inverse(lat1, lon1, lat2, lon2);
        final var data2 = Geodesic.WGS84.inverse(lat2, lon2, lat3, lon3);
        final var data3 = Geodesic.WGS84.inverse(lat3, lon3, lat4, lon4);
        final var data4 = Geodesic.WGS84.inverse(lat4, lon4, lat1, lon1);

        final var polyAreaEdge = PolygonArea.builder().polyline(true).build();
        final var areaEdge = PolygonArea.builder().build();

        polyAreaEdge.addPoint(lat1, lon1);
        areaEdge.addPoint(lat1, lon1);

        polyAreaEdge.addEdge(data1.getAzi1(), data1.getS12());
        areaEdge.addEdge(data1.getAzi1(), data1.getS12());

        polyAreaEdge.addEdge(data2.getAzi1(), data2.getS12());
        areaEdge.addEdge(data2.getAzi1(), data2.getS12());

        polyAreaEdge.addEdge(data3.getAzi1(), data3.getS12());
        areaEdge.addEdge(data3.getAzi1(), data3.getS12());

        //test
        final var testPolyResult1 = configure(polyAreaEdge, false, true).testEdge(data4.getAzi1(), data4.getS12());
        final var testAreaResult1 = configure(areaEdge, false, true).testEdge(data4.getAzi1(), data4.getS12());

        //test reversed
        final var testPolyResult2 = configure(polyAreaEdge, true, true).testEdge(data4.getAzi1(), data4.getS12());
        final var testAreaResult2 = configure(areaEdge, true, true).testEdge(data4.getAzi1(), data4.getS12());

        //test remaining earth surface
        final var testPolyResult3 = configure(polyAreaEdge, true, false).testEdge(data4.getAzi1(), data4.getS12());
        final var testAreaResult3 = configure(areaEdge, true, false).testEdge(data4.getAzi1(), data4.getS12());

        final var testPolyResult4 = configure(polyAreaEdge, false, false).testEdge(data4.getAzi1(), data4.getS12());
        final var testAreaResult4 = configure(areaEdge, false, false).testEdge(data4.getAzi1(), data4.getS12());

        polyAreaEdge.addEdge(data4.getAzi1(), data4.getS12());
        areaEdge.addEdge(data4.getAzi1(), data4.getS12());

        //test
        final var polyEdgeResult1 = configure(polyAreaEdge, false, true).compute();
        final var areaEdgeResult1 = configure(areaEdge, false, true).compute();

        //test reversed
        final var polyEdgeResult2 = configure(polyAreaEdge, true, true).compute();
        final var areaEdgeResult2 = configure(areaEdge, true, true).compute();

        //test remaining earth surface
        final var polyEdgeResult3 = configure(polyAreaEdge, true, false).compute();
        final var areaEdgeResult3 = configure(areaEdge, true, false).compute();

        final var polyEdgeResult4 = configure(polyAreaEdge, false, false).compute();
        final var areaEdgeResult4 = configure(areaEdge, false, false).compute();

        assertEquals(polyEdgeResult1.getNum(), testPolyResult1.getNum());
        assertEquals(polyEdgeResult1.getArea(), testPolyResult1.getArea(), ABSOLUTE_ERROR);
        assertEquals(polyEdgeResult1.getPerimeter(), testPolyResult1.getPerimeter(), ABSOLUTE_ERROR);

        assertEquals(polyEdgeResult2.getNum(), testPolyResult2.getNum());
        assertEquals(polyEdgeResult2.getArea(), testPolyResult2.getArea(), ABSOLUTE_ERROR);
        assertEquals(polyEdgeResult2.getPerimeter(), testPolyResult2.getPerimeter(), ABSOLUTE_ERROR);

        assertEquals(polyEdgeResult3.getNum(), testPolyResult3.getNum());
        assertEquals(polyEdgeResult3.getArea(), testPolyResult3.getArea(), ABSOLUTE_ERROR);
        assertEquals(polyEdgeResult3.getPerimeter(), testPolyResult3.getPerimeter(), ABSOLUTE_ERROR);

        assertEquals(polyEdgeResult4.getNum(), testPolyResult4.getNum());
        assertEquals(polyEdgeResult4.getArea(), testPolyResult4.getArea(), ABSOLUTE_ERROR);
        assertEquals(polyEdgeResult4.getPerimeter(), testPolyResult4.getPerimeter(), ABSOLUTE_ERROR);

        assertEquals(areaEdgeResult1.getNum(), testAreaResult1.getNum());
        assertEquals(areaEdgeResult1.getArea(), testAreaResult1.getArea(), ABSOLUTE_ERROR);
        assertEquals(areaEdgeResult1.getPerimeter(), testAreaResult1.getPerimeter(), ABSOLUTE_ERROR);

        assertEquals(areaEdgeResult2.getNum(), testAreaResult2.getNum());
        assertEquals(areaEdgeResult2.getArea(), testAreaResult2.getArea(), ABSOLUTE_ERROR);
        assertEquals(areaEdgeResult2.getPerimeter(), testAreaResult2.getPerimeter(), ABSOLUTE_ERROR);

        assertEquals(areaEdgeResult3.getNum(), testAreaResult3.getNum());
        assertEquals(areaEdgeResult3.getArea(), testAreaResult3.getArea(), ABSOLUTE_ERROR);
        assertEquals(areaEdgeResult3.getPerimeter(), testAreaResult3.getPerimeter(), ABSOLUTE_ERROR);

        assertEquals(areaEdgeResult4.getNum(), testAreaResult4.getNum());
        assertEquals(areaEdgeResult4.getArea(), testAreaResult4.getArea(), ABSOLUTE_ERROR);
        assertEquals(areaEdgeResult4.getPerimeter(), testAreaResult4.getPerimeter(), ABSOLUTE_ERROR);
    }

    @Test
    void addEdge_whenEdgeStartsOnPrimeMeridian_computeReturnsSameResultAsAddPoint() {
        final var end = Geodesic.WGS84.direct(10.0, 0.0, 90.0, 1.0e6);

        final var points = PolygonArea.builder().build();
        points.addPoint(10.0, -5.0);
        points.addPoint(10.0, 0.0);
        points.addPoint(end.getLat2(), end.getLon2());

        final var edges = PolygonArea.builder().build();
        edges.addPoint(10.0, -5.0);
        edges.addPoint(10.0, 0.0);
        edges.addEdge(90.0, 1.0e6);

        final var expected = points.compute();
        final var result = edges.compute();

        assertEquals(2.0907373356E9, expected.getArea(), AREA_ERROR);
        assertEquals(expected.getArea(), result.getArea(), AREA_ERROR);
        assertEquals(expected.getPerimeter(), result.getPerimeter(), LARGE_ABSOLUTE_ERROR);
    }

    @Test
    void addEdge_whenEdgeEndsOnPrimeMeridian_computeReturnsSameResultAsAddPoint() {
        // an edge along the equator ends exactly at longitude 0
        final var distance = Geodesic.WGS84.inverse(0.0, -5.0, 0.0, 0.0).getS12();

        final var points = PolygonArea.builder().build();
        points.addPoint(10.0, -5.0);
        points.addPoint(0.0, -5.0);
        points.addPoint(0.0, 0.0);
        points.addPoint(10.0, 5.0);

        final var edges = PolygonArea.builder().build();
        edges.addPoint(10.0, -5.0);
        edges.addPoint(0.0, -5.0);
        edges.addEdge(90.0, distance);
        edges.addPoint(10.0, 5.0);

        final var expected = points.compute();
        final var result = edges.compute();

        assertEquals(expected.getArea(), result.getArea(), 1.0);
        assertEquals(expected.getPerimeter(), result.getPerimeter(), LARGE_ABSOLUTE_ERROR);
    }

    @Test
    void testEdge_whenClosingEdgeCrossesPrimeMeridian_returnsSameResultAsAddingIt() {
        final var tentative = PolygonArea.builder().build();
        tentative.addPoint(10.0, 5.0);
        tentative.addPoint(10.0, -5.0);
        final var result = tentative.testEdge(180.0, 1.0e6);

        final var added = PolygonArea.builder().build();
        added.addPoint(10.0, 5.0);
        added.addPoint(10.0, -5.0);
        added.addEdge(180.0, 1.0e6);
        final var expected = added.compute();

        assertEquals(5.506591923E11, expected.getArea(), AREA_ERROR);
        assertEquals(expected.getNum(), result.getNum());
        assertEquals(expected.getArea(), result.getArea(), 1.0);
        assertEquals(expected.getPerimeter(), result.getPerimeter(), LARGE_ABSOLUTE_ERROR);
    }

    @Test
    void testEdge_whenTrianglesAreRandom_returnsSameResultAsAddEdgeAndAddPoint() {
        final var random = new Random(62L);
        for (var i = 0; i < 2000; i++) {
            final var lat1 = 160.0 * random.nextDouble() - 80.0;
            final var lon1 = 360.0 * random.nextDouble() - 180.0;
            final var lat2 = 160.0 * random.nextDouble() - 80.0;
            // integer longitudes make vertices fall exactly on the prime meridian in some triangles
            final var lon2 = (double) (random.nextInt(21) - 10);
            final var azimuth = 360.0 * random.nextDouble() - 180.0;
            final var distance = 1.0e4 + 2.0e6 * random.nextDouble();
            final var end = Geodesic.WGS84.direct(lat2, lon2, azimuth, distance);

            final var points = PolygonArea.builder().build();
            points.addPoint(lat1, lon1);
            points.addPoint(lat2, lon2);
            points.addPoint(end.getLat2(), end.getLon2());
            final var expected = points.compute();

            final var edges = PolygonArea.builder().build();
            edges.addPoint(lat1, lon1);
            edges.addPoint(lat2, lon2);
            final var tentative = edges.testEdge(azimuth, distance);
            edges.addEdge(azimuth, distance);
            final var added = edges.compute();

            // areas agree to much better than half the area of the ellipsoid, the error of a miscounted crossing
            assertEquals(expected.getArea(), added.getArea(), AREA_ERROR);
            assertEquals(expected.getArea(), tentative.getArea(), AREA_ERROR);
            assertEquals(expected.getPerimeter(), added.getPerimeter(), LARGE_ABSOLUTE_ERROR);
            assertEquals(expected.getPerimeter(), tentative.getPerimeter(), LARGE_ABSOLUTE_ERROR);
        }
    }

    @Test
    void getCurrentPoint_whenEdgeCrossesAntimeridian_returnsNormalizedLongitude() {
        final var polygon = PolygonArea.builder().build();
        polygon.addPoint(0.0, 179.0);
        polygon.addEdge(90.0, 1.0e6);

        final var expected = Geodesic.WGS84.direct(0.0, 179.0, 90.0, 1.0e6);
        final var point = polygon.getCurrentPoint();

        assertEquals(expected.getLat2(), point.getFirst(), ABSOLUTE_ERROR);
        assertEquals(expected.getLon2(), point.getSecond(), ABSOLUTE_ERROR);
        assertTrue(point.getSecond() < 0.0);
    }

    private static PolygonArea configure(
            final PolygonArea area, final boolean clockwisePositive, final boolean signedArea) {
        area.setClockwisePositive(clockwisePositive);
        area.setSignedArea(signedArea);
        return area;
    }
}
