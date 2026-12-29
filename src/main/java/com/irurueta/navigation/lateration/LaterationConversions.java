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
package com.irurueta.navigation.lateration;

import com.irurueta.geometry.Circle;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Sphere;

/**
 * Conversions between circles or spheres and the positions and distances used to solve lateration problems.
 */
final class LaterationConversions {

    /**
     * Constructor.
     */
    private LaterationConversions() {
    }

    /**
     * Gets the centers of provided circles.
     *
     * @param circles circles to get centers from.
     * @return centers of provided circles.
     */
    static Point2D[] centers(final Circle[] circles) {
        final var result = new Point2D[circles.length];
        for (var i = 0; i < circles.length; i++) {
            result[i] = circles[i].getCenter();
        }
        return result;
    }

    /**
     * Gets the radii of provided circles.
     *
     * @param circles circles to get radii from.
     * @return radii of provided circles.
     */
    static double[] radii(final Circle[] circles) {
        final var result = new double[circles.length];
        for (var i = 0; i < circles.length; i++) {
            result[i] = circles[i].getRadius();
        }
        return result;
    }

    /**
     * Builds circles from their centers and radii.
     *
     * @param positions centers of the circles.
     * @param distances radii of the circles.
     * @return built circles.
     */
    static Circle[] toCircles(final Point2D[] positions, final double[] distances) {
        final var result = new Circle[positions.length];
        for (var i = 0; i < positions.length; i++) {
            result[i] = new Circle(positions[i], distances[i]);
        }
        return result;
    }

    /**
     * Gets the centers of provided spheres.
     *
     * @param spheres spheres to get centers from.
     * @return centers of provided spheres.
     */
    static Point3D[] centers(final Sphere[] spheres) {
        final var result = new Point3D[spheres.length];
        for (var i = 0; i < spheres.length; i++) {
            result[i] = spheres[i].getCenter();
        }
        return result;
    }

    /**
     * Gets the radii of provided spheres.
     *
     * @param spheres spheres to get radii from.
     * @return radii of provided spheres.
     */
    static double[] radii(final Sphere[] spheres) {
        final var result = new double[spheres.length];
        for (var i = 0; i < spheres.length; i++) {
            result[i] = spheres[i].getRadius();
        }
        return result;
    }

    /**
     * Builds spheres from their centers and radii.
     *
     * @param positions centers of the spheres.
     * @param distances radii of the spheres.
     * @return built spheres.
     */
    static Sphere[] toSpheres(final Point3D[] positions, final double[] distances) {
        final var result = new Sphere[positions.length];
        for (var i = 0; i < positions.length; i++) {
            result[i] = new Sphere(positions[i], distances[i]);
        }
        return result;
    }

    /**
     * Checks that enough circles or spheres have been provided.
     *
     * @param shapes      circles or spheres to be checked.
     * @param minRequired minimum required number of circles or spheres.
     * @throws IllegalArgumentException if array is null or its length is less than required.
     */
    static void checkShapes(final Object[] shapes, final int minRequired) {
        if (shapes == null || shapes.length < minRequired) {
            throw new IllegalArgumentException();
        }
    }

    /**
     * Checks that enough circles or spheres have been provided along with a standard deviation for each one.
     *
     * @param shapes             circles or spheres to be checked.
     * @param standardDeviations standard deviations of circles or spheres radii.
     * @param minRequired        minimum required number of circles or spheres.
     * @throws IllegalArgumentException if any array is null, the number of shapes is less than required or both
     *                                  arrays don't have the same length.
     */
    static void checkShapesAndStandardDeviations(
            final Object[] shapes, final double[] standardDeviations, final int minRequired) {
        checkShapes(shapes, minRequired);
        if (standardDeviations == null || standardDeviations.length != shapes.length) {
            throw new IllegalArgumentException();
        }
    }

    /**
     * Checks known positions and distances, and replaces in place any distance smaller than provided minimum.
     *
     * @param positions   known positions of static nodes.
     * @param distances   euclidean distances from static nodes to mobile node.
     * @param minRequired minimum required number of positions and distances.
     * @param minDistance minimum allowed distance.
     * @throws IllegalArgumentException if either positions or distances are null, don't have the same length or their
     *                                  length is smaller than required.
     */
    static void checkAndFixDistances(
            final Object[] positions, final double[] distances, final int minRequired, final double minDistance) {
        if (positions == null || distances == null || positions.length < minRequired
                || positions.length != distances.length) {
            throw new IllegalArgumentException();
        }

        for (var i = 0; i < distances.length; i++) {
            if (distances[i] < minDistance) {
                distances[i] = minDistance;
            }
        }
    }
}
