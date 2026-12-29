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
package com.irurueta.navigation.lateration;

import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Sphere;
import com.irurueta.numerical.robust.InliersData;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;

import java.util.BitSet;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

class RobustLateration3DSolverTest implements RobustLaterationSolverListener<Point3D> {

    @Override
    public void onSolveStart(final RobustLaterationSolver<Point3D> solver) {
        // no action needed
    }

    @Override
    public void onSolveEnd(final RobustLaterationSolver<Point3D> solver) {
        // no action needed
    }

    @Override
    public void onSolveNextIteration(final RobustLaterationSolver<Point3D> solver, final int iteration) {
        // no action needed
    }

    @Override
    public void onSolveProgressChange(final RobustLaterationSolver<Point3D> solver, final float progress) {
        // no action needed
    }

    @Test
    void create_whenMethodProvidedOrDefaulted_returnsSolverOfExpectedMethod() {
        // create with default method
        var solver = RobustLateration3DSolver.create();

        // check
        assertInstanceOf(PROMedSRobustLateration3DSolver.class, solver);

        // create with method

        // RANSAC
        solver = RobustLateration3DSolver.create(RobustEstimatorMethod.RANSAC);

        // check
        assertInstanceOf(RANSACRobustLateration3DSolver.class, solver);

        // LMedS
        solver = RobustLateration3DSolver.create(RobustEstimatorMethod.LMEDS);

        // check
        assertInstanceOf(LMedSRobustLateration3DSolver.class, solver);

        // MSAC
        solver = RobustLateration3DSolver.create(RobustEstimatorMethod.MSAC);

        // check
        assertInstanceOf(MSACRobustLateration3DSolver.class, solver);

        // PROSAC
        solver = RobustLateration3DSolver.create(RobustEstimatorMethod.PROSAC);

        // check
        assertInstanceOf(PROSACRobustLateration3DSolver.class, solver);

        // PROMedS
        solver = RobustLateration3DSolver.create(RobustEstimatorMethod.PROMEDS);

        // check
        assertInstanceOf(PROMedSRobustLateration3DSolver.class, solver);
    }

    /**
     * Checks that the provided position is returned when there are fewer inliers than the non-linear solver
     * requires to refine the solution.
     *
     * @throws Exception if the test cannot be set up.
     */
    @Test
    void attemptRefine_whenTooFewInliers_returnsProvidedPosition() throws Exception {
        final var positions = new Point3D[]{
                new InhomogeneousPoint3D(0.0, 0.0, 0.0),
                new InhomogeneousPoint3D(1.0, 0.0, 0.0),
                new InhomogeneousPoint3D(0.0, 1.0, 0.0),
                new InhomogeneousPoint3D(0.0, 0.0, 1.0)
        };
        final var solver = new RANSACRobustLateration3DSolver();
        solver.setPositionsAndDistances(positions, new double[positions.length]);
        solver.setResultRefined(true);

        final var inliers = new BitSet(positions.length);
        inliers.set(0);
        final var inliersData = mock(InliersData.class);
        when(inliersData.getInliers()).thenReturn(inliers);
        when(inliersData.getNumInliers()).thenReturn(1);
        solver.inliersData = inliersData;

        final var position = new InhomogeneousPoint3D();

        assertSame(position, solver.attemptRefine(position));
        assertNull(solver.getCovariance());
    }
}
