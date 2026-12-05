package com.rmsftc.autopark.sample;

import com.rmsftc.autopark.util.Obstacle;

import org.junit.jupiter.api.Test;

import org.locationtech.jts.geom.Envelope;
import org.locationtech.jts.geom.Geometry;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** Tests for {@link BiobuzzField}: centre-based hives, no wall obstacles. */
class BiobuzzFieldTest {

    /** True for a 1 in perimeter-wall rect (any of the four sides). */
    private static boolean isWall(Geometry geometry) {
        Envelope e = geometry.getEnvelopeInternal();
        double s = BiobuzzField.FIELD_SIZE_INCHES;
        return (e.getMinX() == 0.0 && e.getMaxX() == 1.0
                && e.getMinY() == 0.0 && e.getMaxY() == s)
                || (e.getMinX() == s - 1.0 && e.getMaxX() == s
                && e.getMinY() == 0.0 && e.getMaxY() == s)
                || (e.getMinX() == 0.0 && e.getMaxX() == s
                && e.getMinY() == 0.0 && e.getMaxY() == 1.0)
                || (e.getMinX() == 0.0 && e.getMaxX() == s
                && e.getMinY() == s - 1.0 && e.getMaxY() == s);
    }

    @Test
    void hivesAreCentredOnTheFieldCentre() {
        // Centres at 70.75 ± 24 in (46.75 / 94.75), 6 in wide, y 50–94.
        Obstacle[] obstacles = BiobuzzField.obstacles();
        Envelope west = obstacles[0].geometry().getEnvelopeInternal();
        assertEquals(43.75, west.getMinX(), 1e-9);
        assertEquals(49.75, west.getMaxX(), 1e-9);
        assertEquals(50.0, west.getMinY(), 1e-9);
        assertEquals(94.0, west.getMaxY(), 1e-9);
        assertEquals(46.75, (west.getMinX() + west.getMaxX()) / 2.0, 1e-9);
        Envelope east = obstacles[1].geometry().getEnvelopeInternal();
        assertEquals(91.75, east.getMinX(), 1e-9);
        assertEquals(97.75, east.getMaxX(), 1e-9);
        assertEquals(50.0, east.getMinY(), 1e-9);
        assertEquals(94.0, east.getMaxY(), 1e-9);
        assertEquals(94.75, (east.getMinX() + east.getMaxX()) / 2.0, 1e-9);
    }

    @Test
    void allObstaclesHasNoWalls() {
        // Teleop: 2 hives + 4 flowers, and no wall rect among them.
        Obstacle[] all = BiobuzzField.allObstacles(false);
        assertEquals(6, all.length);
        for (Obstacle obstacle : all) {
            assertTrue(!isWall(obstacle.geometry()),
                    "allObstacles contains a wall");
        }
    }

    @Test
    void allObstaclesInAutoHasMidlineButNoWalls() {
        // Auto: the same 6, plus the midline — still no walls.
        Obstacle[] all = BiobuzzField.allObstacles(true);
        assertEquals(7, all.length);
        boolean hasMidline = false;
        for (Obstacle obstacle : all) {
            assertTrue(!isWall(obstacle.geometry()),
                    "allObstacles contains a wall");
            Envelope e = obstacle.geometry().getEnvelopeInternal();
            if (e.getMinX() == 70.25 && e.getMaxX() == 71.25) {
                hasMidline = true;
            }
        }
        assertTrue(hasMidline, "auto obstacles lack the midline");
    }
}
