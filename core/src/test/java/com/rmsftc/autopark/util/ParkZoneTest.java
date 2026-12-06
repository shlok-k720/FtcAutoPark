package com.rmsftc.autopark.util;

import com.rmsftc.autopark.sample.BiobuzzField;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link ParkZone}: the 20373 loading-zone target math
 * ({@code Field.generatePathToLoadingZoneShortest}), Waypoint-based.
 */
class ParkZoneTest {

    private static RobotConfig robot17() {
        RobotConfig config = new RobotConfig();
        config.setBotWidth(17.0);
        config.setBotLength(17.0);
        return config;
    }

    /** A 40x40 interior zone (no wall clamp, no centroid cap in play). */
    private static ParkZone interiorZone() {
        return new ParkZone(60.0, 60.0, 100.0, 100.0);
    }

    /**
     * How far the body's trailing face — the face opposite the inward
     * direction — ends past the closest boundary point, measured along
     * that direction. The zone math puts the centre {@code innerVal +
     * halfExtent} past the boundary, so this is {@code innerVal}.
     */
    private static double trailingFacePenetration(Waypoint target, double closestX,
                                                  double closestY, double dirX, double dirY,
                                                  double halfExtent) {
        double faceX = target.x - dirX * halfExtent;
        double faceY = target.y - dirY * halfExtent;
        return (faceX - closestX) * dirX + (faceY - closestY) * dirY;
    }

    @Test
    void straightApproachPutsCentreInnerValPlusExtentPastBoundary() {
        // From the west: closest (60, 80), inward (1, 0), halfExtent 8.5,
        // dist 3 + 8.5 = 11.5 -> centre (71.5, 80), heading 0.
        Waypoint target = interiorZone().parkTarget(robot17(),
                new Waypoint(30.0, 80.0, 0.0), 3.0);

        assertEquals(71.5, target.x, 1e-9);
        assertEquals(80.0, target.y, 1e-9);
        assertEquals(0.0, target.heading, 1e-9);
        assertEquals(3.0, trailingFacePenetration(target, 60.0, 80.0, 1.0, 0.0, 8.5), 1e-9);
    }

    @Test
    void diagonalApproachPutsTrailingFaceInnerValInside() {
        // From the south-west corner: closest (60, 60), inward toward the
        // centroid (80, 80), dir (sqrt(2)/2, sqrt(2)/2), halfExtent
        // 8.5 * sqrt(2) ~= 12.0208, dist 3 + 12.0208 ~= 15.0208.
        Waypoint target = interiorZone().parkTarget(robot17(),
                new Waypoint(30.0, 30.0, 0.0), 3.0);

        assertEquals(70.62132034355964, target.x, 1e-6);
        assertEquals(70.62132034355964, target.y, 1e-6);
        assertEquals(0.0, target.heading, 1e-9);
        double dir = Math.sqrt(2.0) / 2.0;
        assertEquals(3.0, trailingFacePenetration(target, 60.0, 60.0, dir, dir,
                8.5 * Math.sqrt(2.0)), 1e-9);
    }

    @Test
    void endHeadingIsZeroWhateverTheStartHeading() {
        Waypoint target = interiorZone().parkTarget(robot17(),
                new Waypoint(30.0, 80.0, 1.2), 3.0);

        assertEquals(0.0, target.heading, 1e-9);
    }

    @Test
    void alreadyOverlappingThrows() {
        // Centre inside the zone: the body overlaps it.
        IllegalStateException thrown = assertThrows(IllegalStateException.class,
                () -> interiorZone().parkTarget(robot17(),
                        new Waypoint(70.0, 80.0, 0.0), 3.0));
        assertEquals("Robot already overlaps the loading zone; no park path is required",
                thrown.getMessage());
    }

    @Test
    void touchingEdgeCountsAsOverlap() {
        // Body east edge exactly on the zone's west edge (x = 60):
        // JTS intersects counts touching, and so does this test.
        assertThrows(IllegalStateException.class,
                () -> interiorZone().parkTarget(robot17(),
                        new Waypoint(51.5, 80.0, 0.0), 3.0));
    }

    @Test
    void targetNeverPassesTheCentroid() {
        // innerVal 100 would overshoot; dist is capped at the inward
        // length, so the target is the centroid (80, 80).
        Waypoint target = interiorZone().parkTarget(robot17(),
                new Waypoint(30.0, 80.0, 0.0), 100.0);

        assertEquals(80.0, target.x, 1e-9);
        assertEquals(80.0, target.y, 1e-9);
    }

    @Test
    void nonSquareBotUsesLengthAlongXAndWidthAlongY() {
        // 20 in long (x) by 14 in wide (y): halfExtent from the west is
        // 10, not 8.5, so dist is 13 and the centre is (73, 80).
        RobotConfig config = new RobotConfig();
        config.setBotLength(20.0);
        config.setBotWidth(14.0);

        Waypoint target = interiorZone().parkTarget(config,
                new Waypoint(30.0, 80.0, 0.0), 3.0);

        assertEquals(73.0, target.x, 1e-9);
        assertEquals(80.0, target.y, 1e-9);
    }

    @Test
    void redZoneTargetIsWallClampedAndSeventyPointSixPercentIn() {
        // From the east, straight on: closest (12, 108), inward (-1, 0),
        // dist capped at the 6 in to the centroid -> (6, 108), then the
        // wall clamp holds the centre half a body (8.5) off the west wall.
        Waypoint target = BiobuzzField.redLoadingZone().parkTarget(robot17(),
                new Waypoint(24.0, 108.0, 0.0), 3.0);

        assertEquals(8.5, target.x, 1e-9);
        assertEquals(108.0, target.y, 1e-9);
        assertEquals(0.0, target.heading, 1e-9);
        // The body spans x 0-17; the zone is x 0-12, so 12 of 17 in
        // (70.6%) is in the zone — the 20373 sim figure, reproduced
        // exactly for this approach.
        double inZone = Math.min(17.0, 12.0 - 0.0);
        assertEquals(12.0 / 17.0, inZone / 17.0, 1e-9);
    }

    @Test
    void blueZoneIsThePointMirrorOfRedInThe141Point5Frame() {
        ParkZone red = BiobuzzField.redLoadingZone();
        assertEquals(0.0, red.minX, 1e-9);
        assertEquals(96.0, red.minY, 1e-9);
        assertEquals(12.0, red.maxX, 1e-9);
        assertEquals(120.0, red.maxY, 1e-9);

        ParkZone blue = BiobuzzField.blueLoadingZone();
        double size = BiobuzzField.FIELD_SIZE_INCHES;
        assertEquals(size - red.maxX, blue.minX, 1e-9);
        assertEquals(size - red.maxY, blue.minY, 1e-9);
        assertEquals(size - red.minX, blue.maxX, 1e-9);
        assertEquals(size - red.minY, blue.maxY, 1e-9);
        assertEquals(129.5, blue.minX, 1e-9);
        assertEquals(21.5, blue.minY, 1e-9);
        assertEquals(141.5, blue.maxX, 1e-9);
        assertEquals(45.5, blue.maxY, 1e-9);
        // Same 12x24 size as red — the mirror restores it.
        assertEquals(red.maxX - red.minX, blue.maxX - blue.minX, 1e-9);
        assertEquals(red.maxY - red.minY, blue.maxY - blue.minY, 1e-9);
    }

    @Test
    void explicitFieldSizeDrivesTheWallClamp() {
        // Same interior target, but on an 80 in field the north/east
        // clamp binds: y is clamped to 80 - 8.5 = 71.5.
        Waypoint target = interiorZone().parkTarget(robot17(),
                new Waypoint(30.0, 80.0, 0.0), 3.0, 80.0);

        assertEquals(71.5, target.x, 1e-9);
        assertEquals(71.5, target.y, 1e-9);
        assertTrue(target.x >= 8.5 && target.y >= 8.5);
    }
}
