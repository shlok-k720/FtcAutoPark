package com.rmsftc.autopark.sample;

import com.rmsftc.autopark.leave.FieldPerimeter;
import com.rmsftc.autopark.util.Obstacle;

/**
 * The BIOBUZZ season field, as the 20373 codebase models it.
 *
 * <p>The field is 141.5x141.5 in. The obstacles are the raw footprints —
 * the park algorithms inflate them for the robot — with the coordinates
 * from the team's {@code FieldCoordinates}: the two hive bases in the
 * middle of the field and the four flowers flush against the perimeter
 * walls.
 *
 * <p>Field-size note: the 20373 {@code FieldCoordinates} still models the
 * field as 144x144 ({@code Constants.Field.SIZE_IN = 144.0}), while the
 * real field is 141.5x141.5. This class uses the real 141.5. The flowers
 * sit flush against the walls, so the north and east flowers moved with
 * the boundary (their far edge is 141.5, their near edge 136.6 — the
 * 4.9 in depth from {@code FieldCoordinates} is unchanged); the west
 * and south flowers are unchanged. The hives do NOT touch a wall, so
 * they keep their {@code FieldCoordinates} values (west 45–51, east
 * 93–99, y 50–94) — but that leaves an open question: in the 144 frame
 * the hives are both 45–51 in from their side wall AND 24 in from the
 * centre (72 ± 24), and in the 141.5 frame those two rules diverge by
 * 1.25 in (wall-based east hive would be 90.5–96.5, centre-based
 * 91.75–97.75). The hive midpoint (72) and the field centre (70.75)
 * differ by the same 1.25 in. Shlok to decide which rule the hives
 * follow; until then the values below are the team's own numbers.
 *
 * <p>The park algorithms ({@code AStarParkAlgorithm},
 * {@code DijkstraParkAlgorithm}) still assume the 144 in field (A* grid
 * 6 in / 24 cells per side, Dijkstra lattice 18/72/126), so a park leg
 * can plan up to 2.5 in outside the real 141.5 boundary. Until that
 * grid is fixed, the {@link #walls()} obstacles are what keep a follow
 * route in-field — pass {@link #allObstacles(boolean)} rather than
 * {@link #obstacles()} when the route must stay inside the field.
 */
public final class BiobuzzField {

    /** The real BIOBUZZ field size, inches. */
    public static final double FIELD_SIZE_INCHES = 141.5;

    /** The midline between the alliances: the vertical line x = 70.75,
     * halfway across the field. Verified from the 20373 codebase: the
     * red hive goals sit west (x 60) and the blue ones east (x 84), the
     * red loading zone is west (x 0–12) and the blue one east (x
     * 132–144), and a {@code PathPoses} comment says the under-hive
     * corridor "stays west of the x=72 midpoint" — the alliances split
     * west/east, so the midline is vertical. */
    public static final double MIDLINE_X_INCHES = FIELD_SIZE_INCHES / 2.0;

    private BiobuzzField() {
    }

    /** The field perimeter: the 141.5x141.5 in BIOBUZZ field */
    public static FieldPerimeter perimeter(double buffer) {
        return new FieldPerimeter(0.0, 0.0, FIELD_SIZE_INCHES, FIELD_SIZE_INCHES, buffer);
    }

    /** The field perimeter with a default margin of 3 inches */
    public static FieldPerimeter perimeter() {
        return perimeter(3.0);
    }

    /** The static obstacles: two hive bases and four flowers. */
    public static Obstacle[] obstacles() {
        return new Obstacle[] {
            // Hive bases.
            Obstacle.rect(45.0, 50.0, 51.0, 94.0),   // west hive base
            Obstacle.rect(93.0, 50.0, 99.0, 94.0),   // east hive base
            // Flowers, flush against the perimeter walls.
            Obstacle.rect(0.0, 45.0, 4.9, 51.0),       // west flower
            Obstacle.rect(45.0, 136.6, 51.0, FIELD_SIZE_INCHES), // north flower
            Obstacle.rect(136.6, 93.0, FIELD_SIZE_INCHES, 99.0), // east flower
            Obstacle.rect(93.0, 0.0, 99.0, 4.9),       // south flower
        };
    }

    /** The four perimeter walls, as 1 in thick rects just inside the
     * boundary. The park algorithms inflate obstacles by the robot's
     * half-diagonal plus clearance (about 14 in), so a wall obstacle
     * keeps the robot's centre roughly 14 in from the wall — starts and
     * targets closer than that to a wall cannot be routed while the
     * walls are passed, and are reported unvisited. */
    public static Obstacle[] walls() {
        double s = FIELD_SIZE_INCHES;
        return new Obstacle[] {
            Obstacle.rect(0.0, 0.0, 1.0, s),       // west wall
            Obstacle.rect(s - 1.0, 0.0, s, s),     // east wall
            Obstacle.rect(0.0, 0.0, s, 1.0),       // south wall
            Obstacle.rect(0.0, s - 1.0, s, s),     // north wall
        };
    }

    /** The alliance midline: a 1 in wide rect centred on x = 70.75,
     * running the full height of the field. */
    public static Obstacle midline() {
        return Obstacle.rect(MIDLINE_X_INCHES - 0.5, 0.0,
                MIDLINE_X_INCHES + 0.5, FIELD_SIZE_INCHES);
    }

    /** Everything a follow route has to avoid: hives, flowers, walls,
     * and — in autonomous only — the midline. In teleop the robot may
     * cross to the other side, so the midline is left out. One call,
     * correct by default. */
    public static Obstacle[] allObstacles(boolean autonomous) {
        Obstacle[] base = obstacles();
        Obstacle[] wall = walls();
        int extra = autonomous ? 1 : 0;
        Obstacle[] all = new Obstacle[base.length + wall.length + extra];
        System.arraycopy(base, 0, all, 0, base.length);
        System.arraycopy(wall, 0, all, base.length, wall.length);
        if (autonomous) {
            all[all.length - 1] = midline();
        }
        return all;
    }
}
