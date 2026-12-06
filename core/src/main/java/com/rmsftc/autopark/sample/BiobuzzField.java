package com.rmsftc.autopark.sample;

import com.rmsftc.autopark.leave.FieldPerimeter;
import com.rmsftc.autopark.util.Obstacle;
import com.rmsftc.autopark.util.ParkZone;

/**
 * The BIOBUZZ season field, as the 20373 codebase models it.
 *
 * <p>The field is 141.5x141.5 in. The obstacles are the raw footprints —
 * the park algorithms inflate them for the robot — with the coordinates
 * from the team's {@code FieldCoordinates}: the two hive bases in the
 * middle of the field and the four flowers flush against the perimeter
 * walls.
 *
 * <p>Field-size note: the 20373 {@code FieldCoordinates} migrated
 * from 144x144 to the real 141.5x141.5 field on Dec 5, 2026
 * (6e9ff80), so {@code Constants.Field.SIZE_IN = 141.5} there too,
 * and this class matches it. The flowers sit flush against the
 * walls, so the north and east flowers moved with the boundary
 * (their far edge is 141.5, their near edge 136.6 — the 4.9 in depth
 * from {@code FieldCoordinates} is unchanged); the west and south
 * flowers are unchanged. The hives are centred on the field centre
 * (70.75 ± 24 in: west 43.75–49.75, east 91.75–97.75, y 50–94), per
 * Shlok — in the 144 frame the wall-based and centre-based rules
 * agreed, in the 141.5 frame they diverge by 1.25 in and the centre
 * rule wins.
 *
 * <p>The park algorithms ({@code AStarParkAlgorithm},
 * {@code DijkstraParkAlgorithm}) are built for the real 141.5 in field:
 * the A* grid tiles it in 24 cells per side (each 141.5 / 24 ≈ 5.90 in)
 * and the Dijkstra lattice is 18 / 70.75 / 123.5. The field size is
 * still a constant in each algorithm, not threaded through the
 * {@code ParkAlgorithm} interface — on a different field the grid and
 * lattice would need the size passed in. The follow planners still
 * clamp every route waypoint inside [margin, 141.5 − margin] (see
 * {@code FieldClamp}): the perimeter is a bounds, not an obstacle —
 * there is no wall obstacle, and none is needed.
 */
public final class BiobuzzField {

    /** The real BIOBUZZ field size, inches. */
    public static final double FIELD_SIZE_INCHES = 141.5;

    /** The midline between the alliances: the vertical line x = 70.75,
     * halfway across the field. Verified from the 20373 codebase: the
     * red hive goals sit west (x 58.75) and the blue ones east (x 82.75), the
     * red loading zone is west (x 0–12, y 96–120) and the blue one east
     * (x 129.5–141.5, y 21.5–45.5 — the 141.5-frame point-mirror; see
     * {@link #blueLoadingZone()}), and a {@code PathPoses} comment says
     * the under-hive corridor "stays west of the x=70.75 midpoint" — the
     * alliances split west/east, so the midline is vertical. */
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
            // Hive bases, centred on the field centre (70.75 ± 24 in).
            Obstacle.rect(43.75, 50.0, 49.75, 94.0),   // west hive base
            Obstacle.rect(91.75, 50.0, 97.75, 94.0),   // east hive base
            // Flowers, flush against the perimeter walls.
            Obstacle.rect(0.0, 45.0, 4.9, 51.0),       // west flower
            Obstacle.rect(45.0, 136.6, 51.0, FIELD_SIZE_INCHES), // north flower
            Obstacle.rect(136.6, 93.0, FIELD_SIZE_INCHES, 99.0), // east flower
            Obstacle.rect(93.0, 0.0, 99.0, 4.9),       // south flower
        };
    }

    /** The alliance midline: a 1 in wide rect centred on x = 70.75,
     * running the full height of the field. It is still a plain
     * obstacle, so the planners inflate it like any other — a dead band
     * of roughly ±14 in around x = 70.75 in auto. Open question whether
     * the midline should become a bounds like the walls (a clamp to the
     * start's side instead of an inflated obstacle). */
    public static Obstacle midline() {
        return Obstacle.rect(MIDLINE_X_INCHES - 0.5, 0.0,
                MIDLINE_X_INCHES + 0.5, FIELD_SIZE_INCHES);
    }

    /**
     * The red loading zone: x 0–12, y 96–120 (12x24, west-wall
     * anchored), from the 20373 {@code FieldCoordinates}. Unchanged
     * between the 144 and 141.5 frames — the west wall is the anchor
     * in both. Open question from the 141.5 migration: whether y
     * 96–120 is south- or north-anchored; it affects blue equally,
     * by mirror.
     */
    public static ParkZone redLoadingZone() {
        return new ParkZone(0.0, 96.0, 12.0, 120.0);
    }

    /**
     * The blue loading zone: the point-mirror of red in the real
     * 141.5 frame — (141.5 − x, 141.5 − y) — x 129.5–141.5, y
     * 21.5–45.5, the same 12x24 as red. This matches the live 20373
     * code exactly: the Dec 5, 2026 migration (6e9ff80) updated
     * {@code FieldCoordinates.blueLoadingZone()} from the 144-frame
     * literals (x-min 132, y 24–48) to this mirror, so there is no
     * discrepancy between this preset and the robot code. If the
     * team re-anchors blue in the robot code, this preset follows
     * the robot code, not the other way round.
     */
    public static ParkZone blueLoadingZone() {
        return new ParkZone(129.5, 21.5, FIELD_SIZE_INCHES, 45.5);
    }

    /** Everything a follow route has to avoid: hives, flowers, and —
     * in autonomous only — the midline. The perimeter is NOT in here:
     * the field is a bounds, not an obstacle — the follow planners clamp
     * the route inside it (see {@code FieldClamp}) instead of inflating
     * a wall obstacle, which used to block every start and target within
     * ~14 in of a wall. In teleop the robot may cross to the other side,
     * so the midline is left out. One call, correct by default. */
    public static Obstacle[] allObstacles(boolean autonomous) {
        Obstacle[] base = obstacles();
        int extra = autonomous ? 1 : 0;
        Obstacle[] all = new Obstacle[base.length + extra];
        System.arraycopy(base, 0, all, 0, base.length);
        if (autonomous) {
            all[all.length - 1] = midline();
        }
        return all;
    }
}
