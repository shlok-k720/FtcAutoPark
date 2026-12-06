package com.rmsftc.autopark.util;

/**
 * An axis-aligned rectangular park zone on the field — a loading zone,
 * in BIOBUZZ terms — and the target-centre math for parking in it.
 *
 * <p>Ported from the 20373 codebase's {@code
 * Field.generatePathToLoadingZoneShortest} (TeamCode
 * {@code util/game/Field.java}): from the closest point on the zone
 * to the robot centre, move toward the zone centroid by {@code
 * innerVal} plus the body's extent along that inward direction, so
 * the body's trailing face — the face opposite the inward direction
 * — ends {@code innerVal} inside the boundary. (The 20373 comment
 * calls that face the leading face; the code moves the centre by
 * {@code innerVal + halfExtent}, which puts the trailing face {@code
 * innerVal} in and the face that entered first {@code innerVal + 2 *
 * halfExtent} in, before the centroid cap and the wall clamp below.)
 * The move is capped at the centroid — the target never passes it —
 * and the centre is then wall-clamped so the body never targets
 * through a field wall. The end heading is always 0.
 *
 * <p>The 20373 call site ({@code Robot.moveToParkZone}) uses {@code
 * innerVal = 3} ("TODO TUNE INNER VAL", was 8); 3 in is the starting
 * value for callers here too. In the team's sim this put ~70.6% of a
 * 17-in body inside the 12-in-wide red zone from every approach
 * tested — the most that fits, since the wall clamp holds the centre
 * half a body off the wall (12 in of 17 in in the zone). That figure
 * is a sim prior from the team's code, not a guarantee of this
 * method. The trailing-face statement above is exact on its own
 * terms, before the centroid cap and the wall clamp bind.
 *
 * <p>No JTS is needed here: for an axis-aligned rect the closest
 * point is a clamp, the centroid is the midpoint, and overlap is a
 * rect-rect test. The overlap test counts edge-touching as overlap,
 * matching JTS {@code intersects} as the 20373 code uses it.
 */
public final class ParkZone {

    /** The real BIOBUZZ field size, inches — the wall clamp's field. */
    public static final double FIELD_SIZE_INCHES = 141.5;

    /** Below this, an inward direction is treated as zero (as in 20373). */
    private static final double EPSILON = 1e-9;

    /** West (min-x) edge, inches. */
    public final double minX;
    /** South (min-y) edge, inches. */
    public final double minY;
    /** East (max-x) edge, inches. */
    public final double maxX;
    /** North (max-y) edge, inches. */
    public final double maxY;

    /**
     * @throws IllegalArgumentException if the rect is empty or inverted
     *         ({@code minX >= maxX} or {@code minY >= maxY}).
     */
    public ParkZone(double minX, double minY, double maxX, double maxY) {
        if (!(minX < maxX) || !(minY < maxY)) {
            throw new IllegalArgumentException(
                    "ParkZone needs minX < maxX and minY < maxY, got ("
                            + minX + ", " + minY + ") to (" + maxX + ", " + maxY + ")");
        }
        this.minX = minX;
        this.minY = minY;
        this.maxX = maxX;
        this.maxY = maxY;
    }

    /** The zone's centroid x. */
    public double centroidX() {
        return (minX + maxX) / 2.0;
    }

    /** The zone's centroid y. */
    public double centroidY() {
        return (minY + maxY) / 2.0;
    }

    /**
     * True when the robot's axis-aligned body rect (centre {@code
     * start}, {@code botLength} along x, {@code botWidth} along y)
     * overlaps this zone, edge-touching included.
     */
    public boolean overlapsRobot(RobotConfig config, Waypoint start) {
        if (config == null) {
            throw new NullPointerException("config");
        }
        if (start == null) {
            throw new NullPointerException("start");
        }
        double halfLength = config.getBotLength() / 2.0;
        double halfWidth = config.getBotWidth() / 2.0;
        return start.x - halfLength <= maxX
                && start.x + halfLength >= minX
                && start.y - halfWidth <= maxY
                && start.y + halfWidth >= minY;
    }

    /**
     * The park target for a robot at {@code start}: the centre
     * {@link Waypoint} (heading 0) implementing the 20373 zone math
     * above, wall-clamped to the 141.5 in field.
     *
     * @throws IllegalStateException (message as in 20373) when the
     *         robot already overlaps the zone — no park path is required.
     */
    public Waypoint parkTarget(RobotConfig config, Waypoint start, double innerVal) {
        return parkTarget(config, start, innerVal, FIELD_SIZE_INCHES);
    }

    /**
     * Same, with an explicit field size for the wall clamp (the
     * 3-argument form is the 141.5 in BIOBUZZ field).
     *
     * @throws IllegalStateException (message as in 20373) when the
     *         robot already overlaps the zone — no park path is required.
     */
    public Waypoint parkTarget(RobotConfig config, Waypoint start, double innerVal,
                               double fieldSizeInches) {
        if (config == null) {
            throw new NullPointerException("config");
        }
        if (start == null) {
            throw new NullPointerException("start");
        }
        if (overlapsRobot(config, start)) {
            throw new IllegalStateException(
                    "Robot already overlaps the loading zone; no park path is required");
        }

        // Closest point on the zone to the robot centre (a clamp, for a rect).
        double closestX = clamp(start.x, minX, maxX);
        double closestY = clamp(start.y, minY, maxY);

        // Inward direction: closest point -> centroid; if that is zero
        // (closest point is the centroid), fall back to the direction
        // from the robot to the closest point, as in 20373.
        double inwardX = centroidX() - closestX;
        double inwardY = centroidY() - closestY;
        double inwardLen = Math.hypot(inwardX, inwardY);
        if (inwardLen < EPSILON) {
            inwardX = closestX - start.x;
            inwardY = closestY - start.y;
            inwardLen = Math.hypot(inwardX, inwardY);
        }

        double targetX = closestX;
        double targetY = closestY;
        if (inwardLen >= EPSILON) {
            double dirX = inwardX / inwardLen;
            double dirY = inwardY / inwardLen;
            // Extent of the (axis-aligned) robot rectangle along the
            // inward direction: how far the leading face is from the centre.
            double halfExtent = (config.getBotLength() / 2.0) * Math.abs(dirX)
                    + (config.getBotWidth() / 2.0) * Math.abs(dirY);
            double dist = Math.min(innerVal + halfExtent, inwardLen);
            targetX += dirX * dist;
            targetY += dirY * dist;
        }

        // Keep the whole body on the field: the centre stays half a
        // robot from each wall (botLength along x, botWidth along y).
        double halfLength = config.getBotLength() / 2.0;
        double halfWidth = config.getBotWidth() / 2.0;
        targetX = clamp(targetX, halfLength, fieldSizeInches - halfLength);
        targetY = clamp(targetY, halfWidth, fieldSizeInches - halfWidth);

        return new Waypoint(targetX, targetY, 0.0);
    }

    private static double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }
}
