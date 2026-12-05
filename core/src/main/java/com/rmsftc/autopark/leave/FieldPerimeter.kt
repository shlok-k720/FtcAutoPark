package com.rmsftc.autopark.leave

/**
 * The field rectangle a robot must leave, plus the buffer that decides when
 * it counts as touching a wall.
 *
 * <p>The robot counts as touching while its footprint edge is strictly
 * within [bufferIn] of any wall — the same rule as the 20373 codebase's
 * `LeaveZone` (there the field was the hardcoded 144x144 square and the
 * buffer the `WALL_MARGIN_IN` constant). Here both are parameters, so the
 * same leave logic works on any field: pass the field bounds and the
 * clearance you want. [BIOBUZZ] is the 144x144 BIOBUZZ field with the
 * 3 in margin the team runs.
 */
class FieldPerimeter(
    /** West wall x, in field inches. */
    val minX: Double,
    /** South wall y, in field inches. */
    val minY: Double,
    /** East wall x, in field inches. */
    val maxX: Double,
    /** North wall y, in field inches. */
    val maxY: Double,
    /** Extra buffer (in) on top of the robot's half-size: the robot counts
     * as touching a wall while its footprint edge is strictly within this
     * far of the wall. */
    val bufferIn: Double
) {
    /** Square field with its lower-left corner at the origin. */
    constructor(sizeIn: Double, bufferIn: Double) : this(0.0, 0.0, sizeIn, sizeIn, bufferIn)

    val width: Double get() = maxX - minX
    val height: Double get() = maxY - minY

    companion object {
        /** The BIOBUZZ field: 144x144 in, 3 in wall margin. */
        @JvmField
        val BIOBUZZ: FieldPerimeter = FieldPerimeter(144.0, 3.0)
    }
}
