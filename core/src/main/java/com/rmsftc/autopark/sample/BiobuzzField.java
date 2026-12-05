package com.rmsftc.autopark.sample;

import com.rmsftc.autopark.leave.FieldPerimeter;
import com.rmsftc.autopark.util.Obstacle;

/**
 * The BIOBUZZ season field, as the 20373 codebase models it.
 *
 * <p>The obstacles are the raw footprints — the park algorithms inflate
 * them for the robot — with the coordinates from the team's {@code
 * FieldCoordinates}: the two hive bases in the middle of the field and
 * the four flowers flush against the perimeter walls.
 */
public final class BiobuzzField {

    private BiobuzzField() {
    }

    /** The field perimeter: the 144x144 in BIOBUZZ field */
    public static FieldPerimeter perimeter(double buffer) {
        return new FieldPerimeter(0.0, 0.0, 144.0, 144.0, buffer);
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
            Obstacle.rect(0.0, 45.0, 4.9, 51.0),     // west flower
            Obstacle.rect(45.0, 139.1, 51.0, 144.0), // north flower
            Obstacle.rect(139.1, 93.0, 144.0, 99.0), // east flower
            Obstacle.rect(93.0, 0.0, 99.0, 4.9),     // south flower
        };
    }
}
