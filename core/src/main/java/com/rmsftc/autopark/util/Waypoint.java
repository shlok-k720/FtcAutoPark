package com.rmsftc.autopark.util;

import java.util.Arrays;
import java.util.List;
import java.util.Locale;

public class Waypoint {
    public final double x;
    public final double y;
    public final double heading;

    public Waypoint(double x, double y, double heading) {
        this.x = x;
        this.y = y;
        this.heading = heading;
    }

    public double[] asArray() {
        return new double[] { x, y, heading };
    }

    public List<Double> asList() {
        // Arrays.asList, not List.of: this library targets Java 8.
        return Arrays.asList(x, y, heading);
    }

    @Override
    public String toString() {
        return String.format(Locale.getDefault(Locale.Category.FORMAT), "(%.2f, %.2f, %.2f)", this.x, this.y, this.heading*180/Math.PI);
    }
}
