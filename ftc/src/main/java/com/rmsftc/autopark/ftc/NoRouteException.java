package com.rmsftc.autopark.ftc;

/**
 * Thrown when a park or leave route cannot be built — the start or goal is
 * inside an obstacle, no route exists, or the robot is already clear and
 * there is nothing to drive. Mirrors the 20373 codebase's
 * {@code Field.NoRouteException}.
 */
public class NoRouteException extends IllegalStateException {
    public NoRouteException(String message) {
        super(message);
    }
}
