package com.rmsftc.autopark.follow;

import java.util.Objects;

/**
 * One ball/pollen detection from a ball camera, in the camera's own frame.
 *
 * <p>This is deliberately camera-agnostic: it holds only the four numbers any
 * Limelight-style detector reports, so the same type works for the current
 * Limelight, the future Limelight-at-the-intake-base mount, and an ArduCam
 * detector. It carries no camera geometry — the lens height and mount angle
 * live with the caller (see {@code CameraMount} in {@link IntakeBallPath}),
 * so one detection list can be re-projected under a different mount without
 * re-detecting.
 *
 * <p>Units: confidence and target area are percentages (0–100) as reported by
 * the detector; targetX/targetY are degrees from the camera boresight
 * (positive X = to the camera's right, positive Y = above the boresight —
 * the Limelight convention). The optional label is the detector's class name
 * (e.g. "pollen"); a colour pipeline reports no class, so it is null, and
 * the planner accepts unlabeled detections unless the tunables name a label
 * set.
 */
public final class BallDetection {
    public final double confidencePercent;
    public final double targetAreaPercent;
    public final double targetXDegrees;
    public final double targetYDegrees;
    public final String label;

    public BallDetection(double confidencePercent, double targetAreaPercent,
                         double targetXDegrees, double targetYDegrees) {
        this(confidencePercent, targetAreaPercent, targetXDegrees, targetYDegrees, null);
    }

    public BallDetection(double confidencePercent, double targetAreaPercent,
                         double targetXDegrees, double targetYDegrees, String label) {
        this.confidencePercent = confidencePercent;
        this.targetAreaPercent = targetAreaPercent;
        this.targetXDegrees = targetXDegrees;
        this.targetYDegrees = targetYDegrees;
        this.label = label;
    }

    @Override
    public boolean equals(Object o) {
        if (this == o) return true;
        if (!(o instanceof BallDetection)) return false;
        BallDetection other = (BallDetection) o;
        return Double.compare(confidencePercent, other.confidencePercent) == 0
                && Double.compare(targetAreaPercent, other.targetAreaPercent) == 0
                && Double.compare(targetXDegrees, other.targetXDegrees) == 0
                && Double.compare(targetYDegrees, other.targetYDegrees) == 0
                && Objects.equals(label, other.label);
    }

    @Override
    public int hashCode() {
        return Objects.hash(confidencePercent, targetAreaPercent, targetXDegrees, targetYDegrees, label);
    }

    @Override
    public String toString() {
        return "BallDetection{conf=" + confidencePercent + ", area=" + targetAreaPercent
                + ", tx=" + targetXDegrees + ", ty=" + targetYDegrees
                + ", label=" + label + "}";
    }
}
