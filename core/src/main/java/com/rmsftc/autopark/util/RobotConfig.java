package com.rmsftc.autopark.util;

public class RobotConfig {
    final FinalVar botWidth;
    final FinalVar botLength;

    public RobotConfig() {
        this.botWidth = new FinalVar(18);
        this.botLength = new FinalVar(18);
    }

    public void setBotWidth(double width) {
        this.botWidth.set(width);
    }

    public void setBotLength(double length) {
        this.botLength.set(length);
    }

    /** Robot width in inches (default 18). */
    public double getBotWidth() {
        return botWidth.getValue();
    }

    /** Robot length in inches (default 18). */
    public double getBotLength() {
        return botLength.getValue();
    }
}
