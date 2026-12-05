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
    
}
