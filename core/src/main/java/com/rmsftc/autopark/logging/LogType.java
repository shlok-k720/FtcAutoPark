package com.rmsftc.autopark.logging;

/**
 * Which part of FtcAutoPark a log event came from: this library's typed
 * label for FTCUtils' Logger. There is no autopark Log wrapper any more
 * — the planners log straight to
 * {@code com.rmsftc.utils.logger.Logger} under this type, e.g.
 * {@code Logger.warn(LogType.AUTOPARK, caption, message)} (the same
 * pattern BehaviorArchitectures' modules use).
 *
 * <p>Quiet by default: Logger only delivers this type's DEBUG/INFO
 * events after it is opted in ({@code Logger.enableType(LogType.AUTOPARK)}).
 * WARN and ERROR always pass, so a quiet configuration never hides a
 * problem — a no-route WARN shows up even if you never enable anything,
 * as long as a Logger sink is attached (on a robot, FTCUtils'
 * telemetry/file sinks; standalone, {@code Logger.attachSink(...)}).
 * Silence the DEBUG plan summaries by leaving the type disabled, or
 * raise the floor with
 * {@code Logger.setMinimumLevel(LogType.AUTOPARK, LogLevel.WARN)}.
 *
 * <p>What gets logged: a WARN whenever a planner gives up or drops
 * something (no route, with the reason; an unreachable target; a
 * {@code NoRouteException} about to be thrown by the ftc module), and
 * a DEBUG one-line summary of each successful plan. Nothing logs per
 * search node or per detection, so it can stay on during a match.
 */
public enum LogType implements com.rmsftc.utils.logger.LogType {
    /** Park / follow / intake / leave planner events. */
    AUTOPARK;

    @Override
    public String label() {
        return name();
    }
}
