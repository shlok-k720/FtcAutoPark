package com.rmsftc.autopark.logging;

import java.util.function.BiConsumer;

/**
 * Logging hook for this library. Nothing is logged until a sink is set,
 * so the pure-JVM core needs no logging dependency of its own:
 *
 * <pre>
 * // FTCUtils Logger (levels preserved; LogLevel has the same names):
 * Log.setSink((level, caption, message) -&gt;
 *         Logger.log(LogLevel.valueOf(level.name()), caption, message));
 *
 * // Or any plain (caption, message) consumer, levels dropped:
 * Log.setSink(Logger::log);
 * </pre>
 *
 * <p>What gets logged: a {@link Level#WARN} whenever a planner gives up
 * or drops something (no route, with the reason; an unreachable target;
 * a {@code NoRouteException} about to be thrown by the ftc module), and
 * a {@link Level#DEBUG} one-line summary of each successful plan
 * (waypoint / visited counts). Nothing logs per search node or per
 * detection, so a sink can stay attached during a match; use the
 * receiving logger's minimum level to silence the DEBUG summaries.
 *
 * <p>A sink that throws never breaks planning: its exception is
 * swallowed, the same contract FTCUtils' {@code Logger} gives its sinks.
 */
public final class Log {

    /** Severity of a log event, lowest to highest. Names match FTCUtils' {@code LogLevel}. */
    public enum Level {
        DEBUG,
        INFO,
        WARN,
        ERROR
    }

    /** Receives log events. Set one with {@link #setSink(Sink)}. */
    public interface Sink {
        void log(Level level, String caption, String message);
    }

    private static volatile Sink sink;

    private Log() {
    }

    /** Sets the sink. */
    public static void setSink(Sink sink) {
        Log.sink = sink;
    }

    /** Removes the sink; logging goes back to a no-op. */
    public static void clearSink() {
        Log.sink = null;
    }

    /**
     * Sets a plain (caption, message) sink — the shape FTCUtils'
     * {@code Logger.log(String, String)} has, so {@code Logger::log}
     * fits directly. Levels are dropped; use {@link #setSink(Sink)}
     * to keep them.
     */
    public static void setSink(BiConsumer<String, String> sink) {
        Log.sink = sink == null ? null
                : (level, caption, message) -> sink.accept(caption, message);
    }

    /** True when a sink is set, for callers building an expensive message. */
    public static boolean isEnabled() {
        return sink != null;
    }

    public static void log(Level level, String caption, String message) {
        Sink current = sink;
        if (current == null) {
            return;
        }
        try {
            current.log(level, caption, message);
        } catch (RuntimeException ignored) {
            // A broken sink must not break the planner.
        }
    }

    public static void debug(String caption, String message) {
        log(Level.DEBUG, caption, message);
    }

    public static void info(String caption, String message) {
        log(Level.INFO, caption, message);
    }

    public static void warn(String caption, String message) {
        log(Level.WARN, caption, message);
    }

    public static void error(String caption, String message) {
        log(Level.ERROR, caption, message);
    }
}
