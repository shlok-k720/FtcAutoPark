package com.rmsftc.autopark.logging;

import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.BiConsumer;

/**
 * Logging hook for this library. Nothing is logged until a sink is set,
 * so the pure-JVM core needs no logging dependency of its own:
 *
 * <pre>
 * // FTCUtils Logger (levels preserved; LogLevel has the same names).
 * // Prefer this form: it is the only one that keeps WARN a WARN, so a
 * // receiving logger that treats WARN/ERROR specially (FTCUtils'
 * // Logger lets them past its type filter) still sees the severity.
 * Log.setSink((level, caption, message) -&gt;
 *         Logger.log(LogLevel.valueOf(level.name()), caption, message));
 *
 * // Kotlin:
 * // Log.setSink { level, caption, message -&gt;
 * //     Logger.log(LogLevel.valueOf(level.name), caption, message) }
 *
 * // Or any plain (caption, message) consumer. Levels are dropped, so
 * // a no-route WARN arrives with no severity attached:
 * Log.setSink(Logger::log);
 * </pre>
 *
 * <p>What gets logged: a {@link Level#WARN} whenever a planner gives up
 * or drops something (no route, with the reason; an unreachable target;
 * a {@code NoRouteException} about to be thrown by the ftc module), and
 * a {@link Level#DEBUG} one-line summary of each successful plan
 * (waypoint / visited counts). Nothing logs per search node or per
 * detection, so a sink can stay attached during a match. Silence the
 * DEBUG summaries with {@link #setMinLevel(Level)} here, or with the
 * receiving logger's minimum level.
 *
 * <p>The sink is static, so it outlives the OpMode that set it. A sink
 * that captures one OpMode's telemetry keeps writing to it in the next
 * OpMode unless it is removed: call {@link #clearSink()} when the
 * OpMode stops, or keep the handle from {@link #wireLogging(Sink)}
 * and close it there (closing also restores whatever sink was set
 * before, which is what tests want).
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
    private static volatile Level minLevel = Level.DEBUG;

    private Log() {
    }

    /** Sets the sink, replacing any previous one. */
    public static void setSink(Sink sink) {
        Log.sink = sink;
    }

    /**
     * Sets a plain (caption, message) sink — the shape FTCUtils'
     * {@code Logger.log(String, String)} has, so {@code Logger::log}
     * fits directly. Levels are dropped; use {@link #setSink(Sink)}
     * to keep them. Passing {@code null} here is ambiguous between
     * the two overloads; call {@link #clearSink()} instead.
     */
    public static void setSink(BiConsumer<String, String> sink) {
        Log.sink = sink == null ? null
                : (level, caption, message) -> sink.accept(caption, message);
    }

    /** The current sink, or {@code null} when logging is a no-op. */
    public static Sink sink() {
        return sink;
    }

    /** Removes the sink; logging goes back to a no-op. */
    public static void clearSink() {
        Log.sink = null;
    }

    /**
     * Sets the sink and returns a handle that undoes it. Closing the
     * handle restores the sink that was set before this call (possibly
     * none) — unless a newer sink has replaced this one in the
     * meantime, in which case closing does nothing rather than
     * clobbering it. Closing twice is harmless.
     *
     * <pre>
     * // In an OpMode: wire in init(), close in stop().
     * private AutoCloseable logging;
     * // init:  logging = Log.wireLogging((level, caption, message) -&gt; ...);
     * // stop:  logging.close();
     * </pre>
     */
    public static AutoCloseable wireLogging(Sink sink) {
        final Sink previous = Log.sink;
        final Sink installed = sink;
        Log.sink = installed;
        final AtomicBoolean closed = new AtomicBoolean(false);
        return new AutoCloseable() {
            @Override
            public void close() {
                if (closed.compareAndSet(false, true) && Log.sink == installed) {
                    Log.sink = previous;
                }
            }
        };
    }

    /**
     * Plain (caption, message) form of {@link #wireLogging(Sink)};
     * levels are dropped, as with {@link #setSink(BiConsumer)}.
     */
    public static AutoCloseable wireLogging(BiConsumer<String, String> sink) {
        return wireLogging(sink == null ? (Sink) null
                : (level, caption, message) -> sink.accept(caption, message));
    }

    /**
     * Drops events below {@code level} before they reach the sink, so
     * {@code setMinLevel(Level.WARN)} keeps the no-route warnings and
     * silences the DEBUG plan summaries without touching the receiving
     * logger's own settings. Default is {@link Level#DEBUG} (everything
     * passes). {@code null} resets to the default. Like the sink, this
     * is static and persists across OpModes until changed.
     */
    public static void setMinLevel(Level level) {
        minLevel = level == null ? Level.DEBUG : level;
    }

    /** The current minimum level; events below it are dropped. */
    public static Level minLevel() {
        return minLevel;
    }

    /** True when a sink is set, for callers building an expensive message. */
    public static boolean isEnabled() {
        return sink != null;
    }

    /**
     * True when an event at {@code level} would reach the sink: a sink
     * is set and {@code level} is at or above the minimum level. Check
     * this before building an expensive message for that level.
     */
    public static boolean isEnabled(Level level) {
        return sink != null && level != null
                && level.ordinal() >= minLevel.ordinal();
    }

    public static void log(Level level, String caption, String message) {
        Sink current = sink;
        if (current == null || level == null
                || level.ordinal() < minLevel.ordinal()) {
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
