package com.marswars.trajgen;

import java.util.Optional;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Runs trajectory solves on a background thread so the 20 ms robot loop never waits for one.
 *
 * <pre>{@code
 * // when the driver asks to go somewhere
 * request_ = service.request(problem);
 *
 * // every loop
 * request_.poll().ifPresent(result -> { ... follow it, or stay in tractor beam ... });
 * }</pre>
 *
 * <p>One solve runs at a time, and only the newest request matters: asking again cancels the one
 * before it.
 */
public class TrajectoryGenerationService implements AutoCloseable {
    private final SwerveTrajectoryGenerator generator_;
    private final ExecutorService executor_;
    private final AtomicInteger next_id_ = new AtomicInteger(1);
    private Request latest_ = null;

    public TrajectoryGenerationService(SwerveTrajectoryGenerator generator) {
        generator_ = generator;
        executor_ =
                Executors.newSingleThreadExecutor(
                        runnable -> {
                            Thread thread = new Thread(runnable, "TrajGen");
                            // never keep the JVM alive, and never compete with the robot loop
                            thread.setDaemon(true);
                            thread.setPriority(Thread.MIN_PRIORITY);
                            return thread;
                        });
    }

    /**
     * Starts solving in the background and returns at once. Any earlier request is cancelled.
     *
     * @param problem what to solve; do not modify it after this call
     * @return a handle to check each loop for the result
     */
    public synchronized Request request(SwerveTrajectoryProblem problem) {
        if (latest_ != null) {
            latest_.cancel();
        }
        Request request = new Request(next_id_.getAndIncrement());
        latest_ = request;
        executor_.execute(() -> request.run(generator_, problem));
        return request;
    }

    /** Cancels the current solve, if there is one, and stops the background thread. */
    @Override
    public synchronized void close() {
        if (latest_ != null) {
            latest_.cancel();
        }
        executor_.shutdown();
    }

    /** One solve in progress or finished. Safe to use from the robot loop: nothing here blocks. */
    public static final class Request {
        private final int id_;
        private final AtomicBoolean cancelled_ = new AtomicBoolean(false);
        private final long requested_ns_ = System.nanoTime();
        private volatile SwerveTrajectoryResult result_ = null;

        private Request(int id) {
            id_ = id;
        }

        /** Counts up from 1; ties a result in the log to the request that asked for it. */
        public int id() {
            return id_;
        }

        /** True once {@link #poll()} has a result. */
        public boolean isDone() {
            return result_ != null;
        }

        /** The result, once there is one. A cancelled request finishes as CANCELLED. */
        public Optional<SwerveTrajectoryResult> poll() {
            return Optional.ofNullable(result_);
        }

        /** Seconds since this request was made: how far along its trajectory the robot is. */
        public double elapsedSec() {
            return (System.nanoTime() - requested_ns_) * 1e-9;
        }

        /** Stops the solve soon; the result becomes CANCELLED even if it was nearly done. */
        public void cancel() {
            cancelled_.set(true);
        }

        private void run(SwerveTrajectoryGenerator generator, SwerveTrajectoryProblem problem) {
            SwerveTrajectoryResult result;
            if (cancelled_.get()) {
                result = SwerveTrajectoryResult.failure(SolveStatus.CANCELLED, "cancelled", 0, 0);
            } else {
                try {
                    result = generator.solve(problem, cancelled_::get);
                } catch (Throwable t) {
                    // A crashing solver must not take the thread down: later requests need it.
                    result = SwerveTrajectoryResult.failure(SolveStatus.FAILED, t.toString(), 0, 0);
                }
                if (cancelled_.get() && result.status() != SolveStatus.CANCELLED) {
                    result =
                            SwerveTrajectoryResult.failure(
                                    SolveStatus.CANCELLED,
                                    "cancelled",
                                    result.solve_time_sec(),
                                    result.iterations());
                }
            }
            result_ = result;
        }
    }
}
