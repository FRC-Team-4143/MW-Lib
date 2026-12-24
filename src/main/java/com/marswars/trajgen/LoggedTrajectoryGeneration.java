package com.marswars.trajgen;

import com.marswars.logging.MwLog;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;

/**
 * The replay-safe way for a subsystem to use {@link TrajectoryGenerationService}.
 *
 * <p>Call {@link #request} when a path is wanted and {@link #update} once every loop. On the robot
 * the solve runs in the background and its result is logged as an input on the loop it arrives. In
 * replay nothing is solved: {@code update} hands back the logged result on the same loop it
 * arrived on the robot, so the code that follows the path behaves identically.
 */
public class LoggedTrajectoryGeneration {
    private final String log_key_;
    private final TrajectoryGenerationService service_;
    private final TrajGenInputsAutoLogged inputs_ = new TrajGenInputsAutoLogged();
    private TrajectoryGenerationService.Request pending_ = null;
    private int last_finished_id_ = 0;

    /**
     * @param log_key where the inputs go in the log, e.g. {@code "Swerve/TrajGen"}
     * @param service the background solver; never used in replay
     */
    public LoggedTrajectoryGeneration(String log_key, TrajectoryGenerationService service) {
        log_key_ = log_key;
        service_ = service;
    }

    /** Starts a solve, replacing any solve still in progress. Does nothing in replay. */
    public void request(SwerveTrajectoryProblem problem) {
        if (MwLog.isReplay()) {
            return;
        }
        pending_ = service_.request(problem);
    }

    /** Forgets the solve in progress: its result will never be delivered. */
    public void cancel() {
        if (pending_ != null) {
            pending_.cancel();
            pending_ = null;
        }
    }

    /**
     * Call once per loop.
     *
     * @return the result of the latest request, on the one loop it arrives; otherwise empty
     */
    public Optional<SwerveTrajectoryResult> update() {
        if (!MwLog.isReplay()) {
            TrajGenInputsCodec.clear(inputs_);
            if (pending_ != null && pending_.isDone()) {
                TrajGenInputsCodec.write(pending_.id(), pending_.poll().orElseThrow(), inputs_);
                pending_ = null;
            }
        }
        Logger.processInputs(log_key_, inputs_);

        // Built from the inputs on the robot and in replay alike, so both run the same code.
        Optional<SwerveTrajectoryResult> result = TrajGenInputsCodec.read(inputs_);
        if (result.isPresent()) {
            last_finished_id_ = inputs_.finishedRequestId;
        }
        return result;
    }

    /** Id of the most recent request whose result was delivered, or 0 if none yet. */
    public int lastFinishedRequestId() {
        return last_finished_id_;
    }

    /** True from {@link #request} until its result is delivered. Always false in replay. */
    public boolean isSolving() {
        return pending_ != null;
    }
}
