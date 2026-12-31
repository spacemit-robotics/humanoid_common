/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file driver_task.h
 * @brief Request, follow and cancel an action that the driver backend carries out
 *
 * The policy keeps the robot standing while the driver replaces some joint targets.
 * This class only tracks the request and does not depend on the policy type.
 */

#ifndef DRIVER_TASK_H
#define DRIVER_TASK_H

#include <algorithm>
#include <cstdint>
#include <string>

#include "robot_base.h"

namespace behavior_manager {

class DriverTask {
public:
    using Request = robot_base::InteractionRequest;
    using Status = robot_base::InteractionStatus;
    using Phase = Status::Phase;

    static constexpr double kAnswerTimeoutS = 1.0;
    /// A result is shown this long. Sitting down needs an idle action status.
    static constexpr double kResultShownS = 5.0;

    static bool Busy(Phase phase) {
        return phase == Phase::BLEND_IN || phase == Phase::PLAYING ||
            phase == Phase::HOLDING || phase == Phase::BLEND_OUT;
    }

    bool Running() const { return !action_.empty(); }
    const std::string &Action() const { return action_; }
    const std::string &Policy() const { return policy_; }
    /// Sequence 0 means that there is nothing to report yet.
    const Status &GetStatus() const { return status_; }
    /// Repeated in every control command. The driver cancels a task without a request.
    const Request &Outgoing() const { return outgoing_; }
    /// Why the task ended or holds its position. Changes are logged by the caller.
    const std::string &Detail() const { return detail_; }

    void Start(const Request &request, const std::string &policy) {
        outgoing_ = request;
        action_ = request.action;
        policy_ = policy;
        start_sequence_ = last_sequence_ = request.sequence;
        acknowledged_ = answered_other_ = false;
        elapsed_s_ = 0.0;
        detail_.clear();
    }

    void Cancel(uint64_t sequence) {
        outgoing_ = {sequence, Request::Operation::CANCEL, {}};
        last_sequence_ = sequence;
        Answer(sequence, true);
    }

    /// Ends the task for a reason other than an operator request.
    void Withdraw() { outgoing_ = {}; }

    /// Refuses a request. A running task stays visible.
    void Reject(const Request &request) {
        if (Running()) {
            Answer(request.sequence, false);
            return;
        }
        status_ = {request.sequence, false, Phase::REJECTED, 0.0f, request.action};
        elapsed_s_ = 0.0;
    }

    /// Leaving RL ends the task in the driver as well.
    void Abandon() {
        if (Running()) End(Phase::REJECTED, "the RL state was left");
        status_.phase = Phase::IDLE;
        status_.progress = 0.0f;
        status_.action.clear();
    }

    void Update(const Status &feedback, const std::string &detail, double dt) {
        elapsed_s_ += dt;
        if (!Running()) {
            if (!status_.action.empty() && elapsed_s_ >= kResultShownS) Abandon();
            return;
        }
        // The driver reports the last request that it handled, which may be an earlier cancel.
        const bool current = feedback.sequence >= start_sequence_ && feedback.sequence <= last_sequence_;
        if (!current) {
            if (acknowledged_) End(Phase::REJECTED, "the driver dropped the task");
            else if (elapsed_s_ >= kAnswerTimeoutS) End(Phase::REJECTED, "the driver did not answer");
            return;
        }
        if (feedback.phase == Phase::IDLE) {
            // Cancelled before the driver saw the start.
            if (feedback.sequence != start_sequence_) End(Phase::FINISHED, {});
            else End(Phase::REJECTED, "the driver dropped the task");
            return;
        }
        if (feedback.phase == Phase::REJECTED) {
            if (!feedback.request_accepted && !answered_other_) Answer(start_sequence_, false);
            else if (!acknowledged_ && !answered_other_) Answer(start_sequence_, true);
            End(Phase::REJECTED, detail);
            return;
        }
        if (!acknowledged_ && !answered_other_) Answer(start_sequence_, true);
        acknowledged_ = true;
        status_.phase = feedback.phase;
        status_.progress = std::clamp(feedback.progress, 0.0f, 1.0f);
        status_.action = action_;
        detail_ = detail;
        if (feedback.phase == Phase::FINISHED) End(Phase::FINISHED, detail);
    }

private:
    void Answer(uint64_t sequence, bool accepted) {
        status_.sequence = sequence;
        status_.request_accepted = accepted;
        if (!Busy(status_.phase) || status_.action != action_) {
            status_.phase = Phase::BLEND_IN;
            status_.progress = 0.0f;
            status_.action = action_;
        }
        answered_other_ = answered_other_ || sequence != start_sequence_;
    }

    void End(Phase phase, const std::string &detail) {
        // An unanswered start fails here, so its request was not accepted.
        if (!acknowledged_ && !answered_other_ && phase == Phase::REJECTED) {
            if (status_.sequence != start_sequence_) status_.request_accepted = false;
            status_.sequence = start_sequence_;
        }
        status_.phase = phase;
        status_.progress = phase == Phase::FINISHED ? 1.0f : 0.0f;
        status_.action = action_;
        detail_ = detail;
        action_.clear();
        policy_.clear();
        outgoing_ = {};
        elapsed_s_ = 0.0;
    }

    Request outgoing_;
    Status status_;
    std::string action_, policy_, detail_;
    uint64_t start_sequence_ = 0, last_sequence_ = 0;
    bool acknowledged_ = false;    // the driver took over the start request
    bool answered_other_ = false;  // a later request was answered already
    double elapsed_s_ = 0.0;
};

}  // namespace behavior_manager

#endif  // DRIVER_TASK_H
