// Copyright (c) 2011, Willow Garage, Inc.
// Copyright (c) 2019, Open Source Robotics Foundation, Inc.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the copyright holder nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

// Author: David Gossow

// BEGIN TEMPORARY WORKAROUND: interactive_markers 2.5.5 startup and reset ordering.
// Scope: preloaded only into this project's RViz process; installed ROS files stay untouched.
// Remove this file, its CMake target/version pin and launch preload after an upstream client
// passes missing-update recovery, callback-disconnect and direct-mode startup regressions.
// Derived from ros-visualization/interactive_markers tag 2.5.5, interactive_marker_client.cpp.

#include <mutex>
#include <sstream>
#include <interactive_markers/interactive_marker_client.hpp>

namespace interactive_markers
{

constexpr std::size_t MAX_UPDATE_QUEUE_SIZE = 100u;

/** Serialize incoming updates with initialization and rendering. */
void InteractiveMarkerClient::processUpdate(
    visualization_msgs::msg::InteractiveMarkerUpdate::ConstSharedPtr msg)
{
    // Match the mutex used by initialization, reset and RViz queue consumption.
    std::unique_lock<std::recursive_mutex> lock(mutex_);
    // Ignore legacy "keep alive" messages
    if (msg->type == msg->KEEP_ALIVE) {
        RCLCPP_WARN_ONCE(
            logger_,
            "KEEP_ALIVE message ignored. "
            "Servers are no longer expected to publish this type of message.");
        return;
    }

    if (!first_update_ && msg->seq_num != last_update_sequence_number_ + 1) {
        std::ostringstream oss;
        oss << "Update sequence number is out of order. " << last_update_sequence_number_ + 1 <<
            " (expected) vs. " << msg->seq_num << " (received)";
        updateStatus(STATUS_WARN, oss.str());
        // Change state to STATE_IDLE to cause reset
        changeState(STATE_IDLE);
        return;
    }

    updateStatus(
        STATUS_DEBUG, "Received update with sequence number " + std::to_string(msg->seq_num));

    first_update_ = false;
    last_update_sequence_number_ = msg->seq_num;

    if (update_queue_.size() > MAX_UPDATE_QUEUE_SIZE) {
        updateStatus(
            STATUS_WARN,
            "Update queue too large. Erasing message with sequence number " +
            std::to_string(update_queue_.begin()->msg->seq_num));
        update_queue_.pop_back();
    }

    update_queue_.push_front(
        UpdateMessageContext(
            tf_buffer_core_, target_frame_, msg, enable_autocomplete_transparency_));
}

/** Require a continuous update sequence after the initialization snapshot. */
bool InteractiveMarkerClient::checkInitializeFinished()
{
    std::unique_lock<std::recursive_mutex> lock(mutex_);
    if (!initial_response_msg_) {
        // We haven't received a response yet, check for timeout
        if ((clock_->now() - request_time_) > request_timeout_) {
            updateStatus(
                STATUS_WARN, "Did not receive response with interactive markers, resending request...");
            requestInteractiveMarkers();
        }

        return false;
    }

    const uint64_t & response_sequence_number = initial_response_msg_->msg->sequence_number;
    if (!initial_response_msg_->isReady()) {
        updateStatus(STATUS_DEBUG, "Initialization: Waiting for TF info");
        return false;
    }

    // Prune old update messages
    while (!update_queue_.empty() && update_queue_.back().msg->seq_num <= response_sequence_number) {
        updateStatus(
            STATUS_DEBUG,
            "Omitting update with sequence number " + std::to_string(update_queue_.back().msg->seq_num));
        update_queue_.pop_back();
    }

    // A subscriber can miss the creation message while the snapshot request is in flight.
    // Resynchronize before delivering a pose for a marker absent from the snapshot.
    if (!update_queue_.empty() &&
        update_queue_.back().msg->seq_num != response_sequence_number + 1)
    {
        updateStatus(STATUS_WARN, "Missed initial marker updates; requesting full state");
        changeState(STATE_IDLE);
        return false;
    }
    if (update_queue_.empty()) {
        // Validate the first subsequent update against the snapshot, too.
        first_update_ = false;
        last_update_sequence_number_ = response_sequence_number;
    }

    if (initialize_callback_) {
        initialize_callback_(initial_response_msg_->msg);
    }

    updateStatus(STATUS_DEBUG, "Initialized");

    return state_ == STATE_INITIALIZE;
}

/** Deliver updates safely even when the display callback resets the client. */
void InteractiveMarkerClient::pushUpdates()
{
    std::unique_lock<std::recursive_mutex> lock(mutex_);
    while (!update_queue_.empty() && update_queue_.back().isReady()) {
        visualization_msgs::msg::InteractiveMarkerUpdate::SharedPtr msg = update_queue_.back().msg;
        // The display callback may disconnect and clear this same queue.
        // Remove the current entry first, keeping the message alive locally.
        update_queue_.pop_back();
        updateStatus(
            STATUS_DEBUG, "Pushing update with sequence number " + std::to_string(msg->seq_num));
        if (update_callback_) {
            update_callback_(msg);
        }
        if (state_ != STATE_RUNNING) {
            return;
        }
    }
}

}  // namespace interactive_markers

// END TEMPORARY WORKAROUND.
