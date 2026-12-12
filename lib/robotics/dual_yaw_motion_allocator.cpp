#include <robotics/gimbal/dual_yaw_motion_allocator.hpp>

#include <algorithm>
#include <cerrno>
#include <cmath>

namespace skywalker::robotics {
namespace {
// Continuous soft dead band: zero inside the dead band, then a linear ramp.
float softDeadband(float error, float deadband) {
    return std::copysign(std::max(std::fabs(error) - deadband, 0.0f), error);
}

constexpr float kTwoPi = 6.28318530717958647692f;

// Conservative stopping distance for an outward rate `v`:
// one reaction delay with the worst-case outward acceleration, then a full
// deceleration at the measured worst-case braking capability.
float outwardBrakingDistance(float rate, const DualYawAllocatorConfig &config) {
    const float delay = config.brake_delay_s;
    const float delay_rate = rate + config.brake_outward_acceleration_rad_s2 * delay;
    return rate * delay + 0.5f * config.brake_outward_acceleration_rad_s2 * delay * delay +
           delay_rate * delay_rate / (2 * config.brake_deceleration_rad_s2);
}

// Largest outward rate whose braking distance still fits into `distance`.
float safeOutwardRate(float distance, const DualYawAllocatorConfig &config, float capability) {
    if (!(distance > 0) || !(capability > 0))
        return 0;
    if (outwardBrakingDistance(0, config) > distance)
        return 0;
    if (outwardBrakingDistance(capability, config) <= distance)
        return capability;
    float low = 0, high = capability;
    for (int i = 0; i < 24; ++i) {
        const float middle = 0.5f * (low + high);
        if (outwardBrakingDistance(middle, config) <= distance)
            low = middle;
        else
            high = middle;
    }
    return low;
}
} // namespace

int DualYawMotionAllocator::validate() const {
    const auto &c = config_;
    const bool finite = std::isfinite(c.joint_center_rad) && std::isfinite(c.joint_min_rad) &&
                        std::isfinite(c.joint_max_rad) && std::isfinite(c.joint_margin_rad) &&
                        std::isfinite(c.joint_tolerance_rad) && std::isfinite(c.joint_rate_max_rad_s) &&
                        std::isfinite(c.head_rate_max_rad_s) && std::isfinite(c.head_acceleration_max_rad_s2) &&
                        std::isfinite(c.head_jerk_max_rad_s3) && std::isfinite(c.head_steady_rate_max_rad_s) &&
                        std::isfinite(c.big_intent_max_rad_s) && std::isfinite(c.big_acceleration_max_rad_s2) &&
                        std::isfinite(c.big_jerk_max_rad_s3) && std::isfinite(c.big_track_gain_s_inv) &&
                        std::isfinite(c.slow_tau_s) && std::isfinite(c.vision_slow_tau_s) &&
                        std::isfinite(c.vision_angle_gain_s_inv) &&
                        std::isfinite(c.joint_acceleration_max_pos_rad_s2) &&
                        std::isfinite(c.joint_acceleration_max_neg_rad_s2) && std::isfinite(c.center_deadband_rad) &&
                        std::isfinite(c.center_kp_rad_s_per_rad) && std::isfinite(c.center_rate_max_rad_s) &&
                        std::isfinite(c.brake_delay_s) && std::isfinite(c.brake_outward_acceleration_rad_s2) &&
                        std::isfinite(c.brake_deceleration_rad_s2) && std::isfinite(c.tracking_error_rad_s) &&
                        std::isfinite(c.tracking_budget_scale_min) && std::isfinite(c.tracking_budget_slew_per_s) &&
                        std::isfinite(c.still_rate_epsilon_rad_s) &&
                        std::isfinite(c.still_acceleration_epsilon_rad_s2) &&
                        std::isfinite(c.head_angle_lead_max_rad) && std::isfinite(c.brake_release_scale) &&
                        std::isfinite(c.vision_center_deadband_rad) && std::isfinite(c.center_high_threshold_rad) &&
                        std::isfinite(c.center_high_kp_rad_s_per_rad);
    if (!finite || std::fabs(c.joint_direction) != 1 || !(c.joint_margin_rad >= 0) || !(c.joint_tolerance_rad >= 0) ||
        !(c.head_rate_max_rad_s > 0) || !(c.head_acceleration_max_rad_s2 > 0) || !(c.head_jerk_max_rad_s3 >= 0) ||
        !(c.head_steady_rate_max_rad_s > 0) || c.head_steady_rate_max_rad_s > c.head_rate_max_rad_s ||
        !(c.joint_rate_max_rad_s > 0) || !(c.big_intent_max_rad_s > 0) || !(c.big_acceleration_max_rad_s2 > 0) ||
        !(c.big_jerk_max_rad_s3 >= 0) || !(c.big_track_gain_s_inv >= 0) || !(c.slow_tau_s > 0) ||
        !(c.vision_slow_tau_s > 0) || !(c.vision_angle_gain_s_inv > 0) || !(c.joint_acceleration_max_pos_rad_s2 > 0) ||
        !(c.joint_acceleration_max_neg_rad_s2 > 0) || !(c.center_deadband_rad >= 0) ||
        !(c.center_kp_rad_s_per_rad > 0) || !(c.center_rate_max_rad_s > 0) || !(c.center_high_threshold_rad >= 0) ||
        !(c.center_high_kp_rad_s_per_rad >= 0) || !(c.brake_delay_s >= 0) ||
        !(c.brake_outward_acceleration_rad_s2 >= 0) || !(c.brake_deceleration_rad_s2 > 0) ||
        !(c.tracking_error_rad_s > 0) || !(c.tracking_budget_scale_min > 0) || c.tracking_budget_scale_min > 1 ||
        !(c.tracking_budget_slew_per_s > 0) || !(c.still_rate_epsilon_rad_s >= 0) ||
        !(c.still_acceleration_epsilon_rad_s2 >= 0) || c.head_angle_lead_max_rad < 0 ||
        c.head_angle_lead_max_rad > kTwoPi * 0.5f || !(c.brake_release_scale > 0) || c.brake_release_scale > 1 ||
        !c.feedback_timeout_us || !c.source_timeout_us || !c.max_cycle_us)
        return -EINVAL;
    return c.joint_center_rad > c.joint_min_rad && c.joint_center_rad < c.joint_max_rad ? 0 : -EINVAL;
}

void DualYawMotionAllocator::dropPlans() {
    head_intent_ = {};
    head_ = {};
    big_ = {};
    slow_rad_s_ = 0;
    center_error_rad_ = 0;
    head_angle_plan_rad_ = 0;
    joint_position_plan_rad_ = 0;
    vision_epoch_ = 0;
    vision_seeded_ = false;
    budget_scale_ = 1;
    tracking_limited_ = false;
    still_latched_ = true;
    initialized_ = false;
    over_pos_ = over_neg_ = false;
    last_reseed_us_ = 0;
}

void DualYawMotionAllocator::reset() {
    dropPlans();
    previous_us_ = 0;
}

DualYawAllocatorOutput DualYawMotionAllocator::update(const DualYawAllocatorInputs &in, core::TimeUs now) {
    DualYawAllocatorOutput out{};
    const auto previous = previous_us_;
    previous_us_ = now;
    const auto &c = config_;
    // Every rejected cycle drops the plans: a stale prerequisite must never be
    // followed by a deferred motion when the channel recovers.
    if (validate() < 0) {
        dropPlans();
        out.reason = WaitReason::Configuration;
        return out;
    }
    if (!in.enabled) {
        dropPlans();
        out.reason = WaitReason::Command;
        return out;
    }
    if (!std::isfinite(in.joint_rad) || !std::isfinite(in.joint_rate_rad_s) ||
        (in.head_angle_valid && !std::isfinite(in.head_angle_measured_rad)) ||
        !core::fresh(in.joint_stamp, now, c.feedback_timeout_us)) {
        // Without a joint measurement neither the travel envelope nor the
        // degraded path can be protected.
        dropPlans();
        out.reason = WaitReason::Feedback;
        return out;
    }

    // --- Small-Yaw travel envelope, each side independently -----------------
    const float usable_min = c.joint_min_rad + c.joint_margin_rad + c.joint_tolerance_rad;
    const float usable_max = c.joint_max_rad - c.joint_margin_rad - c.joint_tolerance_rad;
    const float joint_lo = c.joint_min_rad + c.joint_margin_rad;
    const float joint_hi = c.joint_max_rad - c.joint_margin_rad;
    const float margin_pos = std::max(usable_max - in.joint_rad, 0.0f);
    const float margin_neg = std::max(in.joint_rad - usable_min, 0.0f);
    const float capability = std::min(c.head_rate_max_rad_s, c.joint_rate_max_rad_s);
    const float budget_pos = safeOutwardRate(margin_pos, c, capability);
    const float budget_neg = safeOutwardRate(margin_neg, c, capability);
    const float measured = in.joint_rate_rad_s;
    out.outward_budget_pos_rad_s = budget_pos;
    out.outward_budget_neg_rad_s = budget_neg;
    out.brake_margin_pos_rad = margin_pos;
    out.brake_margin_neg_rad = margin_neg;

    const bool source_ok = std::isfinite(in.head_rate_target_rad_s) &&
                           core::fresh(in.source_stamp, now, c.source_timeout_us);
    const bool cycle_ok = previous && now > previous && now - previous <= c.max_cycle_us;
    if (!in.permission_valid || !source_ok || !cycle_ok) {
        // Degraded local path: the application keeps its encoder/manual loop,
        // but the same outward envelope and over-envelope rule still apply, so a
        // rejected allocation can never command motion toward a soft end.
        dropPlans();
        out.reason = !in.permission_valid ? WaitReason::Power : (!source_ok ? WaitReason::Command : WaitReason::Cycle);
        float rate = std::clamp(c.joint_direction * in.head_rate_target_rad_s, -budget_neg, budget_pos);
        if (measured > budget_pos) {
            rate = std::min(rate, 0.0f);
            out.travel_limited = true;
        }
        if (measured < -budget_neg) {
            rate = std::max(rate, 0.0f);
            out.travel_limited = true;
        }
        out.joint_rate_rad_s = rate;
        out.joint_position_rad = std::clamp(in.joint_rad, joint_lo, joint_hi);
        out.joint_rate_valid = true;
        return out;
    }
    const float dt = static_cast<float>(now - previous) * 1e-6f;
    const bool carrier_valid = in.carrier_valid && std::isfinite(in.carrier_rate_rad_s);
    const float carrier = carrier_valid ? in.carrier_rate_rad_s : 0;

    // --- Carrier tracking supervision ---------------------------------------
    tracking_limited_ = in.big_yaw_available && carrier_valid &&
                        std::fabs(carrier - big_.rate_rad_s) > c.tracking_error_rad_s;
    const float budget_slew = c.tracking_budget_slew_per_s * dt;
    budget_scale_ = std::clamp(budget_scale_ + (tracking_limited_ ? -budget_slew : budget_slew),
                               c.tracking_budget_scale_min, 1.0f);
    const float steady = std::min(c.head_steady_rate_max_rad_s * budget_scale_, c.head_rate_max_rad_s);

    // --- Vision engagement and reference reseeding --------------------------
    const bool vision = in.vision_active && std::isfinite(in.vision_angle_rad) && std::isfinite(in.vision_rate_rad_s) &&
                        std::isfinite(in.vision_acceleration_rad_s2) && std::isfinite(in.head_angle_measured_rad);
    if (vision && (!vision_seeded_ || in.vision_epoch != vision_epoch_)) {
        // Reseed from the measurement instead of chasing a coordinate from the
        // previous reference; the measured head angle is the only common point.
        // The joint plan is realigned too, otherwise a manual lead built before
        // the hand-over would still be executed as the first vision target.
        head_angle_plan_rad_ = in.head_angle_measured_rad;
        joint_position_plan_rad_ = std::clamp(in.joint_rad, joint_lo, joint_hi);
        out.joint_reseed_requested = true;
        last_reseed_us_ = now;
        vision_epoch_ = in.vision_epoch;
        vision_seeded_ = true;
    }
    if (!vision)
        vision_seeded_ = false;

    // --- Active head intent --------------------------------------------------
    float head_target;
    if (vision) {
        // The sustained rate feedforward keeps the verified budget; the angle
        // correction may use the full head rate and is still bounded by the
        // travel envelope below.
        const float feedforward = std::clamp(in.vision_rate_rad_s, -steady, steady);
        const float error = std::remainder(in.vision_angle_rad - head_angle_plan_rad_, kTwoPi);
        head_target = std::clamp(feedforward + c.vision_angle_gain_s_inv * error, -c.head_rate_max_rad_s,
                                 c.head_rate_max_rad_s);
    }
    else
        head_target = std::clamp(in.head_rate_target_rad_s, -steady, steady);

    // 独立保存主动目标：触限保护可能把可行枪头速度推到载体当前速度，
    // 但这种被动随动不能反馈成大 Yaw 的新意图，否则松杆后仍会持续转动。
    // 主动计划只使用世界速度/加速度/jerk 预算，不使用载体引起的关节约束窗口。
    const float intent_target = head_target;
    const BoundedRateLimits intent_limits{-c.head_rate_max_rad_s, c.head_rate_max_rad_s,
                                          -c.head_acceleration_max_rad_s2, c.head_acceleration_max_rad_s2,
                                          c.head_jerk_max_rad_s3};
    const float intent_feedforward = vision ? std::clamp(in.vision_acceleration_rad_s2, -c.head_acceleration_max_rad_s2,
                                                         c.head_acceleration_max_rad_s2)
                                            : 0.0f;
    bool intent_limited = false, intent_conflict = false;
    if (!stepBoundedRate(head_intent_, intent_feedforward + (intent_target - head_intent_.rate_rad_s) / dt, dt,
                         intent_limits, intent_limited, intent_conflict)) {
        dropPlans();
        out.reason = WaitReason::Configuration;
        return out;
    }

    // --- Feasible head rate --------------------------------------------------
    // Relative joint rate in encoder coordinates: w_enc = direction*(w_head-carrier).
    float relative = std::clamp(c.joint_direction * (head_target - carrier), -budget_neg, budget_pos);
    bool travel_limited = relative != c.joint_direction * (head_target - carrier);
    // Keep the brake latched at zero outward budget until inward travel opens
    // up margin. Rate noise around zero cannot start a new braking episode there.
    const bool was_over_pos = over_pos_, was_over_neg = over_neg_;
    over_pos_ = (was_over_pos && budget_pos == 0) ||
                measured > (was_over_pos ? budget_pos * c.brake_release_scale : budget_pos);
    over_neg_ = (was_over_neg && budget_neg == 0) ||
                measured < -(was_over_neg ? budget_neg * c.brake_release_scale : budget_neg);
    const bool over_pos = over_pos_, over_neg = over_neg_;
    if (over_pos) {
        // Already faster outward than the braking envelope allows: command at
        // most standstill and let the inward path stay available.
        relative = std::min(relative, 0.0f);
        travel_limited = true;
    }
    if (over_neg) {
        relative = std::max(relative, 0.0f);
        travel_limited = true;
    }
    head_target = std::clamp(carrier + c.joint_direction * relative, -c.head_rate_max_rad_s, c.head_rate_max_rad_s);

    // --- Head acceleration window -------------------------------------------
    float acceleration_lo = -c.head_acceleration_max_rad_s2, acceleration_hi = c.head_acceleration_max_rad_s2;
    if (in.carrier_acceleration_valid && std::isfinite(in.carrier_acceleration_rad_s2)) {
        const float carrier_acceleration = in.carrier_acceleration_rad_s2;
        const float lo = std::max(acceleration_lo, carrier_acceleration - c.joint_acceleration_max_neg_rad_s2);
        const float hi = std::min(acceleration_hi, carrier_acceleration + c.joint_acceleration_max_pos_rad_s2);
        if (lo <= hi) {
            acceleration_lo = lo;
            acceleration_hi = hi;
        }
        else {
            // The carrier already accelerates beyond the joint capability. Keep
            // the nominal head window and let the travel envelope brake rather
            // than asking for a relative acceleration the joint cannot deliver.
            travel_limited = true;
        }
    }
    const BoundedRateLimits head_limits{-c.head_rate_max_rad_s, c.head_rate_max_rad_s, acceleration_lo, acceleration_hi,
                                        c.head_jerk_max_rad_s3};
    // The arbitrated vision acceleration is a bounded feedforward; the tracking
    // term still closes the angle error inside the same window.
    const float acceleration_feedforward = vision ? std::clamp(in.vision_acceleration_rad_s2, acceleration_lo,
                                                               acceleration_hi)
                                                  : 0.0f;
    bool head_limited = false, head_conflict = false;
    if (!stepBoundedRate(head_, acceleration_feedforward + (head_target - head_.rate_rad_s) / dt, dt, head_limits,
                         head_limited, head_conflict)) {
        dropPlans();
        out.reason = WaitReason::Configuration;
        return out;
    }

    // --- Slow component and centering ---------------------------------------
    const float center_error_target = c.joint_direction * (in.joint_rad - c.joint_center_rad);
    if (!initialized_) {
        slow_rad_s_ = head_intent_.rate_rad_s;
        center_error_rad_ = center_error_target;
        if (!vision_seeded_ && std::isfinite(in.head_angle_measured_rad))
            head_angle_plan_rad_ = in.head_angle_measured_rad;
        joint_position_plan_rad_ = std::clamp(in.joint_rad, c.joint_min_rad + c.joint_margin_rad,
                                              c.joint_max_rad - c.joint_margin_rad);
        initialized_ = true;
    }
    const float tau = vision ? c.vision_slow_tau_s : c.slow_tau_s;
    const float alpha = 1.0f - std::exp(-dt / tau);
    const float slow_previous = slow_rad_s_;
    slow_rad_s_ += alpha * (head_intent_.rate_rad_s - slow_rad_s_);
    center_error_rad_ += alpha * (center_error_target - center_error_rad_);
    const float slow_acceleration = (slow_rad_s_ - slow_previous) / dt;
    const float center_deadband = vision && c.vision_center_deadband_rad >= 0.0f ? c.vision_center_deadband_rad
                                                                                 : c.center_deadband_rad;
    const float centered = softDeadband(center_error_rad_, center_deadband);
    float center_raw = c.center_kp_rad_s_per_rad * centered;
    if (c.center_high_kp_rad_s_per_rad > c.center_kp_rad_s_per_rad && c.center_high_threshold_rad > 0.0f) {
        const float excess = softDeadband(center_error_rad_, std::max(center_deadband, c.center_high_threshold_rad));
        center_raw += (c.center_high_kp_rad_s_per_rad - c.center_kp_rad_s_per_rad) * excess;
    }
    const float center_rate = in.big_yaw_available
                                  ? std::clamp(center_raw, -c.center_rate_max_rad_s, c.center_rate_max_rad_s)
                                  : 0.0f;

    // --- Big-Yaw world intent ------------------------------------------------
    if (!in.big_yaw_available) {
        // No authorized carrier: keep the small-Yaw path alone and never leave
        // a request behind for the next handshake.
        big_ = {};
    }
    else {
        const float goal = slow_rad_s_ + center_rate;
        out.big_saturated = std::fabs(goal) > c.big_intent_max_rad_s;
        const float acceleration = slow_acceleration + c.big_track_gain_s_inv * (goal - big_.rate_rad_s);
        const BoundedRateLimits big_limits{-c.big_intent_max_rad_s, c.big_intent_max_rad_s,
                                           -c.big_acceleration_max_rad_s2, c.big_acceleration_max_rad_s2,
                                           c.big_jerk_max_rad_s3};
        bool big_limited = false, big_conflict = false;
        (void)stepBoundedRate(big_, acceleration, dt, big_limits, big_limited, big_conflict);
    }

    // --- Standstill latch ----------------------------------------------------
    const bool still = std::fabs(intent_target) <= c.still_rate_epsilon_rad_s &&
                       std::fabs(head_intent_.rate_rad_s) <= c.still_rate_epsilon_rad_s &&
                       std::fabs(head_target) <= c.still_rate_epsilon_rad_s &&
                       std::fabs(head_.rate_rad_s) <= c.still_rate_epsilon_rad_s &&
                       std::fabs(slow_rad_s_) <= c.still_rate_epsilon_rad_s &&
                       std::fabs(center_rate) <= c.still_rate_epsilon_rad_s &&
                       std::fabs(big_.rate_rad_s) <= c.still_rate_epsilon_rad_s &&
                       std::fabs(big_.acceleration_rad_s2) <= c.still_acceleration_epsilon_rad_s2 &&
                       std::fabs(head_.acceleration_rad_s2) <= c.still_acceleration_epsilon_rad_s2 &&
                       std::fabs(head_intent_.acceleration_rad_s2) <= c.still_acceleration_epsilon_rad_s2;
    const bool release = std::fabs(intent_target) > c.still_rate_epsilon_rad_s ||
                         std::fabs(head_target) > c.still_rate_epsilon_rad_s ||
                         std::fabs(center_rate) > c.still_rate_epsilon_rad_s;
    if (still)
        still_latched_ = true;
    else if (release)
        still_latched_ = false;
    if (still_latched_) {
        // Latch an exact zero request so a sub-threshold command cannot leak a
        // non-zero world rate into the peer every 10 ms.
        head_intent_ = {};
        head_ = {};
        big_ = {};
        slow_rad_s_ = 0;
    }

    // --- Planned angles (stage-C trajectory interface) -----------------------
    float joint_rate = std::clamp(c.joint_direction * (head_.rate_rad_s - carrier), -budget_neg, budget_pos);
    // 静止锁存时世界角由大 Yaw 保持，小 Yaw 只保持相对关节角。否则
    // `-direction * carrier` 会把载体陀螺的零偏和噪声整形成第二个世界保持积分器，
    // 表现为停杆后 I23/I47 的小幅来回。
    if (still_latched_ && c.still_hold_joint_relative && in.big_yaw_available)
        joint_rate = 0;
    if (over_pos || over_neg) {
        // Out of the braking envelope: forbid the outward direction at the final
        // joint command, drop the accumulated lead and clear the same-direction
        // head plan so the next cycle cannot rebuild it through the ramp.
        joint_rate = over_pos ? std::min(joint_rate, 0.0f) : std::max(joint_rate, 0.0f);
        joint_position_plan_rad_ = std::clamp(in.joint_rad, joint_lo, joint_hi);
        const bool entered_over_envelope = (over_pos && !was_over_pos) || (over_neg && !was_over_neg);
        if (entered_over_envelope && (!last_reseed_us_ || now - last_reseed_us_ >= c.reseed_interval_us)) {
            out.joint_reseed_requested = true;
            last_reseed_us_ = now;
        }
        head_.rate_rad_s = over_pos ? std::min(head_.rate_rad_s, carrier) : std::max(head_.rate_rad_s, carrier);
        head_.acceleration_rad_s2 = 0;
        travel_limited = true;
    }
    float joint_next = joint_position_plan_rad_ + joint_rate * dt;
    if (joint_next > joint_hi || joint_next < joint_lo) {
        // Never integrate the plan past the soft end, and never replay the
        // dropped excursion when travel becomes available again.
        joint_next = std::clamp(joint_next, joint_lo, joint_hi);
        joint_rate = 0;
        travel_limited = true;
    }
    joint_position_plan_rad_ = joint_next;
    // 上层把这个值积分成手动世界角目标：只能用已仲裁的主动世界速率意图，
    // 不能用 carrier+关节实测值。后者在静止锁存/行程受限时等于载体被动速率
    // （含陀螺慢零偏，也包括回中项自己转出来的载体速度），会把世界角目标
    // 一路带偏，小 Yaw 再追目标就形成越转越快的正反馈。
    const float reference_rate = head_intent_.rate_rad_s;
    head_angle_plan_rad_ = std::remainder(head_angle_plan_rad_ + reference_rate * dt, kTwoPi);
    if ((in.head_angle_valid || vision) && c.head_angle_lead_max_rad > 0) {
        const float lead = std::clamp(std::remainder(head_angle_plan_rad_ - in.head_angle_measured_rad, kTwoPi),
                                      -c.head_angle_lead_max_rad, c.head_angle_lead_max_rad);
        head_angle_plan_rad_ = std::remainder(in.head_angle_measured_rad + lead, kTwoPi);
    }

    // --- Outputs -------------------------------------------------------------
    out.head = head_;
    out.big = big_;
    out.joint_rate_world_rad_s = head_.rate_rad_s - carrier;
    out.joint_rate_rad_s = joint_rate;
    out.joint_position_rad = joint_position_plan_rad_;
    out.joint_acceleration_rad_s2 = c.joint_direction *
                                    (head_.acceleration_rad_s2 -
                                     (in.carrier_acceleration_valid ? in.carrier_acceleration_rad_s2 : 0.0f));
    out.center_error_rad = center_error_rad_;
    out.slow_rate_rad_s = slow_rad_s_;
    out.center_rate_rad_s = center_rate;
    out.joint_rate_valid = true;
    out.travel_limited = travel_limited || head_limited || head_.conflict;
    out.tracking_limited = tracking_limited_;
    out.vision_mode = vision;
    out.head_reference_valid = in.head_angle_valid || vision;
    out.head_angle_rad = head_angle_plan_rad_;
    out.head_reference_rate_rad_s = reference_rate;
    out.enabled = true;
    out.reason = WaitReason::None;
    return out;
}

} // namespace skywalker::robotics
