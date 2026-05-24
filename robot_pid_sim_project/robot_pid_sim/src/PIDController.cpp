/**
 * @file    PIDController.cpp
 * @brief   Implementation of the discrete-time PID controller.
 *
 * @details Mathematical derivation reference:
 *
 *  Continuous PID with filtered derivative:
 *    C(s) = Kp + Ki/s + Kd·N·s / (s + N)
 *
 *  Tustin (bilinear) substitution  s ← 2/dt · (z−1)/(z+1)  applied to each term:
 *
 *    Integral (I):
 *      I(z)/E(z) = Ki·(dt/2)·(z+1)/(z−1)
 *      → i[k] = i[k-1] + (Ki·dt/2)·(e[k] + e[k-1])
 *
 *    Filtered Derivative (D):
 *      D(s) = Kd·N·s / (s + N)
 *      After Tustin:
 *        D(k) = [ 2·Kd·N·(e[k]−e[k-1])  −  D[k-1]·(N·dt − 2) ]
 *               / (N·dt + 2)
 *
 * @author  Robotics Software Engineer
 * @version 1.0.0
 */

#include "PIDController.hpp"
#include <stdexcept>

namespace robot_sim {

// ============================================================
// Constructor
// ============================================================
PIDController::PIDController(double kp,
                             double ki,
                             double kd,
                             double dt,
                             double u_min,
                             double u_max,
                             double filter_n)
    : kp_(kp),
      ki_(ki),
      kd_(kd),
      dt_(dt),
      u_min_(u_min),
      u_max_(u_max),
      filter_n_(filter_n),
      prev_error_(0.0),
      integral_acc_(0.0),
      filtered_deriv_(0.0),
      last_output_(0.0)
{
    if (dt_ <= 0.0) {
        throw std::invalid_argument("PIDController: timestep dt must be > 0.");
    }
    if (u_min_ >= u_max_) {
        throw std::invalid_argument("PIDController: u_min must be strictly less than u_max.");
    }
    if (filter_n_ <= 0.0) {
        throw std::invalid_argument("PIDController: filter coefficient N must be > 0.");
    }
}

// ============================================================
// update() — core control law
// ============================================================
double PIDController::update(const double setpoint, const double measurement)
{
    // ---- Step 1: Compute current error ----
    const double error = setpoint - measurement;

    // ---- Step 2: Proportional term ----
    const double P = kp_ * error;

    // ---- Step 3: Filtered Derivative (Tustin-discretised) ----
    //
    //   D[k] = [ 2·Kd·N·(e[k] − e[k-1])  −  D[k-1]·(N·dt − 2) ]
    //          / (N·dt + 2)
    //
    //  This is the exact discrete equivalent of Kd·N·s/(s+N), which:
    //    - Acts as a pure differentiator below cutoff frequency N [rad/s]
    //    - Rolls off at 20 dB/dec above N, suppressing sensor noise
    //
    const double Ndt   = filter_n_ * dt_;
    const double D_new = (2.0 * kd_ * filter_n_ * (error - prev_error_)
                         - filtered_deriv_ * (Ndt - 2.0))
                         / (Ndt + 2.0);

    // ---- Step 4: Integral with anti-windup check ----
    //
    //  Trapezoidal integration: I_acc += Ki · (dt/2) · (e[k] + e[k-1])
    //  Anti-windup: skip accumulation if output is already saturated
    //  AND the new error would push it deeper into saturation.
    //  This prevents the "integrator wind-up" instability observed
    //  during initial commissioning of the elbow joint at large
    //  setpoint steps (>45 deg), which caused sustained oscillations.
    //
    const double raw_output = P + integral_acc_ + D_new;

    if (!isWindingUp(raw_output, error)) {
        integral_acc_ += ki_ * (dt_ / 2.0) * (error + prev_error_);
    }

    // ---- Step 5: Sum terms and saturate output ----
    const double unsaturated = P + integral_acc_ + D_new;
    const double output      = std::clamp(unsaturated, u_min_, u_max_);

    // ---- Step 6: Update state for next iteration ----
    prev_error_     = error;
    filtered_deriv_ = D_new;
    last_output_    = output;

    return output;
}

// ============================================================
// reset()
// ============================================================
void PIDController::reset()
{
    prev_error_     = 0.0;
    integral_acc_   = 0.0;
    filtered_deriv_ = 0.0;
    last_output_    = 0.0;
}

// ============================================================
// isWindingUp() — anti-windup gate
// ============================================================
bool PIDController::isWindingUp(const double unsaturated_output,
                                const double error) const noexcept
{
    // Saturated high and error is positive (pushing higher)
    if (unsaturated_output > u_max_ && error > 0.0) return true;
    // Saturated low and error is negative (pushing lower)
    if (unsaturated_output < u_min_ && error < 0.0) return true;
    return false;
}

// ============================================================
// setGains() — runtime gain scheduling
// ============================================================
void PIDController::setGains(const double kp,
                             const double ki,
                             const double kd) noexcept
{
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

// ============================================================
// setOutputLimits()
// ============================================================
void PIDController::setOutputLimits(const double u_min,
                                    const double u_max) noexcept
{
    u_min_ = u_min;
    u_max_ = u_max;
}

} // namespace robot_sim
