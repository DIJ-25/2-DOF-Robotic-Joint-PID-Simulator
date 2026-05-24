#ifndef PIDCONTROLLER_HPP
#define PIDCONTROLLER_HPP

/**
 * @file    PIDController.hpp
 * @brief   Discrete-time PID Controller with anti-windup and derivative filtering.
 *
 * @details Implements a classic proportional-integral-derivative controller
 *          discretised using the Tustin (bilinear/trapezoidal) method, which
 *          provides superior frequency-domain behaviour compared to the naive
 *          backward-Euler approximation.
 *
 *          Key industrial features included:
 *            - Clamping-based integral anti-windup: prevents the integrator from
 *              accumulating when the control output saturates the actuator, a root
 *              cause of the oscillatory behaviour observed during early testing.
 *            - First-order low-pass derivative filter: attenuates high-frequency
 *              noise amplified by the D term, characterised by filter coefficient N
 *              (bandwidth ≈ N × ωc).
 *            - Output saturation: hard-clamps effort to actuator limits [u_min, u_max].
 *
 * @author  Robotics Software Engineer
 * @version 1.0.0
 */

#include <string>
#include <algorithm>  // std::clamp (C++17)

namespace robot_sim {

/**
 * @class PIDController
 * @brief A stateful, single-axis discrete-time PID controller.
 *
 * One PIDController instance is created per controlled degree of freedom.
 * All state (integrator accumulator, previous error, filtered derivative)
 * is encapsulated privately and updated via @ref update().
 */
class PIDController {
public:
    // ----------------------------------------------------------------
    // Construction / Destruction
    // ----------------------------------------------------------------

    /**
     * @brief Construct a PID controller with specified gains and limits.
     *
     * @param kp        Proportional gain [N·m / rad]
     * @param ki        Integral gain    [N·m / (rad·s)]
     * @param kd        Derivative gain  [N·m·s / rad]
     * @param dt        Fixed control-loop timestep [s]
     * @param u_min     Minimum output (actuator lower saturation limit) [N·m]
     * @param u_max     Maximum output (actuator upper saturation limit) [N·m]
     * @param filter_n  Derivative low-pass filter coefficient N (bandwidth multiplier)
     *                  Typical range: 5–20. Higher N → less filtering, more noise.
     */
    explicit PIDController(double kp,
                           double ki,
                           double kd,
                           double dt,
                           double u_min    = -50.0,
                           double u_max    =  50.0,
                           double filter_n =  10.0);

    /// @brief Default destructor — no dynamic memory owned.
    ~PIDController() = default;

    // Disable copy to prevent accidental state sharing between joints
    PIDController(const PIDController&)            = delete;
    PIDController& operator=(const PIDController&) = delete;

    // Allow move semantics for container storage
    PIDController(PIDController&&)            = default;
    PIDController& operator=(PIDController&&) = default;

    // ----------------------------------------------------------------
    // Core Interface
    // ----------------------------------------------------------------

    /**
     * @brief Compute one control-loop update step.
     *
     * @details Executes the following sequence each call:
     *
     *  1. **Error**: e(k) = setpoint − measurement
     *
     *  2. **Proportional**: P = Kp · e(k)
     *
     *  3. **Integral** (Tustin):
     *     @code
     *       I_acc += Ki · dt/2 · [e(k) + e(k-1)]
     *     @endcode
     *     Anti-windup: integrator is frozen when output is saturated
     *     and the error would further drive it into saturation.
     *
     *  4. **Derivative** (filtered, Tustin discretisation of Kd·N·s/(s+N)):
     *     @code
     *       D(k) = (2·Kd·N·[e(k) - e(k-1)] - D(k-1)·[N·dt - 2])
     *              / (N·dt + 2)
     *     @endcode
     *     This approximates the continuous transfer function
     *     Kd·N·s / (s + N) in discrete time.
     *
     *  5. **Summation & saturation**: u = clamp(P + I_acc + D, u_min, u_max)
     *
     * @param setpoint    Desired joint angle [rad]
     * @param measurement Current joint angle [rad]
     * @return            Control effort (torque) [N·m]
     */
    [[nodiscard]] double update(double setpoint, double measurement);

    /**
     * @brief Reset all integrator and derivative state to zero.
     *        Call this when switching target trajectories to avoid
     *        transient spikes from stale accumulator state.
     */
    void reset();

    // ----------------------------------------------------------------
    // Accessors — const-correct getters for logging / diagnostics
    // ----------------------------------------------------------------
    [[nodiscard]] double getKp()            const noexcept { return kp_; }
    [[nodiscard]] double getKi()            const noexcept { return ki_; }
    [[nodiscard]] double getKd()            const noexcept { return kd_; }
    [[nodiscard]] double getLastError()     const noexcept { return prev_error_; }
    [[nodiscard]] double getIntegralTerm()  const noexcept { return integral_acc_; }
    [[nodiscard]] double getLastOutput()    const noexcept { return last_output_; }

    // ----------------------------------------------------------------
    // Mutators — allow runtime gain scheduling
    // ----------------------------------------------------------------
    void setGains(double kp, double ki, double kd) noexcept;
    void setOutputLimits(double u_min, double u_max) noexcept;

private:
    // ---- Tuning parameters ----
    double kp_;           ///< Proportional gain
    double ki_;           ///< Integral gain
    double kd_;           ///< Derivative gain
    double dt_;           ///< Control loop timestep [s]
    double u_min_;        ///< Lower output saturation bound [N·m]
    double u_max_;        ///< Upper output saturation bound [N·m]
    double filter_n_;     ///< Derivative filter bandwidth coefficient

    // ---- Controller state ----
    double prev_error_;       ///< e(k-1) — previous step error [rad]
    double integral_acc_;     ///< Trapezoidal integrator accumulator [N·m]
    double filtered_deriv_;   ///< D(k-1) — previous filtered derivative term [N·m]
    double last_output_;      ///< u(k-1) — previous output, used for anti-windup check

    // ---- Internal helpers ----
    /**
     * @brief Returns true if the output is saturated AND the error
     *        is driving the integrator further into saturation.
     *        Under these conditions the integrator should be frozen.
     */
    [[nodiscard]] bool isWindingUp(double unsaturated_output, double error) const noexcept;
};

} // namespace robot_sim

#endif // PIDCONTROLLER_HPP
