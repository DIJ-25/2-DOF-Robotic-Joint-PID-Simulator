#ifndef ROBOTARM2DOF_HPP
#define ROBOTARM2DOF_HPP

/**
 * @file    RobotArm2DOF.hpp
 * @brief   2-DOF Planar Robotic Arm dynamics, kinematics, and PID-driven simulation.
 *
 * @details Models a planar 2-link robotic arm (shoulder + elbow) with:
 *
 *  **Kinematics**: Forward kinematics to map joint angles (θ₁, θ₂) → end-effector
 *  position (x, y) in the task-space frame.
 *
 *  **Dynamics**: Simplified rigid-body equation of motion:
 *    @code
 *      M(q)·q̈  +  C(q,q̇)·q̇  +  g(q)  =  τ
 *    @endcode
 *  where:
 *    - M(q)    — 2×2 inertia matrix (mass + rotational inertia of each link)
 *    - C(q,q̇) — Coriolis/centripetal coupling matrix
 *    - g(q)    — gravity compensation torque vector
 *    - τ       — applied joint torques from PID controllers
 *
 *  **Gravity Compensation**: The gravitational torque on each joint is computed
 *  from the static moment of the links' centres of mass (CoM).  For a planar arm
 *  operating in the vertical plane:
 *    @code
 *      g₁(q) = (m₁·lc₁ + m₂·l₁)·g·cos(θ₁)  +  m₂·lc₂·g·cos(θ₁+θ₂)
 *      g₂(q) =  m₂·lc₂·g·cos(θ₁+θ₂)
 *    @endcode
 *  where lc_i = distance from joint i to the CoM of link i.
 *
 *  **Inertia Matrix** (for point-mass model, readily extended with rotational inertia):
 *    @code
 *      M₁₁ = (m₁·lc₁² + m₂·(l₁² + lc₂² + 2·l₁·lc₂·cos(θ₂))) + I₁ + I₂
 *      M₁₂ = M₂₁ = m₂·(lc₂² + l₁·lc₂·cos(θ₂)) + I₂
 *      M₂₂ = m₂·lc₂² + I₂
 *    @endcode
 *
 *  **Integration**: Joint accelerations are derived from the inverse dynamics
 *  (solving M·q̈ = τ - C·q̇ - g), then integrated with a 4th-order Runge-Kutta
 *  scheme for numerical stability at the 1kHz control rate.
 *
 * @author  Robotics Software Engineer
 * @version 1.0.0
 */

#include <array>
#include <cmath>
#include <memory>
#include <string>

#include "PIDController.hpp"

namespace robot_sim {

// ============================================================
// Parameter Structs — pure data, value semantics
// ============================================================

/**
 * @struct LinkParams
 * @brief  Physical parameters for a single rigid link.
 */
struct LinkParams {
    double mass;        ///< Link mass [kg]
    double length;      ///< Full link length (joint-to-joint) [l, m]
    double lc;          ///< Distance from proximal joint to link CoM [lc, m]
    double inertia;     ///< Rotational inertia about proximal joint [I, kg·m²]
    std::string name;   ///< Human-readable identifier ("Shoulder", "Elbow")
};

/**
 * @struct JointState
 * @brief  Complete kinematic state of a single joint at one timestep.
 */
struct JointState {
    double position;    ///< Joint angle θ [rad]
    double velocity;    ///< Joint angular velocity θ̇ [rad/s]
    double effort;      ///< Applied torque τ from PID [N·m]
};

/**
 * @struct ArmState
 * @brief  Full 2-DOF arm state snapshot — used for logging and display.
 */
struct ArmState {
    double timestamp_s;              ///< Simulation time [s]
    JointState shoulder;             ///< Shoulder (joint 1) state
    JointState elbow;                ///< Elbow    (joint 2) state
    double setpoint_shoulder_rad;    ///< Target angle for shoulder [rad]
    double setpoint_elbow_rad;       ///< Target angle for elbow    [rad]
    double end_effector_x;           ///< EE x-position [m]
    double end_effector_y;           ///< EE y-position [m]
};

// ============================================================
// RobotArm2DOF
// ============================================================

/**
 * @class RobotArm2DOF
 * @brief Full 2-DOF planar arm simulation with dynamics and PID control.
 *
 * Owns two PIDController instances (one per joint) and advances the
 * physical simulation by calling @ref stepSimulation() at the control rate.
 *
 * Usage:
 * @code
 *   LinkParams shoulder{2.0, 0.35, 0.175, 0.04, "Shoulder"};
 *   LinkParams elbow   {1.2, 0.28, 0.14,  0.02, "Elbow"};
 *   RobotArm2DOF arm(shoulder, elbow, 0.001);
 *   arm.setTarget(M_PI/4.0, M_PI/6.0);
 *   ArmState state = arm.stepSimulation();
 * @endcode
 */
class RobotArm2DOF {
public:
    // ----------------------------------------------------------------
    // Constants
    // ----------------------------------------------------------------
    static constexpr double GRAVITY = 9.81;  ///< Gravitational acceleration [m/s²]

    // ----------------------------------------------------------------
    // Construction
    // ----------------------------------------------------------------

    /**
     * @brief Construct the arm with link parameters and control timestep.
     *
     * @param link1  Physical parameters for link 1 (shoulder)
     * @param link2  Physical parameters for link 2 (elbow)
     * @param dt     Control loop timestep [s] — must match PID dt
     */
    RobotArm2DOF(const LinkParams& link1,
                 const LinkParams& link2,
                 double dt);

    ~RobotArm2DOF() = default;

    // Non-copyable (owns unique_ptr controllers)
    RobotArm2DOF(const RobotArm2DOF&)            = delete;
    RobotArm2DOF& operator=(const RobotArm2DOF&) = delete;

    // ----------------------------------------------------------------
    // Simulation Interface
    // ----------------------------------------------------------------

    /**
     * @brief Set desired joint angle targets (setpoints) for both joints.
     * @param theta1_rad  Desired shoulder angle [rad]
     * @param theta2_rad  Desired elbow angle [rad]
     */
    void setTarget(double theta1_rad, double theta2_rad);

    /**
     * @brief Set initial joint conditions (position and velocity).
     * @param theta1_rad  Initial shoulder angle [rad]
     * @param theta2_rad  Initial elbow angle [rad]
     * @param dtheta1     Initial shoulder angular velocity [rad/s]
     * @param dtheta2     Initial elbow angular velocity [rad/s]
     */
    void setInitialConditions(double theta1_rad, double theta2_rad,
                              double dtheta1 = 0.0, double dtheta2 = 0.0);

    /**
     * @brief Advance simulation by one control timestep dt.
     *
     * @details Execution sequence per call:
     *  1. Compute gravity compensation vector g(q)
     *  2. Compute inertia matrix M(q) and Coriolis matrix C(q,q̇)
     *  3. Query PID controllers for joint torques τ
     *  4. Add gravity feedforward to torques
     *  5. Solve M·q̈ = τ − C·q̇ − g  for joint accelerations q̈
     *  6. Integrate with RK4 to update (q, q̇)
     *  7. Compute forward kinematics for EE position
     *  8. Return full @ref ArmState snapshot
     *
     * @return ArmState containing all state variables at this timestep.
     */
    [[nodiscard]] ArmState stepSimulation();

    /**
     * @brief Reset both PID controllers and zero joint velocities.
     *        Retains current joint positions.
     */
    void resetControllers();

    // ----------------------------------------------------------------
    // PID Gain Access — const-correct, per-joint
    // ----------------------------------------------------------------
    void setShoulderGains(double kp, double ki, double kd);
    void setElbowGains(double kp, double ki, double kd);

    // ----------------------------------------------------------------
    // State Accessors
    // ----------------------------------------------------------------
    [[nodiscard]] const JointState& getShoulderState() const noexcept { return shoulder_state_; }
    [[nodiscard]] const JointState& getElbowState()    const noexcept { return elbow_state_;    }
    [[nodiscard]] double            getSimTime()        const noexcept { return sim_time_;       }

private:
    // ----------------------------------------------------------------
    // Physical parameters
    // ----------------------------------------------------------------
    LinkParams link1_;   ///< Shoulder link params
    LinkParams link2_;   ///< Elbow link params
    double     dt_;      ///< Timestep [s]

    // ----------------------------------------------------------------
    // State variables
    // ----------------------------------------------------------------
    JointState shoulder_state_;   ///< Live shoulder state
    JointState elbow_state_;      ///< Live elbow state
    double setpoint1_rad_;        ///< Shoulder target angle
    double setpoint2_rad_;        ///< Elbow target angle
    double sim_time_;             ///< Elapsed simulation time [s]

    // ----------------------------------------------------------------
    // Controllers (owned via unique_ptr for clear ownership semantics)
    // ----------------------------------------------------------------
    std::unique_ptr<PIDController> pid_shoulder_;
    std::unique_ptr<PIDController> pid_elbow_;

    // ----------------------------------------------------------------
    // Internal dynamics helpers
    // ----------------------------------------------------------------

    /**
     * @brief Compute gravity torque vector g(q).
     *
     * @details For a planar arm in the vertical plane:
     *   g₁ = (m₁·lc₁ + m₂·l₁)·g·cos(θ₁) + m₂·lc₂·g·cos(θ₁+θ₂)
     *   g₂ =  m₂·lc₂·g·cos(θ₁+θ₂)
     *
     *  These are the partial derivatives of the potential energy U(q)
     *  with respect to each joint angle:  g(q) = ∂U/∂q
     *
     * @param theta1  Shoulder angle [rad]
     * @param theta2  Elbow angle [rad]
     * @return std::array<double,2> {g₁, g₂} [N·m]
     */
    [[nodiscard]] std::array<double,2> computeGravityVector(double theta1,
                                                             double theta2) const noexcept;

    /**
     * @brief Compute symmetric 2×2 inertia matrix M(q).
     *
     * @details Elements (point-mass model + rigid body rotational inertia):
     *   M₁₁ = m₁lc₁² + I₁ + m₂(l₁² + lc₂² + 2l₁lc₂cos(θ₂)) + I₂
     *   M₁₂ = M₂₁ = m₂(lc₂² + l₁lc₂cos(θ₂)) + I₂
     *   M₂₂ = m₂lc₂² + I₂
     *
     * @return std::array<double,4> {M11, M12, M21, M22} row-major
     */
    [[nodiscard]] std::array<double,4> computeInertiaMatrix(double theta2) const noexcept;

    /**
     * @brief Compute Coriolis/centripetal coupling matrix C(q, q̇).
     *
     * @details Using Christoffel symbols of the first kind:
     *   h = -m₂·l₁·lc₂·sin(θ₂)
     *   C = [ h·θ̇₂    h·(θ̇₁+θ̇₂) ]
     *       [-h·θ̇₁        0       ]
     *
     * @return std::array<double,4> {C11, C12, C21, C22} row-major
     */
    [[nodiscard]] std::array<double,4> computeCoriolisMatrix(double theta2,
                                                              double dtheta1,
                                                              double dtheta2) const noexcept;

    /**
     * @brief Solve 2×2 linear system M·x = b for x using Cramer's rule.
     *
     * @param M  Row-major 2×2 matrix {M11, M12, M21, M22}
     * @param b  RHS vector {b1, b2}
     * @return   Solution vector {x1, x2}  (joint accelerations q̈)
     */
    [[nodiscard]] static std::array<double,2> solve2x2(
        const std::array<double,4>& M,
        const std::array<double,2>& b) noexcept;

    /**
     * @brief Compute forward kinematics — end-effector Cartesian position.
     *
     * @details Standard planar FK:
     *   x = l₁·cos(θ₁) + l₂·cos(θ₁+θ₂)
     *   y = l₁·sin(θ₁) + l₂·sin(θ₁+θ₂)
     *
     * @return std::array<double,2> {x, y} [m]
     */
    [[nodiscard]] std::array<double,2> forwardKinematics(double theta1,
                                                          double theta2) const noexcept;

    /**
     * @brief Evaluate the state derivative  [q̇, q̈] = f(q, q̇, τ)
     *        for use inside the RK4 integrator.
     *
     * @param theta1   Shoulder angle
     * @param theta2   Elbow angle
     * @param dtheta1  Shoulder angular velocity
     * @param dtheta2  Elbow angular velocity
     * @param tau1     Shoulder torque (PID + gravity feedforward)
     * @param tau2     Elbow torque
     * @return {θ̇₁, θ̇₂, θ̈₁, θ̈₂}
     */
    [[nodiscard]] std::array<double,4> stateDeriv(
        double theta1, double theta2,
        double dtheta1, double dtheta2,
        double tau1, double tau2) const noexcept;
};

} // namespace robot_sim

#endif // ROBOTARM2DOF_HPP
