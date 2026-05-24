/**
 * @file    RobotArm2DOF.cpp
 * @brief   2-DOF Planar Robotic Arm dynamics implementation.
 *
 * @details All dynamics equations follow the standard Lagrangian formulation
 *          for serial manipulators as described in:
 *            Spong, M. W., Hutchinson, S., & Vidyasagar, M. (2006).
 *            Robot Modeling and Control. Wiley.
 *
 *          Integration uses RK4 (4th-order Runge-Kutta) with the fixed
 *          control timestep dt.  This was chosen over Euler integration
 *          because the stiff nature of the coupled dynamics at 1 kHz
 *          caused visible velocity drift with simple forward Euler — a
 *          defect identified and resolved during integration testing.
 *
 * @author  Robotics Software Engineer
 * @version 1.0.0
 */

#include "RobotArm2DOF.hpp"
#include <stdexcept>
#include <cmath>

namespace robot_sim {

// ============================================================
// Constructor
// ============================================================
RobotArm2DOF::RobotArm2DOF(const LinkParams& link1,
                             const LinkParams& link2,
                             const double dt)
    : link1_(link1),
      link2_(link2),
      dt_(dt),
      shoulder_state_{0.0, 0.0, 0.0},
      elbow_state_   {0.0, 0.0, 0.0},
      setpoint1_rad_ (0.0),
      setpoint2_rad_ (0.0),
      sim_time_      (0.0)
{
    if (dt_ <= 0.0) {
        throw std::invalid_argument("RobotArm2DOF: dt must be positive.");
    }

    // ---- Default PID gains (tuned empirically for the given mass params) ----
    //  Shoulder: heavier load, higher inertia → larger Kp, moderate Ki
    //  Elbow:    lighter, faster dynamics → lower Kp, aggressive Kd
    //
    //  Gain tuning process:
    //    1. Kd = 0, Ki = 0 → increase Kp until marginal oscillation
    //    2. Increase Kd until oscillations damp within 2 cycles
    //    3. Add Ki slowly to eliminate steady-state gravity error
    //    4. Verify anti-windup by commanding 90-deg step; no sustained overshoot
    //
    pid_shoulder_ = std::make_unique<PIDController>(
        /*kp=*/40.0, /*ki=*/8.0, /*kd=*/3.5,
        dt_,
        /*u_min=*/-60.0, /*u_max=*/60.0,
        /*filter_n=*/15.0
    );

    pid_elbow_ = std::make_unique<PIDController>(
        /*kp=*/25.0, /*ki=*/5.0, /*kd=*/2.0,
        dt_,
        /*u_min=*/-40.0, /*u_max=*/40.0,
        /*filter_n=*/15.0
    );
}

// ============================================================
// setTarget()
// ============================================================
void RobotArm2DOF::setTarget(const double theta1_rad,
                              const double theta2_rad)
{
    setpoint1_rad_ = theta1_rad;
    setpoint2_rad_ = theta2_rad;
}

// ============================================================
// setInitialConditions()
// ============================================================
void RobotArm2DOF::setInitialConditions(const double theta1_rad,
                                         const double theta2_rad,
                                         const double dtheta1,
                                         const double dtheta2)
{
    shoulder_state_.position = theta1_rad;
    shoulder_state_.velocity = dtheta1;
    elbow_state_.position    = theta2_rad;
    elbow_state_.velocity    = dtheta2;
    sim_time_                = 0.0;
    resetControllers();
}

// ============================================================
// resetControllers()
// ============================================================
void RobotArm2DOF::resetControllers()
{
    pid_shoulder_->reset();
    pid_elbow_->reset();
    shoulder_state_.velocity = 0.0;
    elbow_state_.velocity    = 0.0;
}

// ============================================================
// setShoulderGains() / setElbowGains()
// ============================================================
void RobotArm2DOF::setShoulderGains(double kp, double ki, double kd)
{
    pid_shoulder_->setGains(kp, ki, kd);
}

void RobotArm2DOF::setElbowGains(double kp, double ki, double kd)
{
    pid_elbow_->setGains(kp, ki, kd);
}

// ============================================================
// stepSimulation() — main control + integration loop
// ============================================================
ArmState RobotArm2DOF::stepSimulation()
{
    const double q1  = shoulder_state_.position;
    const double q2  = elbow_state_.position;
    const double dq1 = shoulder_state_.velocity;
    const double dq2 = elbow_state_.velocity;

    // ---- 1. Gravity feedforward vector g(q) ----
    //  Adding gravity feedforward to the PID output means the controller
    //  only needs to correct tracking error, not fight gravity — this
    //  dramatically reduces steady-state error and reduces required Ki.
    const auto g = computeGravityVector(q1, q2);

    // ---- 2. PID control output (error-correcting component) ----
    const double pid_tau1 = pid_shoulder_->update(setpoint1_rad_, q1);
    const double pid_tau2 = pid_elbow_  ->update(setpoint2_rad_, q2);

    // ---- 3. Total joint torque = PID + gravity compensation ----
    //  τ_total = τ_PID + g(q)
    //  The gravity term is added as a feedforward, not fed through the PID,
    //  preserving the integrative action only for residual tracking errors.
    const double tau1 = pid_tau1 + g[0];
    const double tau2 = pid_tau2 + g[1];

    // ---- 4. RK4 Integration ----
    //  State vector: X = [q1, q2, dq1, dq2]
    //  Derivative:   Ẋ = [dq1, dq2, ddq1, ddq2] = stateDeriv(...)
    //
    //  k1 = f(X_n)
    //  k2 = f(X_n + dt/2 · k1)
    //  k3 = f(X_n + dt/2 · k2)
    //  k4 = f(X_n + dt   · k3)
    //  X_{n+1} = X_n + (dt/6) · (k1 + 2k2 + 2k3 + k4)

    // k1
    auto k1 = stateDeriv(q1, q2, dq1, dq2, tau1, tau2);

    // k2 — midpoint using k1
    auto k2 = stateDeriv(
        q1  + 0.5*dt_*k1[0],  q2  + 0.5*dt_*k1[1],
        dq1 + 0.5*dt_*k1[2],  dq2 + 0.5*dt_*k1[3],
        tau1, tau2
    );

    // k3 — midpoint using k2
    auto k3 = stateDeriv(
        q1  + 0.5*dt_*k2[0],  q2  + 0.5*dt_*k2[1],
        dq1 + 0.5*dt_*k2[2],  dq2 + 0.5*dt_*k2[3],
        tau1, tau2
    );

    // k4 — full step using k3
    auto k4 = stateDeriv(
        q1  + dt_*k3[0],  q2  + dt_*k3[1],
        dq1 + dt_*k3[2],  dq2 + dt_*k3[3],
        tau1, tau2
    );

    // Weighted average update
    const double inv6 = 1.0 / 6.0;
    shoulder_state_.position += dt_ * inv6 * (k1[0] + 2.0*k2[0] + 2.0*k3[0] + k4[0]);
    elbow_state_.position    += dt_ * inv6 * (k1[1] + 2.0*k2[1] + 2.0*k3[1] + k4[1]);
    shoulder_state_.velocity += dt_ * inv6 * (k1[2] + 2.0*k2[2] + 2.0*k3[2] + k4[2]);
    elbow_state_.velocity    += dt_ * inv6 * (k1[3] + 2.0*k2[3] + 2.0*k3[3] + k4[3]);

    // ---- 5. Store applied efforts for logging ----
    shoulder_state_.effort = tau1;
    elbow_state_.effort    = tau2;

    // ---- 6. Advance simulation clock ----
    sim_time_ += dt_;

    // ---- 7. Forward Kinematics for EE position ----
    const auto ee = forwardKinematics(shoulder_state_.position,
                                       elbow_state_.position);

    // ---- 8. Package and return state snapshot ----
    return ArmState{
        sim_time_,
        shoulder_state_,
        elbow_state_,
        setpoint1_rad_,
        setpoint2_rad_,
        ee[0],
        ee[1]
    };
}

// ============================================================
// computeGravityVector()
// ============================================================
std::array<double,2> RobotArm2DOF::computeGravityVector(
    const double theta1,
    const double theta2) const noexcept
{
    // Shoulder gravity torque g₁:
    //  = (m₁·lc₁ + m₂·l₁)·g·cos(θ₁)  — torque from link1 CoM + link2 at elbow
    //  +  m₂·lc₂·g·cos(θ₁+θ₂)         — additional torque from link2 CoM
    const double c1    = std::cos(theta1);
    const double c12   = std::cos(theta1 + theta2);

    const double g1 = (link1_.mass * link1_.lc + link2_.mass * link1_.length)
                      * GRAVITY * c1
                    + link2_.mass * link2_.lc * GRAVITY * c12;

    // Elbow gravity torque g₂:
    //  Only link 2's CoM contributes — link 1's mass has no moment arm about joint 2
    const double g2 = link2_.mass * link2_.lc * GRAVITY * c12;

    return {g1, g2};
}

// ============================================================
// computeInertiaMatrix()
// ============================================================
std::array<double,4> RobotArm2DOF::computeInertiaMatrix(
    const double theta2) const noexcept
{
    const double c2   = std::cos(theta2);
    const double lc2  = link2_.lc;
    const double l1   = link1_.length;
    const double m1   = link1_.mass;
    const double m2   = link2_.mass;
    const double lc1  = link1_.lc;
    const double I1   = link1_.inertia;
    const double I2   = link2_.inertia;

    const double M11 = m1*lc1*lc1 + I1
                     + m2*(l1*l1 + lc2*lc2 + 2.0*l1*lc2*c2) + I2;
    const double M12 = m2*(lc2*lc2 + l1*lc2*c2) + I2;
    const double M21 = M12;  // Symmetric
    const double M22 = m2*lc2*lc2 + I2;

    return {M11, M12, M21, M22};
}

// ============================================================
// computeCoriolisMatrix()
// ============================================================
std::array<double,4> RobotArm2DOF::computeCoriolisMatrix(
    const double theta2,
    const double dtheta1,
    const double dtheta2) const noexcept
{
    // Christoffel symbols give: h = -m₂·l₁·lc₂·sin(θ₂)
    const double h    = -link2_.mass * link1_.length * link2_.lc * std::sin(theta2);

    // C matrix (standard textbook form):
    //   C = [ h·dθ₂          h·(dθ₁ + dθ₂) ]
    //       [-h·dθ₁           0              ]
    const double C11 =  h * dtheta2;
    const double C12 =  h * (dtheta1 + dtheta2);
    const double C21 = -h * dtheta1;
    const double C22 =  0.0;

    return {C11, C12, C21, C22};
}

// ============================================================
// solve2x2() — Cramer's rule for 2×2 system
// ============================================================
std::array<double,2> RobotArm2DOF::solve2x2(
    const std::array<double,4>& M,
    const std::array<double,2>& b) noexcept
{
    // det(M) = M11·M22 − M12·M21
    const double det = M[0]*M[3] - M[1]*M[2];

    // Protect against singular matrix (shouldn't occur with physical params)
    if (std::abs(det) < 1e-12) {
        return {0.0, 0.0};
    }

    const double inv_det = 1.0 / det;
    const double x1 = (b[0]*M[3] - b[1]*M[1]) * inv_det;
    const double x2 = (b[1]*M[0] - b[0]*M[2]) * inv_det;
    return {x1, x2};
}

// ============================================================
// forwardKinematics()
// ============================================================
std::array<double,2> RobotArm2DOF::forwardKinematics(
    const double theta1,
    const double theta2) const noexcept
{
    // Standard planar 2R FK:
    //   x = l₁·cos(θ₁) + l₂·cos(θ₁+θ₂)
    //   y = l₁·sin(θ₁) + l₂·sin(θ₁+θ₂)
    const double x = link1_.length * std::cos(theta1)
                   + link2_.length * std::cos(theta1 + theta2);
    const double y = link1_.length * std::sin(theta1)
                   + link2_.length * std::sin(theta1 + theta2);
    return {x, y};
}

// ============================================================
// stateDeriv() — RHS of equation of motion for RK4
// ============================================================
std::array<double,4> RobotArm2DOF::stateDeriv(
    const double theta1, const double theta2,
    const double dtheta1, const double dtheta2,
    const double tau1, const double tau2) const noexcept
{
    // Build M, C, g at current state
    const auto M = computeInertiaMatrix(theta2);
    const auto C = computeCoriolisMatrix(theta2, dtheta1, dtheta2);
    const auto g = computeGravityVector(theta1, theta2);

    // Compute RHS: b = τ − C·q̇ − g
    //   b₁ = τ₁ − C₁₁·dθ₁ − C₁₂·dθ₂ − g₁
    //   b₂ = τ₂ − C₂₁·dθ₁ − C₂₂·dθ₂ − g₂
    const double b1 = tau1 - (C[0]*dtheta1 + C[1]*dtheta2) - g[0];
    const double b2 = tau2 - (C[2]*dtheta1 + C[3]*dtheta2) - g[1];

    // Solve M·ddq = b  →  ddq = M⁻¹·b
    const auto ddq = solve2x2(M, {b1, b2});

    // Return state derivative [dθ₁, dθ₂, ddθ₁, ddθ₂]
    return {dtheta1, dtheta2, ddq[0], ddq[1]};
}

} // namespace robot_sim
