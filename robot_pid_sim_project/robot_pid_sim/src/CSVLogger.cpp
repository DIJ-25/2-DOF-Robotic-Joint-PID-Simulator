/**
 * @file    CSVLogger.cpp
 * @brief   Implementation of the buffered CSV telemetry logger.
 *
 * @author  Robotics Software Engineer
 * @version 1.0.0
 */

#include "CSVLogger.hpp"
#include <stdexcept>
#include <iomanip>
#include <cmath>

namespace robot_sim {

// ============================================================
// Constructor
// ============================================================
CSVLogger::CSVLogger(const std::string& filepath,
                     const std::size_t flush_every)
    : filepath_(filepath),
      flush_every_(flush_every),
      row_count_(0)
{
    file_.open(filepath_, std::ios::out | std::ios::trunc);
    if (!file_.is_open()) {
        throw std::runtime_error(
            "CSVLogger: Failed to open file for writing: " + filepath_
        );
    }

    // Set floating-point precision for all subsequent writes
    file_ << std::fixed << std::setprecision(8);

    writeHeader();
}

// ============================================================
// Destructor
// ============================================================
CSVLogger::~CSVLogger()
{
    if (file_.is_open()) {
        file_.flush();
        file_.close();
    }
}

// ============================================================
// writeHeader()
// ============================================================
void CSVLogger::writeHeader()
{
    file_ << "timestamp_s,"
          << "setpoint_shoulder_rad,"
          << "setpoint_elbow_rad,"
          << "actual_shoulder_rad,"
          << "actual_elbow_rad,"
          << "error_shoulder_rad,"
          << "error_elbow_rad,"
          << "effort_shoulder_Nm,"
          << "effort_elbow_Nm,"
          << "velocity_shoulder_radps,"
          << "velocity_elbow_radps,"
          << "integral_shoulder_Nm,"
          << "integral_elbow_Nm,"
          << "ee_x_m,"
          << "ee_y_m\n";
}

// ============================================================
// logState()
// ============================================================
void CSVLogger::logState(const ArmState&      state,
                          const PIDController& pid_shoulder,
                          const PIDController& pid_elbow)
{
    const double err_shoulder = state.setpoint_shoulder_rad - state.shoulder.position;
    const double err_elbow    = state.setpoint_elbow_rad    - state.elbow.position;

    file_ << state.timestamp_s               << ','
          << state.setpoint_shoulder_rad     << ','
          << state.setpoint_elbow_rad        << ','
          << state.shoulder.position         << ','
          << state.elbow.position            << ','
          << err_shoulder                    << ','
          << err_elbow                       << ','
          << state.shoulder.effort           << ','
          << state.elbow.effort              << ','
          << state.shoulder.velocity         << ','
          << state.elbow.velocity            << ','
          << pid_shoulder.getIntegralTerm()  << ','
          << pid_elbow.getIntegralTerm()     << ','
          << state.end_effector_x            << ','
          << state.end_effector_y            << '\n';

    ++row_count_;

    // Periodic flush — avoids holding too much data in OS buffer
    if (row_count_ % flush_every_ == 0) {
        file_.flush();
    }
}

// ============================================================
// flush()
// ============================================================
void CSVLogger::flush()
{
    if (file_.is_open()) {
        file_.flush();
    }
}

} // namespace robot_sim
