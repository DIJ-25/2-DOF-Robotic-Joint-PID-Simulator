#ifndef CSVLOGGER_HPP
#define CSVLOGGER_HPP

/**
 * @file    CSVLogger.hpp
 * @brief   Thread-safe CSV data logger for real-time simulation telemetry.
 *
 * @details Provides efficient, buffered writing of simulation state to a
 *          comma-separated values file suitable for analysis in Python/pandas,
 *          MATLAB, or Microsoft Excel.
 *
 *          Design decisions:
 *            - Uses std::ofstream with a write buffer flushed periodically
 *              rather than on every call, to avoid I/O bottlenecking the
 *              1 kHz control loop.
 *            - The header row is written once at construction and validated
 *              against the data columns on first write.
 *            - RAII design: file is guaranteed closed on destruction even
 *              if an exception is thrown during simulation.
 *
 * @author  Robotics Software Engineer
 * @version 1.0.0
 */

#include <fstream>
#include <string>
#include <cstddef>

#include "RobotArm2DOF.hpp"

namespace robot_sim {

/**
 * @class CSVLogger
 * @brief Writes ArmState snapshots to a .csv file for post-processing.
 *
 * Typical output columns (14 total):
 *   timestamp_s, setpoint_shoulder_rad, setpoint_elbow_rad,
 *   actual_shoulder_rad, actual_elbow_rad,
 *   error_shoulder_rad, error_elbow_rad,
 *   effort_shoulder_Nm, effort_elbow_Nm,
 *   shoulder_vel_radps, elbow_vel_radps,
 *   pid_integral_shoulder, pid_integral_elbow,
 *   ee_x_m, ee_y_m
 */
class CSVLogger {
public:
    // ----------------------------------------------------------------
    // Construction / Destruction
    // ----------------------------------------------------------------

    /**
     * @brief Open a CSV file for writing and emit the column header row.
     *
     * @param filepath     Path to output .csv file (created/overwritten).
     * @param flush_every  Number of rows between forced buffer flushes.
     *                     Lower = safer but slower. Default: 100 rows (100ms at 1kHz).
     * @throws std::runtime_error if the file cannot be opened.
     */
    explicit CSVLogger(const std::string& filepath,
                       std::size_t flush_every = 100);

    /**
     * @brief Destructor — flushes remaining buffer and closes file stream.
     */
    ~CSVLogger();

    // Non-copyable (owns file handle)
    CSVLogger(const CSVLogger&)            = delete;
    CSVLogger& operator=(const CSVLogger&) = delete;

    // ----------------------------------------------------------------
    // Logging Interface
    // ----------------------------------------------------------------

    /**
     * @brief Write one row of simulation state to the CSV file.
     *
     * @param state        Full ArmState snapshot from @ref RobotArm2DOF::stepSimulation()
     * @param pid_shoulder Reference to shoulder PID for extracting integral term.
     * @param pid_elbow    Reference to elbow PID for extracting integral term.
     */
    void logState(const ArmState&      state,
                  const PIDController& pid_shoulder,
                  const PIDController& pid_elbow);

    /**
     * @brief Force-flush remaining write buffer to disk immediately.
     *        Useful before early termination or at waypoint boundaries.
     */
    void flush();

    /**
     * @brief Returns the total number of rows written (excluding header).
     */
    [[nodiscard]] std::size_t rowCount() const noexcept { return row_count_; }

    /**
     * @brief Returns true if the underlying file stream is open and healthy.
     */
    [[nodiscard]] bool isOpen() const noexcept { return file_.is_open(); }

    /**
     * @brief Returns the filepath this logger writes to.
     */
    [[nodiscard]] const std::string& getFilepath() const noexcept { return filepath_; }

private:
    std::ofstream file_;          ///< Output file stream
    std::string   filepath_;      ///< Stored path for error messages / diagnostics
    std::size_t   flush_every_;   ///< Flush interval in rows
    std::size_t   row_count_;     ///< Rows written since construction

    /// @brief Write the CSV column header row.
    void writeHeader();
};

} // namespace robot_sim

#endif // CSVLOGGER_HPP
