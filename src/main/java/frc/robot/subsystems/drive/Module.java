// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import static frc.robot.subsystems.drive.DriveConstants.*;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import org.littletonrobotics.junction.Logger;

public class Module {
  private final ModuleIO io;
  private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
  private final int index;

  private final Alert driveDisconnectedAlert;
  private final Alert turnDisconnectedAlert;
  private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[] {};

  private static final double turnStopThresholdRad = Math.toRadians(2.0);

  private static final double turnRestartThresholdRad = Math.toRadians(4.0);

  private boolean turnControllerActive = true;

  // Prevent optimization from rapidly switching around 90 degrees
  private static final double optimizeEnterRad = Math.toRadians(95.0);
  private static final double optimizeExitRad = Math.toRadians(85.0);

  // Hold steering angle when stationary
  private static final double stoppedSpeedThreshold = 0.01; // m/s

  private boolean driveReversed = false;
  private Rotation2d lastSteeringAngle = null;

  public Module(ModuleIO io, int index) {
    this.io = io;
    this.index = index;
    driveDisconnectedAlert =
        new Alert(
            "Disconnected drive motor on module " + Integer.toString(index) + ".",
            AlertType.kError);
    turnDisconnectedAlert =
        new Alert(
            "Disconnected turn motor on module " + Integer.toString(index) + ".", AlertType.kError);
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Drive/Module" + Integer.toString(index), inputs);

    // Calculate positions for odometry
    int sampleCount = inputs.odometryTimestamps.length; // All signals are sampled together
    odometryPositions = new SwerveModulePosition[sampleCount];
    for (int i = 0; i < sampleCount; i++) {
      double positionMeters = inputs.odometryDrivePositionsRad[i] * wheelRadiusMeters;
      Rotation2d angle = inputs.odometryTurnPositions[i];
      odometryPositions[i] = new SwerveModulePosition(positionMeters, angle);
    }

    // Update alerts
    driveDisconnectedAlert.set(!inputs.driveConnected);
    turnDisconnectedAlert.set(!inputs.turnConnected);
  }

  public void runSetpoint(SwerveModuleState state, boolean forceAngle) {
    Rotation2d currentAngle = getAngle();

    // Initialize to the actual module position
    if (lastSteeringAngle == null) {
      lastSteeringAngle = currentAngle;
    }

    // Hold the previous steering target when stationary
    if (Math.abs(state.speedMetersPerSecond) < stoppedSpeedThreshold && !forceAngle) {

      state.speedMetersPerSecond = 0.0;
      state.angle = lastSteeringAngle;

    } else {

      // Calculate error BEFORE optimization
      double rawErrorRad = Math.abs(state.angle.minus(currentAngle).getRadians());

      // Optimization hysteresis
      if (driveReversed) {
        if (rawErrorRad < optimizeExitRad) {
          driveReversed = false;
        }
      } else {
        if (rawErrorRad > optimizeEnterRad) {
          driveReversed = true;
        }
      }

      // Apply optimization
      if (driveReversed) {
        state.angle = state.angle.plus(Rotation2d.kPi);
        state.speedMetersPerSecond *= -1.0;
      }

      // Remember the optimized steering target
      lastSteeringAngle = state.angle;

      // Cosine compensation, preventing unintended speed reversal
      double cosine = state.angle.minus(currentAngle).getCos();
      state.speedMetersPerSecond *= Math.max(0.0, cosine);
    }

    // Additional diagnostic logging
    Logger.recordOutput("Drive/Module" + index + "/DriveReversed", driveReversed);

    Logger.recordOutput(
        "Drive/Module" + index + "/HoldingAngle",
        !forceAngle
            && Math.abs(state.speedMetersPerSecond) == 0.0
            && state.angle == lastSteeringAngle);

    // Calculate shortest angular error
    double turnErrorRad = state.angle.minus(getAngle()).getRadians();

    double absErrorRad = Math.abs(turnErrorRad);

    // Hysteresis
    if (turnControllerActive) {
      if (absErrorRad <= turnStopThresholdRad) {
        turnControllerActive = false;
      }
    } else {
      if (absErrorRad >= turnRestartThresholdRad) {
        turnControllerActive = true;
      }
    }

    // Apply drive setpoint as usual
    io.setDriveVelocity(state.speedMetersPerSecond / wheelRadiusMeters);

    // Apply steering setpoint only when needed
    if (turnControllerActive) {
      io.setTurnPosition(state.angle);
    } else {
      io.setTurnOpenLoop(0.0);
    }

    // Log deadband behavior
    Logger.recordOutput("Drive/Module" + index + "/TurnControllerActive", turnControllerActive);

    Logger.recordOutput("Drive/Module" + index + "/TurnErrorDegrees", Math.toDegrees(turnErrorRad));

    Logger.recordOutput("Drive/Module" + index + "/StateAngleDegrees", state.angle.getDegrees());

    Logger.recordOutput("Drive/Module" + index + "/getAngleResultDegrees", getAngle().getDegrees());

    Logger.recordOutput(
        "Drive/Module" + index + "/TurnErrorAbsoluteDegrees", Math.toDegrees(absErrorRad));
  }

  /** Runs the module with the specified output while controlling to zero degrees. */
  public void runCharacterization(double output) {
    io.setDriveOpenLoop(output);
    io.setTurnPosition(Rotation2d.kZero);
  }

  /** Disables all outputs to motors. */
  public void stop() {
    io.setDriveOpenLoop(0.0);
    io.setTurnOpenLoop(0.0);
  }

  /** Returns the current turn angle of the module. */
  public Rotation2d getAngle() {
    return inputs.turnPosition;
  }

  /** Returns the current drive position of the module in meters. */
  public double getPositionMeters() {
    return inputs.drivePositionRad * wheelRadiusMeters;
  }

  /** Returns the current drive velocity of the module in meters per second. */
  public double getVelocityMetersPerSec() {
    return inputs.driveVelocityRadPerSec * wheelRadiusMeters;
  }

  /** Returns the module position (turn angle and drive position). */
  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(getPositionMeters(), getAngle());
  }

  /** Returns the module state (turn angle and drive velocity). */
  public SwerveModuleState getState() {
    return new SwerveModuleState(getVelocityMetersPerSec(), getAngle());
  }

  /** Returns the module positions received this cycle. */
  public SwerveModulePosition[] getOdometryPositions() {
    return odometryPositions;
  }

  /** Returns the timestamps of the samples received this cycle. */
  public double[] getOdometryTimestamps() {
    return inputs.odometryTimestamps;
  }

  /** Returns the module position in radians. */
  public double getWheelRadiusCharacterizationPosition() {
    return inputs.drivePositionRad;
  }

  /** Returns the module velocity in rad/sec. */
  public double getFFCharacterizationVelocity() {
    return inputs.driveVelocityRadPerSec;
  }
}
