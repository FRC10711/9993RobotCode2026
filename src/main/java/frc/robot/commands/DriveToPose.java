// Adapted from:
// Copyright (c) 2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.trajectory.TrapezoidProfile.State;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.RobotContainer.DrivetrainIO;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class DriveToPose extends Command {
  private static final double drivekP = 1.8;
  private static final double drivekD = 0.0;
  private static final double thetakP = 5.0;
  private static final double thetakD = 0.5;

  private static final double driveMaxVelocity = 4.0;
  private static final double driveMaxVelocityTop = 4.0;
  private static final double driveMaxAcceleration = 3.5;
  private static final double driveMaxAccelerationTop = 1.5;
  private static final double driveMaxVelocityAuto = 4.0;
  private static final double driveMaxVelocityAutoTop = 3.0;
  private static final double driveMaxAccelerationAuto = 6.0;
  private static final double driveMaxAccelerationAutoTop = 1.5;

  private static final double thetaMaxVelocity = Units.degreesToRadians(500.0);
  private static final double thetaMaxVelocityTop = Units.degreesToRadians(120.0);
  private static final double thetaMaxAcceleration = 8.0;
  private static final double thetaMaxAccelerationTop = 6.0;
  private static final double thetaMaxVelocityAuto = Units.degreesToRadians(500.0);
  private static final double thetaMaxVelocityAutoTop = Units.degreesToRadians(120.0);
  private static final double thetaMaxAccelerationAuto = 8.0;
  private static final double thetaMaxAccelerationAutoTop = 6.0;

  private static final double driveTolerance = 0.02;
  private static final double thetaTolerance = Units.degreesToRadians(2.0);
  private static final double linearFFMinRadius = 0.01;
  private static final double linearFFMaxRadius = 0.05;
  private static final double thetaFFMinError = 0.0;
  private static final double thetaFFMaxError = 0.0;

  private static final double setpointMinVelocity = -0.5;
  private static final double minDistanceVelocityCorrection = 0.01;
  private static final double minLinearErrorReset = 0.3;
  private static final double minThetaErrorReset = Units.degreesToRadians(15.0);
  private static final double minLinearFFSReset = 0.2;
  private static final double minThetaFFSReset = 0.1;

  class Constants {
    private static final double loopPeriodSecs = Robot.defaultPeriodSecs;
  }

  private final double maxLinearSpeed;
  private final double maxAngularSpeed;

  private final DrivetrainIO drive;
  private final Supplier<Pose2d> target;

  private TrapezoidProfile driveProfile;
  private final PIDController driveController =
      new PIDController(0.0, 0.0, 0.0, Constants.loopPeriodSecs);
  private final ProfiledPIDController thetaController =
      new ProfiledPIDController(
          0.0, 0.0, 0.0, new TrapezoidProfile.Constraints(0.0, 0.0), Constants.loopPeriodSecs);

  private Translation2d lastSetpointTranslation = Translation2d.kZero;
  private Translation2d lastSetpointVelocity = Translation2d.kZero;
  private Rotation2d lastGoalRotation = Rotation2d.kZero;
  private double lastTime = 0.0;
  private double driveErrorAbs = 0.0;
  private double thetaErrorAbs = 0.0;
  private boolean running = false;
  private Supplier<Pose2d> robot;

  private Supplier<Translation2d> linearFF = () -> Translation2d.kZero;
  private DoubleSupplier omegaFF = () -> 0.0;

  public DriveToPose(DrivetrainIO drive, Supplier<Pose2d> target) {
    this.drive = drive;
    this.target = target;
    this.robot = drive::getPose;

    maxLinearSpeed = drive.getMaxLinearSpeedMetersPerSec();
    maxAngularSpeed = drive.getMaxAngularSpeedRadPerSec();

    // Enable continuous input for theta controller
    thetaController.enableContinuousInput(-Math.PI, Math.PI);

    if (drive != null) addRequirements(drive.drivetrain);
  }

  public DriveToPose(DrivetrainIO drive, Supplier<Pose2d> target, Supplier<Pose2d> robot) {
    this(drive, target);
    this.robot = robot;
  }

  public DriveToPose(
      DrivetrainIO drive,
      Supplier<Pose2d> target,
      Supplier<Pose2d> robot,
      Supplier<Translation2d> linearFF,
      DoubleSupplier omegaFF) {
    this(drive, target, robot);
    this.linearFF = linearFF;
    this.omegaFF = omegaFF;
  }

  @Override
  public void initialize() {
    resetProfile();
  }

  @Override
  public void execute() {
    running = true;

    driveController.setP(drivekP);
    driveController.setD(drivekD);
    driveController.setTolerance(driveTolerance);
    thetaController.setP(thetakP);
    thetaController.setD(thetakD);
    thetaController.setTolerance(thetaTolerance);

    // Update constraints
    double extensionS = MathUtil.clamp(1.0, 0.0, 1.0);
    extensionS = Math.sqrt(extensionS);
    driveProfile =
        new TrapezoidProfile(
            DriverStation.isAutonomous()
                ? new TrapezoidProfile.Constraints(
                    MathUtil.interpolate(driveMaxVelocityAuto, driveMaxVelocityAutoTop, extensionS),
                    MathUtil.interpolate(
                        driveMaxAccelerationAuto, driveMaxAccelerationAutoTop, extensionS))
                : new TrapezoidProfile.Constraints(
                    MathUtil.interpolate(driveMaxVelocity, driveMaxVelocityTop, extensionS),
                    MathUtil.interpolate(
                        driveMaxAcceleration, driveMaxAccelerationTop, extensionS)));
    thetaController.setConstraints(
        new TrapezoidProfile.Constraints(
            DriverStation.isAutonomous()
                ? MathUtil.interpolate(thetaMaxVelocityAuto, thetaMaxVelocityAutoTop, extensionS)
                : MathUtil.interpolate(thetaMaxVelocity, thetaMaxVelocityTop, extensionS),
            DriverStation.isAutonomous()
                ? MathUtil.interpolate(
                    thetaMaxAccelerationAuto, thetaMaxAccelerationAutoTop, extensionS)
                : MathUtil.interpolate(thetaMaxAcceleration, thetaMaxAccelerationTop, extensionS)));

    // Get current pose and target pose
    Pose2d currentPose = robot.get();
    Pose2d targetPose = target.get();

    Pose2d poseError = currentPose.relativeTo(targetPose);
    driveErrorAbs = poseError.getTranslation().getNorm();
    thetaErrorAbs = Math.abs(poseError.getRotation().getRadians());
    double linearFFScaler =
        MathUtil.clamp(
            (driveErrorAbs - linearFFMinRadius) / (linearFFMaxRadius - linearFFMinRadius),
            0.0,
            1.0);
    double thetaFFScaler =
        MathUtil.clamp(
            (Units.radiansToDegrees(thetaErrorAbs) - thetaFFMinError)
                / (thetaFFMaxError - thetaFFMinError),
            0.0,
            1.0);

    // Calculate drive velocity
    // Calculate setpoint velocity towards target pose
    var direction = targetPose.getTranslation().minus(lastSetpointTranslation).toVector();
    double setpointVelocity =
        direction.norm() <= minDistanceVelocityCorrection
            // Don't calculate velocity in direction when really close
            ? lastSetpointVelocity.getNorm()
            : lastSetpointVelocity.toVector().dot(direction) / direction.norm();
    setpointVelocity = Math.max(setpointVelocity, setpointMinVelocity);
    State driveSetpoint =
        driveProfile.calculate(
            Constants.loopPeriodSecs,
            new State(
                direction.norm(), -setpointVelocity), // Use negative as profile has zero at target
            new State(0.0, 0.0));
    double driveVelocityScalar =
        driveController.calculate(driveErrorAbs, driveSetpoint.position)
            + driveSetpoint.velocity * linearFFScaler;
    if (driveErrorAbs < driveController.getErrorTolerance()) driveVelocityScalar = 0.0;
    Rotation2d targetToCurrentAngle =
        currentPose.getTranslation().minus(targetPose.getTranslation()).getAngle();
    Translation2d driveVelocity = new Translation2d(driveVelocityScalar, targetToCurrentAngle);
    lastSetpointTranslation =
        new Pose2d(targetPose.getTranslation(), targetToCurrentAngle)
            .transformBy(new Transform2d(driveSetpoint.position, 0.0, Rotation2d.kZero))
            .getTranslation();
    lastSetpointVelocity = new Translation2d(driveSetpoint.velocity, targetToCurrentAngle);

    // Calculate theta speed
    double thetaSetpointVelocity =
        Math.abs((targetPose.getRotation().minus(lastGoalRotation)).getDegrees()) < 10.0
            ? (targetPose.getRotation().minus(lastGoalRotation)).getRadians()
                / (Timer.getTimestamp() - lastTime)
            : thetaController.getSetpoint().velocity;
    double thetaVelocity =
        thetaController.calculate(
                currentPose.getRotation().getRadians(),
                new State(targetPose.getRotation().getRadians(), thetaSetpointVelocity))
            + thetaController.getSetpoint().velocity * thetaFFScaler;
    if (thetaErrorAbs < thetaController.getPositionTolerance()) thetaVelocity = 0.0;
    lastGoalRotation = targetPose.getRotation();
    lastTime = Timer.getTimestamp();

    // Scale feedback velocities by input ff
    final double linearS = MathUtil.clamp(linearFF.get().getNorm() * 3.0, 0.0, 1.0);
    final double thetaS = MathUtil.clamp(Math.abs(omegaFF.getAsDouble()) * 3.0, 0.0, 1.0);
    driveVelocity = driveVelocity.interpolate(linearFF.get().times(maxLinearSpeed), linearS);
    thetaVelocity =
        MathUtil.interpolate(thetaVelocity, omegaFF.getAsDouble() * maxAngularSpeed, thetaS);
    ChassisSpeeds fieldVelocity = drive.getFieldVelocity();
    Translation2d linearFieldVelocity =
        new Translation2d(fieldVelocity.vxMetersPerSecond, fieldVelocity.vyMetersPerSecond);
    // Reset profiles if enough input or far enough away from setpoint
    if (linearS >= minLinearFFSReset
        || thetaS >= minThetaFFSReset
        || (DriverStation.isTeleop()
            && (Math.abs(driveSetpoint.position - driveErrorAbs) >= minLinearErrorReset
                || Math.abs(
                        MathUtil.angleModulus(
                            currentPose.getRotation().getRadians()
                                - thetaController.getSetpoint().position))
                    >= minThetaErrorReset))) {
      resetProfile();
    }

    // Command speeds
    if (drive != null) {
      drive.runVelocity(
          ChassisSpeeds.fromFieldRelativeSpeeds(
              driveVelocity.getX(),
              driveVelocity.getY(),
              thetaVelocity,
              currentPose.getRotation()));
    }

    // Log data
    Logger.recordOutput("DriveToPose/DistanceMeasured", driveErrorAbs);
    Logger.recordOutput("DriveToPose/DistanceSetpoint", driveSetpoint.position);
    Logger.recordOutput(
        "DriveToPose/VelocityMeasured",
        -linearFieldVelocity
                .toVector()
                .dot(targetPose.getTranslation().minus(currentPose.getTranslation()).toVector())
            / driveErrorAbs);
    Logger.recordOutput("DriveToPose/VelocitySetpoint", driveSetpoint.velocity);
    Logger.recordOutput("DriveToPose/ThetaMeasured", currentPose.getRotation().getRadians());
    Logger.recordOutput("DriveToPose/ThetaSetpoint", thetaController.getSetpoint().position);
    Logger.recordOutput(
        "DriveToPose/Setpoint",
        new Pose2d[] {
          new Pose2d(
              lastSetpointTranslation,
              Rotation2d.fromRadians(thetaController.getSetpoint().position))
        });
    Logger.recordOutput("DriveToPose/Goal", new Pose2d[] {targetPose});
  }

  private void resetProfile() {
    Pose2d currentPose = robot.get();
    Pose2d targetPose = target.get();
    ChassisSpeeds fieldVelocity = drive.getFieldVelocity();
    Translation2d linearFieldVelocity =
        new Translation2d(fieldVelocity.vxMetersPerSecond, fieldVelocity.vyMetersPerSecond);

    driveProfile =
        new TrapezoidProfile(
            DriverStation.isAutonomous()
                ? new TrapezoidProfile.Constraints(driveMaxVelocityAuto, driveMaxAccelerationAuto)
                : new TrapezoidProfile.Constraints(driveMaxVelocity, driveMaxAcceleration));

    driveController.reset();
    thetaController.reset(
        currentPose.getRotation().getRadians(), fieldVelocity.omegaRadiansPerSecond);
    lastSetpointTranslation = currentPose.getTranslation();
    lastSetpointVelocity = linearFieldVelocity;
    lastGoalRotation = targetPose.getRotation();
    lastTime = Timer.getTimestamp();
  }

  @Override
  public void end(boolean interrupted) {
    if (drive != null) drive.stop();
    running = false;
    // Clear logs
    Logger.recordOutput("DriveToPose/Setpoint", new Pose2d[] {});
    Logger.recordOutput("DriveToPose/Goal", new Pose2d[] {});
  }

  /** Checks if the robot pose is within the allowed drive and theta tolerances. */
  public boolean withinTolerance(double driveTolerance, Rotation2d thetaTolerance) {
    return running
        && Math.abs(driveErrorAbs) < driveTolerance
        && Math.abs(thetaErrorAbs) < thetaTolerance.getRadians();
  }
}
