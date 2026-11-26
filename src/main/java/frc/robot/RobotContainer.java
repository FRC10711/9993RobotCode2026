// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.DriveToPose;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;

public class RobotContainer extends SubsystemBase {
    public static class DrivetrainIO {
        private static final double maxSpeedMetersPerSec = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
        private static final double maxRotationSpeedRadPerSec = Math.PI;

        private final SwerveRequest.FieldCentric driveRequest = new SwerveRequest.FieldCentric().withDeadband(maxSpeedMetersPerSec * 0.05);
        private final SwerveRequest.ApplyRobotSpeeds velocityRequest = new SwerveRequest.ApplyRobotSpeeds();

        public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

        public Pose2d getPose() {
            return drivetrain.getState().Pose;
        }

        public ChassisSpeeds getFieldVelocity() {
            return drivetrain.getState().Speeds;
        }

        public double getMaxLinearSpeedMetersPerSec() {
            return maxSpeedMetersPerSec;
        }

        public double getMaxAngularSpeedRadPerSec() {
            return maxRotationSpeedRadPerSec;
        }

        public void runVelocity(ChassisSpeeds speeds) {
            drivetrain.setControl(velocityRequest.withSpeeds(speeds));
        }

        public void stop() {
            runVelocity(new ChassisSpeeds());
        }

        public Command resetHeading() {
            return drivetrain.runOnce(drivetrain::seedFieldCentric);
        }

        public void setJoystickDrive(CommandXboxController controller) {
            drivetrain.setDefaultCommand(
                    drivetrain.applyRequest(() -> driveRequest
                            .withVelocityX(-controller.getLeftY() * maxSpeedMetersPerSec * 0.6)
                            .withVelocityY(-controller.getLeftX() * maxSpeedMetersPerSec * 0.6)
                            .withRotationalRate(-controller.getRightX() * maxRotationSpeedRadPerSec * 0.6)));
        }
    }

    public final DrivetrainIO drivetrainIO = new DrivetrainIO();

    public final RobotIOInputsAutoLogged robotInputs = new RobotIOInputsAutoLogged();
    public final RobotIO io;

    private final Vision vision;
    private final AutoScore autoScore = new AutoScore();
    private final Visualizer visualizer = new Visualizer();

    private final CommandXboxController controller = new CommandXboxController(0);

    public RobotContainer() {
        startLogger();

        if (RobotBase.isReal()) {
            io = new RobotIOReal();
            vision = new Vision(autoScore::visionConsumer,
                new VisionIOPhotonVision(VisionConstants.cameraFLName, VisionConstants.robotToCameraFL_new),
                new VisionIOPhotonVision(VisionConstants.cameraFRName, VisionConstants.robotToCameraFR_new),
                new VisionIOPhotonVision(VisionConstants.cameraBLName, VisionConstants.robotToCameraBL_new),
                new VisionIOPhotonVision(VisionConstants.cameraBRName, VisionConstants.robotToCameraBR_new));
        } else {
            io = new RobotIOSim();
            vision = new Vision(autoScore::visionConsumer,
                new VisionIOPhotonVisionSim(VisionConstants.cameraFLName, VisionConstants.robotToCameraFL_new, drivetrainIO::getPose),
                new VisionIOPhotonVisionSim(VisionConstants.cameraFRName, VisionConstants.robotToCameraFR_new, drivetrainIO::getPose),
                new VisionIOPhotonVisionSim(VisionConstants.cameraBLName, VisionConstants.robotToCameraBL_new, drivetrainIO::getPose),
                new VisionIOPhotonVisionSim(VisionConstants.cameraBRName, VisionConstants.robotToCameraBR_new, drivetrainIO::getPose));
        }

        configureBindings();

        setDefaultCommand(run(() -> {
            switch (robotInputs.gamePieceState) {
                case None ->              runPose(ArmPose.Stow);
                case VerticalCoral ->     runPose(ArmPose.CoralTransit);
                case HorizontalCoral ->   runPose(ArmPose.L1Score);
                case Algae ->             runPose(ArmPose.AlgaeTransit);
            }
        }));
    }
    
    static final double pivotPositionToleranceDegrees       = 1;
    static final double extensionPositionToleranceMeters    = 0.04;
    static final double wristPositionToleranceDegrees       = 1;

    public boolean atTarget(ArmPose targetPose) {
        return
            MathUtil.isNear(targetPose.pivotPositionDegrees,    robotInputs.pivotPositionDegrees,       pivotPositionToleranceDegrees)      &&
            MathUtil.isNear(targetPose.extensionPositionMeters, robotInputs.extensionPositionMeters,    extensionPositionToleranceMeters)   &&
            MathUtil.isNear(targetPose.wristPositionDegrees,    robotInputs.wristPositionDegrees,       wristPositionToleranceDegrees);
    }

    @Override
    public void periodic() {
        io.updateInputs(robotInputs);
        Logger.processInputs("IO", robotInputs);

        Pose2d drivetrainPose = drivetrainIO.getPose(); 
        autoScore.updatePose();
        visualizer.update(drivetrainPose);

        Logger.recordOutput("Odometry/DriveTrainPose", drivetrainPose);
        Logger.recordOutput("Odometry/ReefPose", autoScore.poseEstimatorReef.getEstimatedPosition());
        Logger.recordOutput("Odometry/HubPose", autoScore.poseEstimatorHub.getEstimatedPosition());
        Logger.recordOutput("AutoScore/AlgaeScorePose", autoScore.hubAlgaePose);
        Logger.recordOutput("AutoScore/DriveTarget", autoScore.driveTarget);
    }

    public Command runPoseCommand(ArmPose targetPose) {
        return run(() -> runPose(targetPose)).until(() -> atTarget(targetPose));
    }

    private Command intakeCommand(ArmPose armPose, EffectorWantedState effectorState) {
        return runPoseCommand(armPose)
        .andThen(run(() -> io.setEffectorWantedState(effectorState))
                .handleInterrupt(() -> io.setEffectorWantedState(EffectorWantedState.Off)));
        // .until(() -> robotInputs.gamePieceState != GamePieceState.None);
    }

    void runPose(ArmPose targetPose) {
        boolean stopPivot       = (robotInputs.extensionPositionMeters > 0.3  && targetPose.pivotPositionDegrees < 30) || // going down from the top
                                  (robotInputs.wristPositionDegrees < 0       && targetPose.pivotPositionDegrees < 30);
        boolean stopExtension   = (robotInputs.pivotPositionDegrees < 5       && targetPose.extensionPositionMeters > 0.01) ||
                                  (robotInputs.extensionPositionMeters < 0.6  && targetPose.pivotPositionDegrees > 45 &&
                                   robotInputs.pivotPositionDegrees < 45      && targetPose.extensionPositionMeters > 0.6);
        boolean stopWrist       = (robotInputs.pivotPositionDegrees < 30      && targetPose.wristPositionDegrees < 0) ||
                                  (robotInputs.extensionPositionMeters < 0.25 && targetPose.wristPositionDegrees > 130);

        io.runArmPositions(
                stopPivot       ? robotInputs.pivotPositionDegrees      : targetPose.pivotPositionDegrees,
                stopExtension   ? robotInputs.extensionPositionMeters   : targetPose.extensionPositionMeters,
                stopWrist       ? robotInputs.wristPositionDegrees      : targetPose.wristPositionDegrees);
    }

    private void configureBindings() {
        drivetrainIO.setJoystickDrive(controller);

        controller.start().onTrue(drivetrainIO.resetHeading());
        controller.back().onTrue(io.getZeroCommand(this).ignoringDisable(true));

        controller.a().whileTrue(defer(() -> switch (robotInputs.gamePieceState) {
            case None ->            intakeCommand(ArmPose.CoralIntakeGround, EffectorWantedState.IntakeHorizontalCoralGround);
            case VerticalCoral ->   autoScore.alignReefCommand(ReefLevel.L2, true);
            case HorizontalCoral -> autoScore.alignReefCommand(ReefLevel.L1, true);
            case Algae ->           Commands.none();
        }));

        controller.b().whileTrue(defer(() -> switch (robotInputs.gamePieceState) {
            case None ->            intakeCommand(ArmPose.CoralIntakeGround, EffectorWantedState.IntakeVerticalCoralGround);
            case VerticalCoral ->   autoScore.alignReefCommand(ReefLevel.L2, false);
            case HorizontalCoral -> autoScore.alignReefCommand(ReefLevel.L1, false);
            case Algae ->           autoScore.alignHubCommand();
        }));

        controller.x().whileTrue(defer(() -> switch (robotInputs.gamePieceState) {
            case None ->            intakeCommand(ArmPose.AlgaeIntakeGround, EffectorWantedState.IntakeAlgae);
            case VerticalCoral ->   autoScore.alignReefCommand(ReefLevel.L3, true);
            case HorizontalCoral -> autoScore.alignReefCommand(ReefLevel.L1, true);
            case Algae ->           Commands.none();
        }));

        controller.y().whileTrue(defer(() -> switch (robotInputs.gamePieceState) {
            case None ->            Commands.none();
            case VerticalCoral ->   autoScore.alignReefCommand(ReefLevel.L3, false);
            case HorizontalCoral -> autoScore.alignReefCommand(ReefLevel.L1, false);
            case Algae ->           Commands.none();
        }));

        controller.leftTrigger().whileTrue(autoScore.alignReefCommand(ReefLevel.L4, true));
        controller.rightTrigger().whileTrue(autoScore.alignReefCommand(ReefLevel.L4, false));

        controller.rightBumper().whileTrue(autoScore.ejectCommand());
    }

    public class AutoScore {
        private static final double tagIntermediateOffsetX = 1;
        private static final double tagScoreOffsetX = 0.55;
        private static final double tagScoreOffsetY = 0.19;

        private static final Translation2d tagScoreOffsetL = new Translation2d(tagScoreOffsetX, -tagScoreOffsetY);
        private static final Translation2d tagScoreOffsetR = new Translation2d(tagScoreOffsetX, +tagScoreOffsetY);

        private static final Pose3d tag7Pose = VisionConstants.aprilTagLayout.getTagPose(7).get();

        private static final ChassisSpeeds forwardEjectionBackoffSpeed  = new ChassisSpeeds(-1, 0, 0);
        private static final ChassisSpeeds backwardEjectionBackoffSpeed = new ChassisSpeeds(1, 0, 0);

        private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(drivetrainIO.drivetrain.getModuleLocations());
        private final SwerveDrivePoseEstimator poseEstimatorReef = new SwerveDrivePoseEstimator(kinematics, Rotation2d.kZero, drivetrainIO.drivetrain.getState().ModulePositions, Pose2d.kZero);
        private final SwerveDrivePoseEstimator poseEstimatorHub = new SwerveDrivePoseEstimator(kinematics, Rotation2d.kZero, drivetrainIO.drivetrain.getState().ModulePositions, Pose2d.kZero);

        private Pose2d driveTarget = Pose2d.kZero;
        private DriveToPose driveToPose = new DriveToPose(drivetrainIO, () -> driveTarget, this::getRobotPose);

        private ScoreTarget currentTarget = null;

        class ScoreTarget {
            private final Pose2d intermediateTarget;
            private final Pose2d alignTarget;
            private final ArmPose armPose;
            private final EffectorWantedState effectorPrepState;
            private final EffectorWantedState effectorEjectState;
            private final ChassisSpeeds ejectBackoffSpeed;

            ScoreTarget(ReefLevel reefLevel, boolean isLeft) {
                ReefLevel level = robotInputs.gamePieceState == GamePieceState.HorizontalCoral ? ReefLevel.L1 : reefLevel;

                Pose2d targetPose = tag7Pose.toPose2d();
                boolean isFront =
                    level == ReefLevel.L1 ||
                    level == ReefLevel.L4 || // disable L4Backwards
                    poseEstimatorReef.getEstimatedPosition().getRotation().minus(targetPose.getRotation()).getCos() < 0;

                Rotation2d targetRotation = isFront ? Rotation2d.k180deg : Rotation2d.kZero;
                Translation2d tagScoreOffset = isLeft ? tagScoreOffsetL : tagScoreOffsetR;
                intermediateTarget = targetPose.plus(new Transform2d(tagIntermediateOffsetX, 0, targetRotation));
                alignTarget = targetPose.plus(new Transform2d(tagScoreOffset, targetRotation));

                armPose = switch (level) {
                    case L1 -> ArmPose.L1Score;
                    case L2 -> isFront ? ArmPose.L2ScoreForwards : ArmPose.L2ScoreBackwards;
                    case L3 -> isFront ? ArmPose.L3ScoreForwards : ArmPose.L3ScoreBackwards;
                    case L4 -> ArmPose.L4ScoreForwards;
                };

                effectorPrepState = 
                    level == ReefLevel.L1   ? EffectorWantedState.Off :
                    isFront                 ? EffectorWantedState.IndexCoralForward : EffectorWantedState.IndexCoralBackward;
                
                effectorEjectState =
                    level == ReefLevel.L1   ? EffectorWantedState.EjectCoralHorizontal :
                    isFront                 ? EffectorWantedState.EjectCoralForwards : EffectorWantedState.EjectCoralBackwards;
                
                ejectBackoffSpeed = isFront ? forwardEjectionBackoffSpeed : backwardEjectionBackoffSpeed;
            }

            ScoreTarget() {
                intermediateTarget = hubAlgaePose;
                alignTarget = hubAlgaePose;
                armPose = ArmPose.AlgaeScoreHub;
                effectorPrepState = EffectorWantedState.IntakeAlgae;
                effectorEjectState = EffectorWantedState.EjectAlgae;
                ejectBackoffSpeed = forwardEjectionBackoffSpeed;
            }
        }

        private Command driveCommand(Pose2d target) {
            return driveToPose.beforeStarting(() -> driveTarget = target);
        }

        private static final double reefNearDriveToleranceMeters = 2;
        private static final Rotation2d reefNearThetaTolerance    = new Rotation2d(Degrees.of(10).in(Radians));

        private static final double reefAlignDriveToleranceMeters = 0.02;
        private static final Rotation2d reefAlignedThetaTolerance = new Rotation2d(Degrees.of(2).in(Radians));

        public Command alignReefCommand(ReefLevel level, boolean isLeft) {
            return defer(() -> {
                ScoreTarget target = new ScoreTarget(level, isLeft);
                currentTarget = target;
                return Commands.parallel(
                    driveCommand(target.intermediateTarget),
                    Commands.waitUntil(() -> driveToPose.withinTolerance(reefNearDriveToleranceMeters, reefNearThetaTolerance))
                        .andThen(Commands.parallel(
                            Commands.runOnce(() -> driveTarget = target.alignTarget),
                            runPoseCommand(target.armPose),
                            Commands.runOnce(() -> {if (target.effectorPrepState != EffectorWantedState.Off) io.setEffectorWantedState(target.effectorPrepState);})
                        ))
                ); 
            }).finallyDo(() -> CommandScheduler.getInstance().removeComposedCommand(driveToPose));
        }

        Pose2d getRobotPose() {
            if (robotInputs.gamePieceState == GamePieceState.Algae) return poseEstimatorHub.getEstimatedPosition();
            else return poseEstimatorReef.getEstimatedPosition();
        }

        private final Pose2d hubAlgaePose = new Pose2d(Inches.of(120), Inches.of(159), Rotation2d.kZero);
        private final ScoreTarget hubAlgaeTarget = new ScoreTarget();

        Command alignHubCommand() {
            DriveToPose alignHub = new DriveToPose(drivetrainIO, () -> hubAlgaePose, poseEstimatorHub::getEstimatedPosition);
            currentTarget = hubAlgaeTarget;
            return alignHub.alongWith(
                    Commands.waitUntil(() -> alignHub.withinTolerance(0.3, new Rotation2d(Degrees.of(10).in(Radians))))
                        .andThen(runPoseCommand(ArmPose.AlgaeScoreHub))
                );
        }

        public Command ejectCommand() {
            return run(() -> io.setEffectorWantedState(currentTarget.effectorEjectState))
                .until(() -> robotInputs.gamePieceState == GamePieceState.None)
                .andThen(Commands.run(() -> drivetrainIO.runVelocity(currentTarget.ejectBackoffSpeed)).withTimeout(.6))
                .onlyIf(() -> currentTarget != null && atTarget(currentTarget.armPose) && io.effectorReadyToEject());
        }

        public void updatePose() {
            SwerveDriveState driveState = drivetrainIO.drivetrain.getState();
            double timestamp = Utils.currentTimeToFPGATime(driveState.Timestamp);
            poseEstimatorReef.updateWithTime(timestamp, driveState.RawHeading, driveState.ModulePositions);
            poseEstimatorHub.updateWithTime(timestamp, driveState.RawHeading, driveState.ModulePositions);
        }

        public void visionConsumer(Pose2d visionRobotPoseMeters, double timestampSeconds, Matrix<N3, N1> visionMeasurementStdDevs) {
            double fieldCenterX = VisionConstants.aprilTagLayout.getFieldLength() / 2;
            if (visionRobotPoseMeters.getMeasureX().in(Meters) < fieldCenterX) {
                // only add pose mesurement when we are on blue side of the field (tag25, 26)
                // only update vision pose (used for auto score, do not update the drivetrain pose)
                poseEstimatorHub.addVisionMeasurement(visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
            }
            if (visionRobotPoseMeters.getMeasureX().in(Meters) > fieldCenterX) {
                // only add pose mesurement when we are on red side of the field (tag7)
                // only update vision pose (used for auto score, do not update the drivetrain pose)
                poseEstimatorReef.addVisionMeasurement(visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
            }
        }
    }

    public Command getAutonomousCommand() {
        return Commands.none();
    }

    private void startLogger() {
        if (RobotBase.isReal()) {
            // Logger.addDataReceiver(new WPILOGWriter());
            Logger.addDataReceiver(new NT4Publisher());
        } else {
            Logger.addDataReceiver(new NT4Publisher());
        }
        Logger.start();
    }

    enum ReefLevel {
        L1,
        L2,
        L3,
        L4
    }

    enum GamePieceState {
        None,
        VerticalCoral,
        HorizontalCoral,
        Algae;
    }

    enum EffectorWantedState {
        Off,
        IntakeVerticalCoralGround,
        IntakeHorizontalCoralGround,
        IntakeAlgae,
        IndexCoralForward,
        IndexCoralBackward,
        EjectCoralForwards,
        EjectCoralBackwards,
        EjectCoralHorizontal,
        EjectAlgae,
    };

    enum ArmPose {
        Stow(4, 0, 120),
        CoralTransit(70, 0, 80),
        AlgaeTransit(70, 0, -20),

        CoralIntakeGround(1, 0.0, 3),
        CoralIntakeStation(70.0, 0.03, -31.0),

        AlgaeIntakeGround(32, 0, -85.0),
        AlgaeScoreHub(70, 1.0, -25),

        L1Score(38.0, 0.0, -8.0),
        L2ScoreForwards(38.0, 0.24, 105.0 /* 118(2910's)TODO */),
        L2ScoreBackwards(107.0, 0.0, 130.0),
        L3ScoreForwards(56.0, 0.4826, 85.0 /* 95(2910's)TODO */),
        L3ScoreBackwards(100.0, 0.3002, 115),
        L4ScoreForwards(70.5, 1.00, 40),
        L4ScoreBackwards(98.0, 1.00, 146);

        final double pivotPositionDegrees;
        final double extensionPositionMeters;
        final double wristPositionDegrees;

        ArmPose(double pivotPositionDegrees, double extensionPositionMeters, double wristPositionDegrees) {
            this.pivotPositionDegrees       = pivotPositionDegrees;
            this.extensionPositionMeters    = extensionPositionMeters;
            this.wristPositionDegrees       = wristPositionDegrees;
        }
    }

    class Visualizer {
        private static final String mechanism3dLogKey = "Mechanism3d/Superstructure";

        private static final Pose3d PIVOT_BASE_POSE = new Pose3d(-0.261250, 0, 0.325, Rotation3d.kZero);
        private static final double WRIST_MOUNT_OFFSET = 0.4;
        private static final Transform3d STAGE3_TO_WRIST_OFFSET     = new Transform3d(0.23 + WRIST_MOUNT_OFFSET, 0.0, -0.13, Rotation3d.kZero);
        private static final Transform3d INTAKE_TO_VERTICAL_CORAL   = new Transform3d(0.1, 0, -0.15, Rotation3d.kZero);
        private static final Transform3d INTAKE_TO_HORIZONTAL_CORAL = new Transform3d(0.25, 0, -0.15, new Rotation3d(0, 0, Math.PI / 2));
        private static final Pose3d INFINITY = new Pose3d(Double.POSITIVE_INFINITY, 0, 0, Rotation3d.kZero);

        void update(Pose2d robotPose) {
            Rotation3d pivotRotation = new Rotation3d(0, - Units.degreesToRadians(robotInputs.pivotPositionDegrees), 0);
            Transform3d extensionTransform = new Transform3d(robotInputs.extensionPositionMeters / 2.0, 0, 0, Rotation3d.kZero);

            Pose3d stage1Pose = PIVOT_BASE_POSE.plus(new Transform3d(0, 0, 0, pivotRotation));
            Pose3d stage2Pose = stage1Pose.plus(extensionTransform);
            Pose3d stage3Pose = stage2Pose.plus(extensionTransform);

            Pose3d wristMountPose = stage3Pose.plus(STAGE3_TO_WRIST_OFFSET);

            Rotation3d wristRotation = new Rotation3d(0, - Units.degreesToRadians(robotInputs.wristPositionDegrees), 0);
            Rotation3d finalIntakeOrientation = pivotRotation.rotateBy(wristRotation);
            Translation3d rotatedIntakeOffset = Translation3d.kZero.rotateBy(finalIntakeOrientation);

            Pose3d intakePose = new Pose3d(wristMountPose.getTranslation().minus(rotatedIntakeOffset), finalIntakeOrientation);

            Pose3d pose3d = new Pose3d(robotPose);
            Pose3d verticalCoralPose    = pose3d.transformBy(new Transform3d(Pose3d.kZero, intakePose.plus(INTAKE_TO_VERTICAL_CORAL)));
            Pose3d horizontalCoralPose  = pose3d.transformBy(new Transform3d(Pose3d.kZero, intakePose.plus(INTAKE_TO_HORIZONTAL_CORAL)));

            Logger.recordOutput(mechanism3dLogKey, new Pose3d[] {stage1Pose, stage2Pose, stage3Pose, intakePose});
            Logger.recordOutput(mechanism3dLogKey + "/VerticalCoralPose",     robotInputs.gamePieceState == GamePieceState.VerticalCoral      ? verticalCoralPose     : INFINITY);
            Logger.recordOutput(mechanism3dLogKey + "/HorizontalCoralPose",   robotInputs.gamePieceState == GamePieceState.HorizontalCoral    ? horizontalCoralPose   : INFINITY);
        }
    }
}
