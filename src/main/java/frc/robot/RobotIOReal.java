package frc.robot;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.RobotContainer.EffectorWantedState;
import frc.robot.RobotContainer.GamePieceState;
import frc.robot.generated.TunerConstants;

public class RobotIOReal implements RobotIO {
    //
    // Hardware Constants
    //

    private static final int pivotMotor1Id = 20;
    private static final int pivotMotor2Id = 21;
    private static final int pivotMotor3Id = 22;

    private static final int extensionMotor1Id = 23;
    private static final int extensionMotor2Id = 24;
    private static final int extensionMotor3Id = 25;

    private static final int wristMotorId = 51;

    private static final int effectorLeftMotorId = 53;
    private static final int effectorRightMotorId = 52;
    private static final int effectorMiddleMotorId = 54;

    private static final int canrangeTLId = 62;
    private static final int canrangeTMId = 61;
    private static final int canrangeTRId = 59;
    private static final int canrangeBMId = 60;

    private static final int candleId = 30;

    private static final NeutralModeValue defaultBreakMode = NeutralModeValue.Brake;

    private static final double pivotGearRatio = 120.83;
    private static final double extensionGearRatio = (62.0 / 76.0) * (50.0 / 20.0) * (40.0 / 26.0) * (32.0 / 16.0);
    private static final double wristGearRatio = (50.0 / 9.0) * (38.0 / 12.0) * (38.0 / 12.0); // 25.0;

    private static final double pivotToExtensionCouplingRatio = 76.0 / 62.0;
    private static final double extensionDrumDiameterMeters = 32.8 * 0.001; // REV-21-2016
    private static final double extensionRotationsToMeters = extensionDrumDiameterMeters * Math.PI * 2;

    private static final double wristZeroPositionDegrees = 135;

    //
    // Program States
    // 

    private final VoltageOut voltageControl = new VoltageOut(0);

    private final ArrayList<BaseStatusSignal> signals = new ArrayList<>();

    private final MotorIOTalonFX pivotMotor     = initPivotMotor();
    private final MotorIOTalonFX extensionMotor = initExtensionMotor();
    private final MotorIOTalonFX wristMotor     = initWristMotor();

    private final EffectorIOReal effector = new EffectorIOReal(signals);

    private boolean zeroed = false;
    private double pivotRotations = 0;

    // it seems adding these signals improves the closed loop control of the arm
    private final DebugStatus pivotStatus = new DebugStatus(pivotMotor.talon, signals);
    private final DebugStatus extensionStatus = new DebugStatus(extensionMotor.talon, signals);

    RobotIOReal() {
        StatusCode frequencyStatus = BaseStatusSignal.setUpdateFrequencyForAll(20, signals);
        Logger.recordOutput("SignalFrequencyStatus", frequencyStatus.toString());
    }

    @Override
    public void updateInputs(RobotIOInputs inputs) {
        BaseStatusSignal.refreshAll(signals);

        pivotRotations       = pivotMotor.position.getValueAsDouble() / pivotGearRatio;
        double extensionRotations   = extensionMotor.position.getValueAsDouble() / extensionGearRatio - pivotRotations * pivotToExtensionCouplingRatio;
        double wristRotations       = wristMotor.position.getValueAsDouble() / wristGearRatio;

        inputs.pivotPositionDegrees     = Units.rotationsToDegrees(pivotRotations);
        inputs.extensionPositionMeters  = extensionRotations * extensionRotationsToMeters;
        inputs.wristPositionDegrees     = Units.rotationsToDegrees(wristRotations);
        inputs.gamePieceState           = effector.getGamePieceState();

        extensionStatus.logOutputs("ExtensionMotor");
    }

    class DebugStatus {
        final StatusSignal<Angle> position;
        final StatusSignal<AngularVelocity> velocity;
        final StatusSignal<AngularAcceleration> acceleration;
        final StatusSignal<Voltage> voltage;
        final StatusSignal<Current> current;
        final StatusSignal<Boolean> motionMagicAtTarget;
        final StatusSignal<Boolean> motionMagicIsRunning;
        final StatusSignal<Double> closedLoopReference;
        final StatusSignal<Double> closedLoopReferenceSlope;
        final StatusSignal<Double> closedLoopOutput;
        final StatusSignal<Double> closedLoopError;
        final StatusSignal<Double> closedLoopProportionalOutput;
        final StatusSignal<Double> closedLoopDerivativeOutput;
        final StatusSignal<Double> closedLoopFeedForward;

        DebugStatus(TalonFX talon, ArrayList<BaseStatusSignal> signals) {
            signals.add(position = talon.getPosition());
            signals.add(velocity = talon.getVelocity());
            signals.add(acceleration = talon.getAcceleration());
            signals.add(voltage  = talon.getMotorVoltage());
            signals.add(current  = talon.getStatorCurrent());
            signals.add(motionMagicAtTarget = talon.getMotionMagicAtTarget());
            signals.add(motionMagicIsRunning = talon.getMotionMagicIsRunning());
            signals.add(closedLoopReference = talon.getClosedLoopReference());
            signals.add(closedLoopReferenceSlope = talon.getClosedLoopReferenceSlope());
            signals.add(closedLoopOutput = talon.getClosedLoopOutput());
            signals.add(closedLoopError = talon.getClosedLoopError());
            signals.add(closedLoopProportionalOutput = talon.getClosedLoopProportionalOutput());
            signals.add(closedLoopDerivativeOutput = talon.getClosedLoopDerivativeOutput());
            signals.add(closedLoopFeedForward = talon.getClosedLoopFeedForward());
        }

        void logOutputs(String logKey) {
            Logger.recordOutput(logKey + "/Position", position.getValueAsDouble());
            Logger.recordOutput(logKey + "/Velocity", velocity.getValueAsDouble());
            Logger.recordOutput(logKey + "/Acceleration", acceleration.getValueAsDouble());
            Logger.recordOutput(logKey + "/Voltage", voltage.getValueAsDouble());
            Logger.recordOutput(logKey + "/Current", current.getValueAsDouble());
            Logger.recordOutput(logKey + "/MotionMagicAtTarget", motionMagicAtTarget.getValue());
            Logger.recordOutput(logKey + "/MotionMagicIsRunning", motionMagicIsRunning.getValue());

            double error = closedLoopError.getValueAsDouble();
            Logger.recordOutput(logKey + "/ClosedLoopErrorFinite", Double.isFinite(error));
            Logger.recordOutput(logKey + "/ClosedLoopErrorRaw", error);
            Logger.recordOutput(logKey + "/ClosedLoopErrorStatus", closedLoopError.getStatus().toString());
            Logger.recordOutput(logKey + "/ClosedLoopErrorTimestamp", closedLoopError.getTimestamp().getTime());

            Logger.recordOutput(logKey + "/ClosedLoopReference", closedLoopReference.getValueAsDouble());
            Logger.recordOutput(logKey + "/ClosedLoopReferenceSlope", closedLoopReferenceSlope.getValueAsDouble());
            Logger.recordOutput(logKey + "/ClosedLoopOutput", closedLoopOutput.getValueAsDouble());
            Logger.recordOutput(logKey + "/ClosedLoopProportionalOutput", closedLoopProportionalOutput.getValueAsDouble());
            Logger.recordOutput(logKey + "/ClosedLoopDerivativeOutput", closedLoopDerivativeOutput.getValueAsDouble());
            Logger.recordOutput(logKey + "/ClosedLoopFeedForward", closedLoopFeedForward.getValueAsDouble());
        }
    }

    @Override
    public void runArmPositions(double pivotPositionDegrees, double extensionPositionMeters, double wristPositionDegrees) {
        if (!zeroed) return;

        double targetPivotRotations = Units.degreesToRotations(pivotPositionDegrees);
        double extensionRotations   = extensionPositionMeters / extensionRotationsToMeters + this.pivotRotations * pivotToExtensionCouplingRatio;
        double wristRotations       = Units.degreesToRotations(wristPositionDegrees);

        pivotMotor.runPosition(targetPivotRotations * pivotGearRatio);
        extensionMotor.runPosition(extensionRotations * extensionGearRatio);
        wristMotor.runPosition(wristRotations * wristGearRatio);
    }

    public void pivotRunVoltage(double voltage) {
        pivotMotor.talon.setControl(voltageControl.withOutput(voltage));
    }

    public void pivotStop() {
        pivotMotor.talon.stopMotor();
    }

    public void pivotRunPosition(double pivotPositionDegrees) {
        double pivotRotations       = Units.degreesToRotations(pivotPositionDegrees);
        Logger.recordOutput("Arm/RequestPivot", pivotPositionDegrees);
        Logger.recordOutput("Arm/RotationPivot", pivotRotations);
        Logger.recordOutput("Arm/FinalPivot", pivotRotations * pivotGearRatio);
        pivotMotor.runPosition(pivotRotations * pivotGearRatio);
    }

    public void extensionRunPosition(double extensionPositionMeters) {
        double extensionRotations   = extensionPositionMeters / extensionRotationsToMeters;
        extensionMotor.runPosition(extensionRotations * extensionGearRatio);
    }

    public void wristRunPosition(double wristPositionDegrees) {
        double wristRotations       = Units.degreesToRotations(wristPositionDegrees);
        wristMotor.runPosition(wristRotations * wristGearRatio);
    }

    @Override
    public void setEffectorWantedState(EffectorWantedState wantedState) {
        effector.setWantedState(wantedState);
    }

    @Override
    public boolean effectorReadyToEject() {
        return effector.readyToEject();
    }

    @Override
    public Command getZeroCommand(RobotContainer robot) {
        return robot.runOnce(() -> {
                zeroed = false;
                tryUntilOk(5, () -> pivotMotor.talon.setPosition(0));
                tryUntilOk(5, () -> extensionMotor.talon.setPosition(0));
                tryUntilOk(5, () -> wristMotor.talon.setPosition(Units.degreesToRotations(wristZeroPositionDegrees) * wristGearRatio));
        })
        .andThen(new WaitCommand(0.2))
        .andThen(() -> zeroed = true);
    }

    class EffectorIOReal extends SubsystemBase {
        final MotorIOTalonFX motorL, motorR, motorM;
        final ProximityIOCANrange tl, tm, tr, bm;

        final StatusSignal<AngularVelocity> motorMVelocity;
        final StatusSignal<Current> motorMCurrent;

        private GamePieceState gamePieceState = GamePieceState.None;
        private EffectorWantedState wantedState = EffectorWantedState.Off;

        private boolean readyToEject = false;

        EffectorIOReal(List<BaseStatusSignal> signals) {
            TalonFXConfiguration config = new TalonFXConfiguration();
            config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
            config.CurrentLimits.SupplyCurrentLimit = 40;

            config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
            motorL = new MotorIOTalonFX(effectorLeftMotorId, config, signals);
            config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
            motorR = new MotorIOTalonFX(effectorRightMotorId, config, signals);
            config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
            motorM = new MotorIOTalonFX(effectorMiddleMotorId, config, signals);

            signals.add(motorMVelocity = motorM.talon.getVelocity());
            signals.add(motorMCurrent = motorM.talon.getSupplyCurrent());

            tl = new ProximityIOCANrange(canrangeTLId, signals);
            tm = new ProximityIOCANrange(canrangeTMId, signals);
            tr = new ProximityIOCANrange(canrangeTRId, signals);
            bm = new ProximityIOCANrange(canrangeBMId, signals);
        }

        @Override
        public void periodic() {

            Logger.recordOutput("Effector/TL", tl.isDetected());
            Logger.recordOutput("Effector/TM", tm.isDetected());
            Logger.recordOutput("Effector/TR", tr.isDetected());
            Logger.recordOutput("Effector/BM", bm.isDetected());
            Logger.recordOutput("Effector/RollerVelocityRps", motorMVelocity.getValueAsDouble());
            Logger.recordOutput("Effector/RollerCurrent", motorMCurrent.getValueAsDouble());

            MotorState motorState = switch (gamePieceState) {
                case None -> switch (wantedState) {
                    case IntakeVerticalCoralGround -> MotorState.IntakeVerticalCoralGround;
                    case IntakeHorizontalCoralGround -> bm.isDetected() ? MotorState.IndexingCoralVerticalToHorizontal :
                                                        tl.isDetected() ? MotorState.IndexingCoralRight :
                                                        tr.isDetected() || tm.isDetected() ? MotorState.IndexingCoralLeft :
                                                        MotorState.IntakeHorizontalCoralGround;
                    case IntakeAlgae -> MotorState.IntakeAndHoldAlgae;
                    default -> MotorState.Off;
                };
                case VerticalCoral -> switch (wantedState) {
                    case IndexCoralForward  -> bm.isDetected() ? MotorState.IndexingCoralForward  : MotorState.HoldingCoralVertical;
                    case IndexCoralBackward -> tm.isDetected() ? MotorState.IndexingCoralBackward : MotorState.HoldingCoralVertical;
                    case EjectCoralForwards  -> MotorState.EjectCoralForwards;
                    case EjectCoralBackwards -> MotorState.EjectCoralBackwards;
                    default -> MotorState.Off;
                };
                case HorizontalCoral -> switch (wantedState) {
                    case EjectCoralHorizontal -> MotorState.EjectCoralHorizontal;
                    default -> MotorState.HoldingCoralHorizontal;
                };
                case Algae -> switch (wantedState) {
                    case EjectAlgae -> MotorState.EjectAlgae;
                    default -> MotorState.IntakeAndHoldAlgae;
                };
            };

            if (gamePieceState == GamePieceState.None) {
                if (bm.isDetected() && tm.isDetected()) {
                    gamePieceState = GamePieceState.VerticalCoral;
                } else if (tl.isDetected() && tr.isDetected()) {
                    gamePieceState = GamePieceState.HorizontalCoral;
                }
            } else if ((gamePieceState == GamePieceState.VerticalCoral || gamePieceState == GamePieceState.HorizontalCoral) && 
                       !tl.isDetected() && !tm.isDetected() && !tr.isDetected() && !bm.isDetected()) {
                gamePieceState = GamePieceState.None;
            }

            if (gamePieceState == GamePieceState.Algae || motorState == MotorState.IntakeAndHoldAlgae) {
                double rollerVelocity = motorMVelocity.getValueAsDouble();
                gamePieceState = /*motorMCurrent.getValueAsDouble() > 20 &&*/ rollerVelocity < 0 && rollerVelocity > -20 ?
                    GamePieceState.Algae : GamePieceState.None;
            }

            readyToEject = 
                (gamePieceState == GamePieceState.VerticalCoral && motorState == MotorState.HoldingCoralVertical) ||
                (gamePieceState == GamePieceState.HorizontalCoral && motorState == MotorState.HoldingCoralHorizontal) ||
                (gamePieceState == GamePieceState.Algae);

            motorL.talon.setControl(voltageControl.withOutput(motorState.motorLVoltage));
            motorM.talon.setControl(voltageControl.withOutput(motorState.motorMVoltage));
            motorR.talon.setControl(voltageControl.withOutput(motorState.motorRVoltage));
        }

        public GamePieceState getGamePieceState() {
            return gamePieceState;
        }

        public void setWantedState(EffectorWantedState wantedState) {
            this.wantedState = wantedState;
        }

        public boolean readyToEject() {
            return readyToEject;
        }

        enum MotorState {
            Off(0, 0, 0),
            IntakeVerticalCoralGround(10, 10, 10),
            IntakeHorizontalCoralGround(0, 0, 10),

            IndexingCoralVerticalToHorizontal(6, 10, 10),
            IndexingCoralLeft(-5, 5, 10),
            IndexingCoralRight(5, -5, 10),

            IndexingCoralForward(-1, -1, 0),
            IndexingCoralBackward(1.5, 1.5, 0),

            HoldingCoralVertical(0, 0, 0),
            HoldingCoralHorizontal(0, 0, 1),

            IntakeAndHoldAlgae(0, 0, -12),
            EjectAlgae(0, 0, 12),

            EjectCoralForwards(6, 6, 6),
            EjectCoralBackwards(-6, -6, -6),
            EjectCoralHorizontal(0, 0, -10);

            final double motorLVoltage;
            final double motorRVoltage;
            final double motorMVoltage;

            MotorState(double motorLVoltage, double motorRVoltage, double motorMVoltage) {
                this.motorLVoltage = motorLVoltage;
                this.motorRVoltage = motorRVoltage;
                this.motorMVoltage = motorMVoltage;
            }
        }
    }

    private MotorIOTalonFX initPivotMotor() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        config.MotorOutput.NeutralMode = defaultBreakMode;
        config.CurrentLimits.SupplyCurrentLimit = 40;
        config.CurrentLimits.StatorCurrentLimit = 90;
        config.Voltage.PeakForwardVoltage = 12;
        config.Voltage.PeakReverseVoltage = -12;
        config.MotionMagic.MotionMagicCruiseVelocity = 3 * pivotGearRatio;
        config.MotionMagic.MotionMagicAcceleration = 2 * pivotGearRatio;
        config.MotionMagic.MotionMagicJerk = 3 * pivotGearRatio;
        config.Slot0.kP = 5;
        config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;

        MotorIOTalonFX motor1 = new MotorIOTalonFX(pivotMotor1Id, config, signals);
        MotorIOTalonFX motor2 = new MotorIOTalonFX(pivotMotor2Id, config, signals);
        MotorIOTalonFX motor3 = new MotorIOTalonFX(pivotMotor3Id, config, signals);

        Follower follower = new Follower(pivotMotor1Id, MotorAlignmentValue.Aligned);
        motor2.talon.setControl(follower);
        motor3.talon.setControl(follower);

        return motor1;
    }

    private MotorIOTalonFX initExtensionMotor() {
        double extensionMetersToMotorRotations = extensionGearRatio / extensionRotationsToMeters;

        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        config.MotorOutput.NeutralMode = defaultBreakMode;
        config.CurrentLimits.SupplyCurrentLimit = 40;
        config.CurrentLimits.StatorCurrentLimit = 90;
        config.Voltage.PeakForwardVoltage = 12;
        config.Voltage.PeakReverseVoltage = -12;
        config.MotionMagic.MotionMagicCruiseVelocity = 5 * extensionMetersToMotorRotations;
        config.MotionMagic.MotionMagicAcceleration = 8 * extensionMetersToMotorRotations;
        config.MotionMagic.MotionMagicJerk = 15 * extensionMetersToMotorRotations;
        config.Slot0.kP = 5;
        config.Slot0.GravityType = GravityTypeValue.Elevator_Static;

        MotorIOTalonFX motor1 = new MotorIOTalonFX(extensionMotor1Id, config, signals);
        MotorIOTalonFX motor2 = new MotorIOTalonFX(extensionMotor2Id, config, signals);
        MotorIOTalonFX motor3 = new MotorIOTalonFX(extensionMotor3Id, config, signals);

        Follower follower = new Follower(extensionMotor1Id, MotorAlignmentValue.Aligned);
        motor2.talon.setControl(follower);
        motor3.talon.setControl(follower);

        return motor1;
    }

    private MotorIOTalonFX initWristMotor() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        config.MotorOutput.NeutralMode = defaultBreakMode;
        config.CurrentLimits.SupplyCurrentLimit = 20;
        config.CurrentLimits.StatorCurrentLimit = 60;
        config.Voltage.PeakForwardVoltage = 12;
        config.Voltage.PeakReverseVoltage = -12;
        config.MotionMagic.MotionMagicCruiseVelocity = 3 * wristGearRatio;
        config.MotionMagic.MotionMagicAcceleration = 6 * wristGearRatio;
        config.MotionMagic.MotionMagicJerk = 20 * wristGearRatio;
        config.Slot0.kP = 5;
        config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;

        return new MotorIOTalonFX(wristMotorId, config, signals);
    }

    static class MotorIOTalonFX {
        final TalonFX talon;
        final StatusSignal<Angle> position;

        private final MotionMagicVoltage positionControl = new MotionMagicVoltage(0);

        MotorIOTalonFX(int deviceId, TalonFXConfiguration config, List<BaseStatusSignal> signals) {
            talon = new TalonFX(deviceId, TunerConstants.kCANBus);
            tryUntilOk(5, () -> talon.getConfigurator().apply(config));

            signals.add(position = talon.getPosition());
            talon.optimizeBusUtilization();
        }

        void runPosition(double rotations) {
            talon.setControl(positionControl.withPosition(rotations));
        }
    }

    static class ProximityIOCANrange {
        final CANrange canrange;
        final StatusSignal<Boolean> isDetected;

        ProximityIOCANrange(int deviceId, List<BaseStatusSignal> signals) {
            canrange = new CANrange(deviceId, TunerConstants.kCANBus);
            CANrangeConfiguration config = new CANrangeConfiguration();
            config.ProximityParams.ProximityHysteresis = 0.01;
            config.ProximityParams.ProximityThreshold = 0.07; // in meters
            config.ProximityParams.MinSignalStrengthForValidMeasurement = 5000;
            config.FovParams.FOVRangeX = 12;
            config.FovParams.FOVRangeY = 12;
            tryUntilOk(5, () -> canrange.getConfigurator().apply(config));

            isDetected = canrange.getIsDetected();

            signals.add(isDetected);
            canrange.optimizeBusUtilization();
        }

        boolean isDetected() {
            return isDetected.getValue();
        }
    }

    static void tryUntilOk(int maxAttempts, Supplier<StatusCode> command) {
        for (int i = 0; i < maxAttempts; i++) {
            var error = command.get();
            if (error.isOK()) break;
        }
    }
}
