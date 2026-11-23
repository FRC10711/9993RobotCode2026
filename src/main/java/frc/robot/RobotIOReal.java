package frc.robot;

import java.util.ArrayList;
import java.util.List;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.BaseStatusSignal;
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

    private final ArrayList<BaseStatusSignal> signals = new ArrayList<>();

    private final MotorIOTalonFX pivotMotor     = initPivotMotor();
    private final MotorIOTalonFX extensionMotor = initExtensionMotor();
    private final MotorIOTalonFX wristMotor     = initWristMotor();

    private final EffectorIOReal effector = new EffectorIOReal(signals);

    private boolean zeroed = false;

    @Override
    public void updateInputs(RobotIOInputs inputs) {
        StatusSignal.refreshAll(signals);

        double pivotRotations       = pivotMotor.position.getValueAsDouble() / pivotGearRatio;
        double extensionRotations   = extensionMotor.position.getValueAsDouble() / extensionGearRatio - pivotRotations * pivotToExtensionCouplingRatio;
        double wristRotations       = wristMotor.position.getValueAsDouble() / wristGearRatio;

        inputs.pivotPositionDegrees     = Units.rotationsToDegrees(pivotRotations);
        inputs.extensionPositionMeters  = extensionRotations * extensionRotationsToMeters;
        inputs.wristPositionDegrees     = Units.rotationsToDegrees(wristRotations);
        inputs.gamePieceState           = effector.getGamePieceState();
    }

    @Override
    public void runArmPositions(double pivotPositionDegrees, double extensionPositionMeters, double wristPositionDegrees) {
        if (!zeroed) return;

        double pivotRotations       = Units.degreesToRotations(pivotPositionDegrees);
        double extensionRotations   = extensionPositionMeters / extensionRotationsToMeters + pivotRotations * pivotToExtensionCouplingRatio;
        double wristRotations       = Units.degreesToRotations(wristPositionDegrees);

        pivotMotor.runPosition(pivotRotations * pivotGearRatio);
        extensionMotor.runPosition(extensionRotations * extensionGearRatio);
        wristMotor.runPosition(wristRotations * wristGearRatio);

        // pivotMotor.talon.setControl(positionControl.withPosition(pivotRotations * pivotGearRatio));
        // extensionMotor.talon.setControl(positionControl.withPosition());
        // wristMotor.talon.setControl(positionControl.withPosition());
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
                pivotMotor.talon.setPosition(0);
                extensionMotor.talon.setPosition(0);
                wristMotor.talon.setPosition(Units.degreesToRotations(wristZeroPositionDegrees) * wristGearRatio);
        })
        .andThen(new WaitCommand(0.2))
        .andThen(() -> zeroed = true);
    }

    static class EffectorIOReal extends SubsystemBase {
        final MotorIOTalonFX motorL, motorR, motorM;
        final ProximityIOCANrange tl, tm, tr, bm;

        private final VoltageOut voltageControl = new VoltageOut(0);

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

            tl = new ProximityIOCANrange(canrangeTLId, signals);
            tm = new ProximityIOCANrange(canrangeTMId, signals);
            tr = new ProximityIOCANrange(canrangeTRId, signals);
            bm = new ProximityIOCANrange(canrangeBMId, signals);
        }

        @Override
        public void periodic() {
            if (gamePieceState == GamePieceState.None) {
                if (bm.isDetected() && tm.isDetected()) {
                    gamePieceState = GamePieceState.VerticalCoral;
                } else if (tl.isDetected() && tr.isDetected()) {
                    gamePieceState = GamePieceState.HorizontalCoral;
                } else {
                    // TODO: handle algae
                }
            } else if (!tl.isDetected() && !tm.isDetected() && !tr.isDetected() && !bm.isDetected()) {
                gamePieceState = GamePieceState.None;
            }

            Logger.recordOutput("Effector/TL", tl.isDetected());
            Logger.recordOutput("Effector/TM", tm.isDetected());
            Logger.recordOutput("Effector/TR", tr.isDetected());
            Logger.recordOutput("Effector/BM", bm.isDetected());

            MotorState motorState = switch (gamePieceState) {
                case None -> switch (wantedState) {
                    case IntakeVerticalCoralGround -> MotorState.IntakeVerticalCoralGround;
                    case IntakeHorizontalCoralGround -> bm.isDetected() ? MotorState.IndexingCoralVerticalToHorizontal :
                                                        tl.isDetected() ? MotorState.IndexingCoralRight :
                                                        tr.isDetected() || tm.isDetected() ? MotorState.IndexingCoralLeft :
                                                        MotorState.IntakeHorizontalCoralGround;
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
                case Algae -> MotorState.Off; // TODO: algae
            };

            readyToEject = false;
            if (gamePieceState == GamePieceState.VerticalCoral && motorState == MotorState.HoldingCoralVertical) {
                readyToEject = true;
            }
            if (gamePieceState == GamePieceState.HorizontalCoral && motorState == MotorState.HoldingCoralHorizontal) {
                readyToEject = true;
            }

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
        config.Voltage.PeakReverseVoltage = 12;
        config.MotionMagic.MotionMagicCruiseVelocity = 3 * pivotGearRatio;
        config.MotionMagic.MotionMagicAcceleration = 1 * pivotGearRatio;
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
        config.Voltage.PeakReverseVoltage = 12;
        config.MotionMagic.MotionMagicCruiseVelocity = 8 * extensionMetersToMotorRotations;
        config.MotionMagic.MotionMagicAcceleration = 15 * extensionMetersToMotorRotations;
        config.MotionMagic.MotionMagicJerk = 25 * extensionMetersToMotorRotations;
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
        config.Voltage.PeakReverseVoltage = 12;
        config.MotionMagic.MotionMagicCruiseVelocity = 3 * wristGearRatio;
        config.MotionMagic.MotionMagicAcceleration = 5 * wristGearRatio;
        config.MotionMagic.MotionMagicJerk = 200 * wristGearRatio;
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
            talon.getConfigurator().apply(config);

            position = talon.getPosition();

            signals.add(position);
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
            config.ProximityParams.MinSignalStrengthForValidMeasurement = 6000;

            isDetected = canrange.getIsDetected();

            signals.add(isDetected);
            canrange.optimizeBusUtilization();
        }

        boolean isDetected() {
            return isDetected.getValue();
        }
    }
}
