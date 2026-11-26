package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotContainer.EffectorWantedState;
import frc.robot.RobotContainer.GamePieceState;

public class RobotIOSim extends SubsystemBase implements RobotIO {
    RobotIOInputs inputs = new RobotIOInputs();

    @Override
    public void updateInputs(RobotIOInputs inputs) {
        inputs.pivotPositionDegrees     = this.inputs.pivotPositionDegrees;
        inputs.extensionPositionMeters  = this.inputs.extensionPositionMeters;
        inputs.wristPositionDegrees     = this.inputs.wristPositionDegrees;
        inputs.gamePieceState           = this.inputs.gamePieceState;
    }

    @Override
    public void runArmPositions(double pivotPositionDegrees, double extensionPositionMeters, double wristPositionDegrees) {
        inputs.pivotPositionDegrees     = pivotPositionDegrees;
        inputs.extensionPositionMeters  = extensionPositionMeters;
        inputs.wristPositionDegrees     = wristPositionDegrees;
    }

    void scheduleEffectorCommand(double seconds, GamePieceState newState) {
        CommandScheduler.getInstance().schedule(
            Commands.waitSeconds(seconds).andThen(() -> inputs.gamePieceState = newState)
        );
    }

    @Override
    public void setEffectorWantedState(EffectorWantedState wantedState) {
        switch (inputs.gamePieceState) {
            case None -> {
                switch (wantedState) {
                    case IntakeVerticalCoralGround      -> scheduleEffectorCommand(1, GamePieceState.VerticalCoral);
                    case IntakeHorizontalCoralGround    -> scheduleEffectorCommand(1, GamePieceState.HorizontalCoral);
                    default -> {}
                };
            }
            case VerticalCoral -> {
                switch (wantedState) {
                    case EjectCoralForwards     -> scheduleEffectorCommand(0.5, GamePieceState.None);
                    case EjectCoralBackwards    -> scheduleEffectorCommand(0.5, GamePieceState.None);
                    default -> {}
                }
            }
            case HorizontalCoral -> {
                switch (wantedState) {
                    case EjectCoralHorizontal   -> scheduleEffectorCommand(0.5, GamePieceState.None);
                    default -> {}
                }
            }
            case Algae -> {
                throw new UnsupportedOperationException("GamePieceState.Algae Not Implemented");
            }
        };
    }

    @Override
    public boolean effectorReadyToEject() {
        return true;
    }

    @Override
    public Command getZeroCommand(RobotContainer robot) {
        return Commands.none();
    }

    @Override
    public void pivotRunPosition(double pivotPositionDegrees) {
    }

    @Override
    public void extensionRunPosition(double extensionPositionMeters) {
    }

    @Override
    public void wristRunPosition(double wristPositionDegrees) {
    }

    @Override
    public void pivotRunVoltage(double voltage) {
    }

    @Override
    public void pivotStop() {
    }
}
