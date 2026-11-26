package frc.robot;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotContainer.EffectorWantedState;
import frc.robot.RobotContainer.GamePieceState;

public interface RobotIO {
    @AutoLog
    public class RobotIOInputs {
        public double pivotPositionDegrees      = 0;
        public double extensionPositionMeters   = 0;
        public double wristPositionDegrees      = 0;
        public GamePieceState gamePieceState    = GamePieceState.None;
    }

    public void updateInputs(RobotIOInputs inputs);
    public void runArmPositions(double pivotPositionDegrees, double extensionPositionMeters, double wristPositionDegrees);
    public void setEffectorWantedState(EffectorWantedState wantedState);
    public boolean effectorReadyToEject();
    public Command getZeroCommand(RobotContainer robot);

    public void pivotRunPosition(double pivotPositionDegrees);
    public void extensionRunPosition(double extensionPositionMeters);
    public void wristRunPosition(double wristPositionDegrees);

    public void pivotRunVoltage(double voltage);
    public void pivotStop();
}
