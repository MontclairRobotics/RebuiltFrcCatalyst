package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.catalyst.mechanisms.RollerMechanism;
import frc.lib.catalyst.mechanisms.RotationalMechanism;
import frc.robot.constants.PivotConstants;
import frc.robot.constants.RollersConstants;

public class Intake /* extends SubsystemBase*/ { // TODO this might be intentional, but probably should uncomment this code.
                                                  // right now it's not "officially" a subsystem, which might cause problems.
                                                  // For example, the "periodic" method doesn't run!
                                                  // You also can't use it for command requirements, which make it easier
                                                  // to avoid multiple commands "colliding" / running at once on the same hardware
                                                  // see https://docs.wpilib.org/en/stable/docs/software/commandbased/subsystems.html#subsystems

    private static final RollerMechanism rollers = new RollerMechanism(RollerMechanism.Config.builder()
    .name("Rollers")
    .motor(RollersConstants.CAN_ID)
    .intakeSpeed(1) // need to set
    .ejectSpeed(1)
    .currentLimit(RollersConstants.SUPPLY_CURRENT_LIMIT)
    .statorCurrentLimit(RollersConstants.STATOR_CURRENT_LIMIT)
    .build());

    private static final RotationalMechanism pivot = new RotationalMechanism(RotationalMechanism.Config.builder()
    .name("Pivot")
    .motor(PivotConstants.CAN_ID)
    .gearRatio(PivotConstants.GEARING)
    .length(PivotConstants.ARM_LENGTH.in(Meters))
    .range(PivotConstants.MIN_ANGLE.in(Degrees), PivotConstants.MAX_ANGLE.in(Degrees))
    .pid(PivotConstants.kP, PivotConstants.kI, PivotConstants.kD)
    .currentLimit(PivotConstants.SUPPLY_CURRENT_LIMIT)
    .motionMagic(PivotConstants.MOTION_MAGIC_CRUISE_VELOCITY.in(RotationsPerSecond), PivotConstants.MOTION_MAGIC_ACCELERATION.in(RotationsPerSecondPerSecond), PivotConstants.MOTION_MAGIC_JERK)
    .position("MIN",PivotConstants.MIN_ANGLE.in(Degrees))
    .position("JIGGLE", PivotConstants.JIGGLE_ANGLE.in(Degrees))
    .position("STOW", PivotConstants.STOW_ANGLE.in(Degrees))
    .build()
    );

    public Command intakeCommand() {
        return Commands.parallel(
            pivot.goTo("MIN"),
            rollers.intake()
        );
    }

    public Command jostleCommand() {
        return Commands.parallel(
            rollers.intake(),
            Commands.repeatingSequence(
                pivot.goTo("JIGGLE"),
                pivot.goTo("MIN")
            )
        );
    }

    public RollerMechanism getRollers(){
        return rollers;
    }

    public RotationalMechanism getPivot(){
        return pivot;
    }

    public Command stopCommand() {

        return Commands.parallel(
            rollers.runAtSpeed(0),
            pivot.goTo("MIN")
        );
    }

    public Command stowCommand() {
        return Commands.parallel(
            pivot.goTo("STOW"),
            rollers.runAtSpeed(0)
        );
    }


}
