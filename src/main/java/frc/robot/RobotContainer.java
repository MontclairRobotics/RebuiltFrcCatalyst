// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;

import com.ctre.phoenix6.swerve.SimSwerveDrivetrain;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.lib.catalyst.sim.SimDashboard;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import frc.lib.catalyst.util.SimGamePieces;
import frc.robot.commands.WheelRadiusCharacterization;
import frc.robot.commands.WheelRadiusCharacterization.Direction;
import frc.robot.constants.Constants;
import frc.robot.constants.DriveConstants;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.ShooterCoordinator;
import frc.robot.subsystems.drivetrain.CommandSwerveDrivetrain;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.util.FieldConstants;
import frc.robot.util.PoseUtils;
import frc.robot.util.Telemetry;
import frc.robot.util.TunerConstants;
import frc.robot.util.sim.MapleSimSwerveDrivetrain;
import static frc.robot.constants.Constants.BUMPER_WIDTH;
import static frc.robot.constants.Constants.ROBOT_MASS;

public class RobotContainer {
	// Controllers
	public static CommandPS5Controller driverController = new CommandPS5Controller(0);
	public static CommandPS5Controller operatorController = new CommandPS5Controller(1);

	public static Trigger operatorWantsToFireTrigger = operatorController.R1();
	public static Trigger operatorWantsToTrackHubTrigger = operatorController.circle();
	public static Trigger operatorWantsToTrackFerryPointTrigger = operatorController.triangle();
	public static boolean shouldShootAuto = false;

	public static SwerveSubsystem drivetrain;
	public static Intake intake;
	public static Shooter shooter;

	public static ShooterCoordinator shooterCoordinator;

	private final SimGamePieces fuel = new SimGamePieces("Fuel");

	SwerveDriveSimulation simSwerve = new SwerveDriveSimulation(
		new DriveTrainSimulationConfig(
			ROBOT_MASS, 
			BUMPER_WIDTH, 
			BUMPER_WIDTH, 
			BUMPER_WIDTH, 
			BUMPER_WIDTH,
			null,
			null), 
		new Pose2d()
	);

	public static boolean VISION_DEBUG = true;
	public static boolean TURRET_DEBUG = false;
	public static boolean FLYWHEEL_DEBUG = false;
	public static boolean HOOD_DEBUG  = false;
	public static boolean INDEXER_DEBUG = false;
	public static boolean SERIALIZER_DEBUG = false;
	public static boolean ROLLERS_DEBUG = false;
	public static boolean PIVOT_DEBUG = false;
	public static boolean DRIVETRAIN_DEBUG = false;
	public static boolean SUPERSTRUCTURE_DEBUG = false;

	public static boolean isUsingMegaTag1 = false;
	public static boolean isUsingMegaTag2 = false;

	public static Trigger precisionTrigger = driverController.R2();
	public static Trigger robotRelativeTrigger = driverController.L1();
	public static Trigger xModeTrigger = driverController.R1();
	public static Trigger turboTrigger = driverController.L2();

	final SimDashboard dash = new SimDashboard(5805);

	public RobotContainer(){
		drivetrain = new SwerveSubsystem(
			TunerConstants.createDrivetrain(),
			DriveConstants.MAX_SPEED.in(MetersPerSecond),
			SwerveSubsystem.PathPlannerConfig.builder()
					.translationPID(DriveConstants.TRENCH_TRANSLATION_kP, DriveConstants.TRENCH_TRANSLATION_kI, DriveConstants.TRENCH_TRANSLATION_kD)
					.rotationPID(DriveConstants.ROTATION_kP, DriveConstants.ROTATION_kI, DriveConstants.ROTATION_kP)
					.build()
		);

		intake = new Intake();

		shooter = new Shooter();

		shooterCoordinator = new ShooterCoordinator(
			operatorWantsToFireTrigger,
			operatorWantsToTrackHubTrigger,
			operatorWantsToTrackFerryPointTrigger,
			() -> shouldShootAuto
		);

		if(!RobotBase.isReal()){
			dash
				.add(shooter.getFlywheel())
				.add(shooter.getIndexer())
				.add(shooter.getSerializer())
				.add(shooter.getTurret())
				.add(shooter.getHood())
				.button("Shoot command", () -> Shooter.shoot(() -> shooterCoordinator.getCurrentGoal()))
				.button("Spin flywheel", () -> shooter.getFlywheel().spinUp(5));

			dash
				.add(intake.getRollers())
        .button("Intake", () -> intake.intakeCommand())
				.add(intake.getPivot());

			dash.start();
		}

		configureBindings();
	}

	public void simulationPeriodic(){
		SimulatedArena.getInstance().simulationPeriodic();

	  drivetrain.setSimPose(simSwerve.getSimulatedDriveTrainPose());

		dash.update();

    // 3. Stream game pieces for AdvantageScope.
    fuel.clear();
    for (var piece : SimulatedArena.getInstance().getGamePiecesByType("Fuel")) {
        fuel.set(piece, piece.getPose3d());
    }
    fuel.publish();   // -> /Catalyst/Sim/Fu
	}

	private void configureBindings(){
		drivetrain.setSkewCorrectionEnabled(true);
		drivetrain.enableSlewRateLimiting(2.0, 5.0); // translation m/s per second, rotation rad/s per second
		drivetrain.setSnapToAngles(new double[]{0.0, 90.0, 180.0, 270.0}, 5.0);
		drivetrain.setDefaultCommand(drivetrain.advancedDrive(
				() -> -	driverController.getLeftY(),
				() -> -driverController.getLeftX(),
				() -> -driverController.getRightX(),
				0.05
		));
	}
}
