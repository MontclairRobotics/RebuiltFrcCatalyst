// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Volts;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.ironmaple.simulation.drivesims.configs.SwerveModuleSimulationConfig;


import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.lib.catalyst.physics.PhysicsAnalysis;
import frc.lib.catalyst.physics.PhysicsCore;
import frc.lib.catalyst.physics.model.RobotModel;
import frc.lib.catalyst.sim.SimDashboard;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import frc.lib.catalyst.subsystems.vision.SimCameraSource;
import frc.lib.catalyst.subsystems.vision.VisionConfig;
import frc.lib.catalyst.util.SimGamePieces;
import frc.robot.constants.DriveConstants;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.ShooterCoordinator;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.util.TunerConstants;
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
	public static VisionConfig cfg;

	public static ShooterCoordinator shooterCoordinator;
	public static PhysicsCore physics;

	private final SimGamePieces fuel = new SimGamePieces("Fuel");

	SwerveDriveSimulation simSwerve = new SwerveDriveSimulation(
		DriveTrainSimulationConfig.Default()
			.withRobotMass(ROBOT_MASS)
			.withBumperSize(BUMPER_WIDTH, BUMPER_WIDTH)
			.withGyro(COTS.ofPigeon2())
			.withCustomModuleTranslations(
				new Translation2d[]{
					new Translation2d(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
					new Translation2d(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY),
					new Translation2d(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
					new Translation2d(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)
				}
			)
			.withSwerveModule(
				new SwerveModuleSimulationConfig(
					DCMotor.getKrakenX60Foc(1),
					DCMotor.getKrakenX60Foc(1),
					TunerConstants.FrontLeft.DriveMotorGearRatio,
					TunerConstants.FrontLeft.DriveMotorGearRatio,
					Volts.of(TunerConstants.FrontLeft.DriveFrictionVoltage),
					Volts.of(TunerConstants.FrontLeft.SteerFrictionVoltage),
					Meters.of(TunerConstants.FrontLeft.WheelRadius),
					KilogramSquareMeters.of(TunerConstants.FrontLeft.SteerInertia),
					1.2 //wheel COF
				)
			),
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

		cfg = VisionConfig.builder()
			.driveSubsystem(drivetrain)
			.addCamera(SimCameraSource.builder("SimFront")
					.truePose(() -> simSwerve.getSimulatedDriveTrainPose())
					.translationStdDevMeters(0.03)
					.latencySeconds(0.03)
					.build())
			.build();

		shooterCoordinator = new ShooterCoordinator(
			operatorWantsToFireTrigger,
			operatorWantsToTrackHubTrigger,
			operatorWantsToTrackFerryPointTrigger,
			() -> shouldShootAuto
		);

		physics = PhysicsCore.builder()
			.robotModel(RobotModel.builder()
				.massKg(ROBOT_MASS.in(Kilograms))
				.footprintMeters(BUMPER_WIDTH.in(Meters), BUMPER_WIDTH.in(Meters))
				.wheelRadiusInches(TunerConstants.getWheelRadius().in(Inches))
				.centerOfMassHeightMeters(0.25) //dummy variable, find later
				.build())
			.kinematics(drivetrain.getDrivetrain().getKinematics())
			.poseSource(() -> drivetrain.getPose())
			.chassisSpeedsSource(() -> drivetrain.getChassisSpeeds())
			.moduleStatesSource(() -> drivetrain.getModuleStates())
			//.accelerationSource(() -> new Translation2d(5, 5))
			//.yawRateSource(() -> Units.degreesToRadians(5))
			.releaseDelaySeconds(0) //dummy variable, find later
			.build();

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

		configureBindings();
	}

	public void simulationPeriodic(){
		SimulatedArena.getInstance().simulationPeriodic();

	  drivetrain.setSimPose(simSwerve.getSimulatedDriveTrainPose());

		dash.update();
		physics.update();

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
