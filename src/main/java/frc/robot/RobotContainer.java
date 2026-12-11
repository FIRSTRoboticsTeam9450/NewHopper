// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.util.log.LogLevel;
import frc.robot.util.log.Logging;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.FollowPathCommand;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.Constants.RobotConstants;
import frc.robot.commands.DriveBrakeCommand;
import frc.robot.commands.ResetIMU;
import frc.robot.commands.SmartWait;
import frc.robot.subsystems.swerve.TunerConstants;
import frc.robot.subsystems.swerve.CommandSwerveDrivetrain;
import frc.robot.subsystems.CoordinationSubsystem;
import frc.robot.subsystems.CoordinationSubsystem.AbsoluteStates;
import frc.robot.subsystems.hopper.HopperTransferSubsystem;
import frc.robot.subsystems.intake.IntakeSubsystem;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import frc.robot.subsystems.shooter.ShooterSubsystem.AngleState;
import frc.robot.subsystems.sidesweeper.SidesweeperSubsystem;
import frc.robot.subsystems.turret.TurretSubsystem;
import frc.robot.subsystems.vision.VisionSubsystem;
import frc.robot.subsystems.intake.IntakeSubsystem.DeployState;
import frc.robot.util.BezierCurve;

public class RobotContainer {
    public static final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    public static final VisionSubsystem visionSub = new VisionSubsystem();
    public static final HopperTransferSubsystem transferSub = new HopperTransferSubsystem();
    public static final IntakeSubsystem intakeSub = new IntakeSubsystem();
    public static final ShooterSubsystem shooterSub = new ShooterSubsystem();
    public static final SidesweeperSubsystem sidesweeperSub = new SidesweeperSubsystem();
    public static final TurretSubsystem turretSub = new TurretSubsystem();
    public static final CoordinationSubsystem coordSub = new CoordinationSubsystem();

    
    public static final CommandXboxController DRIVER = new CommandXboxController(RobotConstants.DRIVER_CONTROLLER_PORT);
    public static final CommandXboxController OPERATOR = new CommandXboxController(RobotConstants.OPERATOR_CONTROLLER_PORT);

    public static final boolean enableSysIdKeybinds = false; // Enable SysID keybinds, and disable conflicting keybinds!
        // Currently disables:
        //  Driver:
        //   Reset IMU
        //  Operator:
    
    /**
     * Woojin's Drive: 117.4, 0.054, 91.4, 0.76, 0.1, 0.01
     * Woojin's Rotate: 120.1, 0.145, 92.2, 0.362, 0.035, 0.03
     */
    // public static BezierCurve driveBezier = new BezierCurve("drive", 151.0, 0.137, 116, 0.646, 0.1, 0.01);
    // public static BezierCurve rotateBezier = new BezierCurve("rotate", 164.8, 0.093, 100, 0.84, 0.035, 0.03);
    
    // public BezierCurve driveBezier = new BezierCurve("drive", 151.7, 0.155, 116, 0.21, 0.1, 0.01);
    // public BezierCurve rotateBezier = new BezierCurve("rotate", 104, -0.022, 126.5, 0.536, 0.035, 0.03);

    public BezierCurve driveBezier = new BezierCurve("drive", 89.4, 0.117, 88.5, 0.896, 0.1, 0.01);
    public BezierCurve rotateBezier = new BezierCurve("rotate", 89.4, 0.117, 88.5, 0.896, 0.035, 0.03);

    // public static SlewRateLimiter driveXAccelLimiter = new SlewRateLimiter(5);
    // public static SlewRateLimiter driveYAccelLimiter = new SlewRateLimiter(5);
    // public static SlewRateLimiter rotationAccelLimiter = new SlewRateLimiter(8.0);
    

    private static final double DEFAULT_MAX_SPEED = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    private static final double DEFAULT_MAX_ANGULAR_RATE = RotationsPerSecond.of(4).in(RadiansPerSecond);

    public static boolean slewMode = false;

    public static double maxSpeed = DEFAULT_MAX_SPEED * 0.15;
    public static double maxAngularRate = DEFAULT_MAX_ANGULAR_RATE * 0.2812;
    
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(driveBezier.getDeadband())
            .withRotationalDeadband(rotateBezier.getDeadband())
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private final Telemetry logger = new Telemetry(maxSpeed);

    private final LoggedDashboardChooser<Command> autoChooser = new LoggedDashboardChooser<>("NewHopper/Auto Chooser");

    //public static final Logging testLog = new Logging("NewHopper/", LogLevel.NORMAL);

    public RobotContainer() {
        configureBindings();
        configureNamedCommands();
        configureAutos();


        /*testLog.addHandler(new Logging.Handler<Pose2d>() {
            @Override
            public void handle(String path, Pose2d o) {
                Logger.recordOutput(path,o);
            }
        });
        testLog.addLoggedObject(turretSub, visionSub, intakeSub, shooterSub, sidesweeperSub, transferSub);*/
    }

    private void configureBindings() {
        /* ========== SWERVE KEYBINDS ========== */
        // Drive
        drivetrain.setDefaultCommand(
            drivetrain.applyRequest(() -> {
                // double driveX = driveXAccelLimiter.calculate(-driveBezier.getOutput(DRIVER.getLeftY())  * maxSpeed * visionSub.getMaxSpeedMultiplier());
                // double driveY = driveYAccelLimiter.calculate(-driveBezier.getOutput(DRIVER.getLeftX())  * maxSpeed * visionSub.getMaxSpeedMultiplier());
                // double driveX = DRIVER.getLeftY();
                // double driveY = DRIVER.getLeftX();
                // double driveX = driveXAccelLimiter.calculate(-driveBezier.getOutput(DRIVER.getLeftY())  * maxSpeed * visionSub.getMaxSpeedMultiplier());
                // double driveY = driveYAccelLimiter.calculate(-driveBezier.getOutput(DRIVER.getLeftX())  * maxSpeed * visionSub.getMaxSpeedMultiplier());

                double driveX = -driveBezier.getOutput(DRIVER.getLeftY())  * maxSpeed * visionSub.getMaxSpeedMultiplier();
                double driveY = -driveBezier.getOutput(DRIVER.getLeftX())  * maxSpeed * visionSub.getMaxSpeedMultiplier();

                boolean xNegative = driveX < 0;
                boolean yNegative = driveY < 0;

                driveX = xNegative ? (Math.pow(driveX, 2) * -1.0) : Math.pow(driveX, 2);
                driveY = yNegative ? (Math.pow(driveY, 2) * -1.0) : Math.pow(driveY, 2);

                // double driveRotate = rotationAccelLimiter.calculate(-rotateBezier.getOutput(DRIVER.getRightX()) * maxAngularRate);
                
                double driveRotate = -rotateBezier.getOutput(DRIVER.getRightX()) * maxAngularRate;
                double joyX = -DRIVER.getLeftX();
                double joyY = DRIVER.getLeftY();
                double speed = driveBezier.getOutput(Math.hypot(joyX, joyY)) * maxSpeed * visionSub.getMaxSpeedMultiplier();
                double rotation = getRotation(joyY, joyX);
                double xUsed = speed * Math.cos(rotation);
                double yUsed = speed * Math.sin(rotation);
                
                // double rotate = -rotateBezier.getOutput(DRIVER.getRightX()) * maxAngularRate;
                // double rotate = -rotateBezier.getOutput(DRIVER.getRightX()) * maxAngularRate;
                double rotate = DRIVER.getRightX();
                boolean xRotatePositive = rotate > 0;
                rotate = xRotatePositive ? (Math.pow(rotate, 2) * -1.0) * maxAngularRate : Math.pow(rotate, 2) * maxAngularRate;

                // return drive.withVelocityX(slewMode ? driveX : yUsed) // Drive forward with negative Y (forward)
                //     .withVelocityY(slewMode ? driveY : xUsed) // Drive left with negative X (left)
                //     .withRotationalRate(slewMode ? driveRotate : rotate); // Drive counterclockwise with negative X (left)
                
                return drive.withVelocityX(slewMode ? driveX : -driveBezier.getOutput(DRIVER.getLeftY())  * maxSpeed * visionSub.getMaxSpeedMultiplier()) // Drive forward with negative Y (forward)
                    .withVelocityY(slewMode ? driveY : (-driveBezier.getOutput(DRIVER.getLeftX()) * maxSpeed * visionSub.getMaxSpeedMultiplier())) // Drive left with negative X (left)
                    .withRotationalRate(slewMode ? driveRotate : -rotateBezier.getOutput(DRIVER.getRightX()) * maxAngularRate); // Drive counterclockwise with negative X (left)
            }
            )
        );
        
        // Idle
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );
        
        // Log
        drivetrain.registerTelemetry(logger::telemeterize);
        

        // /* ========== DRIVER KEYBINDS ========== */
        // // Normal
        // DRIVER.rightTrigger().onTrue(coordSub.setFireCommand(true).alongWith(coordSub.setForceTrenchCommand(false)))
        //                     .onFalse(coordSub.setFireCommand(false).alongWith(coordSub.setForceTrenchCommand(true)));
        // // DRIVER.rightBumper().onTrue(coordSub.setForceTrenchCommand());
        // DRIVER.leftBumper().onTrue(coordSub.setFastAgitate(true))
        //                     .onFalse(coordSub.setFastAgitate(false));
        // DRIVER.leftTrigger().onTrue(coordSub.setIntakeCommand(true))
        //                     .onFalse(coordSub.setIntakeCommand(false));
        // DRIVER.rightBumper().onTrue(coordSub.setRejectingCommand(true))
        //                     .onFalse(coordSub.setRejectingCommand(false));
        // DRIVER.a().whileTrue(new DriveBrakeCommand(drivetrain));

        // // No SysID
        // if (!enableSysIdKeybinds) {
        // }
        
        

        // /* ========== OPERATOR KEYBINDS ========== */
        // // Normal
        // // OPERATOR.rightTrigger().onTrue(coordSub.setAgitate(true))
        // //                     .onFalse(coordSub.setAgitate(false));
        // OPERATOR.rightBumper().onTrue(coordSub.increaseManualAdjust());
        // OPERATOR.leftBumper().onTrue(coordSub.decreaseManualAdjust());
        // OPERATOR.leftStick().onTrue(new InstantCommand(() -> shooterSub.addManualVelocityShift(-5)));
        // OPERATOR.rightStick().onTrue(new InstantCommand(() -> shooterSub.addManualVelocityShift(5)));
        // OPERATOR.y().onTrue(coordSub.setManualTurret(true))
        //             .onFalse(coordSub.setManualTurret(false));
        // OPERATOR.a().onTrue(coordSub.resetManualAdjust());
        // OPERATOR.povUp().onTrue(new InstantCommand(() -> visionSub.setOverrideSpeed(true)))
        // .onFalse(new InstantCommand(() -> visionSub.setOverrideSpeed(false)));
        // OPERATOR.b().and(OPERATOR.x()).and(OPERATOR.y()).onTrue(coordSub.setStateCommand(AbsoluteStates.INIT, true));
        // OPERATOR.leftTrigger().onTrue(coordSub.setIntakeOut());
        // OPERATOR.povDown()
        //     .onTrue(visionSub.setOperatorOverrideVisionTrustCommand(true))
        //     .onFalse(visionSub.setOperatorOverrideVisionTrustCommand(false));
        
        // OPERATOR.rightTrigger().onTrue(coordSub.setAgitate(true))
        //                     .onFalse(coordSub.setAgitate(false));
        // OPERATOR.povUp()
        //     .onTrue(coordSub.setSlowTransfer(true))
        //     .onFalse(coordSub.setSlowTransfer(false));
        // OPERATOR.povRight()
        //     .onTrue(coordSub.setAutoAgitateOff(true))
        //     .onFalse(coordSub.setAutoAgitateOff(false));
        // // No SysID
        // if (!enableSysIdKeybinds) {
        // }
        

        /* ========== TESTING KEYBINDS ========== */
        // SysID
        if (enableSysIdKeybinds) {
            DRIVER.back().and(DRIVER.y()).whileTrue(shooterSub.sysIdDynamic(Direction.kForward));
            DRIVER.back().and(DRIVER.x()).whileTrue(shooterSub.sysIdDynamic(Direction.kReverse));
            DRIVER.start().and(DRIVER.y()).whileTrue(shooterSub.sysIdQuasistatic(Direction.kForward));
            DRIVER.start().and(DRIVER.x()).whileTrue(shooterSub.sysIdQuasistatic(Direction.kReverse));
        }
        else {
            
            DRIVER.y().onTrue(new ResetIMU(drivetrain));
        }

        /* DEBUGGING CONTROLS */
        // DRIVER.x().onTrue(new InstantCommand(() -> turretSub.setManualTurretSetpoint(100)));
        // DRIVER.b().onTrue(new InstantCommand(() -> turretSub.setManualTurretSetpoint(-100)));
        // DRIVER.povUp().onTrue(new InstantCommand(() -> shooterSub.setManualHoodSetpoint(7.5)));
        // DRIVER.povDown().onTrue(new InstantCommand(() -> shooterSub.setManualHoodSetpoint(0)));
        // DRIVER.rightBumper().onTrue(new InstantCommand(sidesweeperSub::setSlow).alongWith(
        //     new InstantCommand(transferSub::setSlowHopper)
        // ));

        /** EVERYTHING ON DRIVER */
        DRIVER.leftTrigger().onTrue(coordSub.setIntakeCommand());
        DRIVER.x().onTrue(new InstantCommand(() -> turretSub.increaseManualAdjust()));
        DRIVER.b().onTrue(new InstantCommand(() -> turretSub.decreaseManualAdjust()));
        DRIVER.a().onTrue(new InstantCommand(() -> turretSub.resetManualAdjust()));
        DRIVER.povLeft().onTrue(new InstantCommand(() -> shooterSub.addManualVelocityShift(-5)));
        DRIVER.povRight().onTrue(new InstantCommand(() -> shooterSub.addManualVelocityShift(5)));
        DRIVER.povUp().onTrue(new InstantCommand(shooterSub::addManualHoodShift));
        DRIVER.povDown().onTrue(new InstantCommand(shooterSub::subtractManualHoodShift));
        DRIVER.leftStick().onTrue(new InstantCommand(shooterSub::resetManualHoodShift));
        DRIVER.rightStick().onTrue(new InstantCommand(intakeSub::setDeployPosAt18));
        DRIVER.rightBumper().onTrue(coordSub.setFastAgitate());
        DRIVER.rightTrigger().onTrue(coordSub.setFireCommand(true))
                            .onFalse(coordSub.setFireCommand(false));
        DRIVER.leftBumper().onTrue(coordSub.setRejectingCommand(true))
                        .onFalse(coordSub.setRejectingCommand(false));

        // DRIVER.povLeft().onTrue(shooterSub.setAngleState(AngleState.STORING));
        // DRIVER.povRight().onTrue(shooterSub.setAngleState(AngleState.MANUAL));
        DRIVER.b().onTrue(new InstantCommand(() -> shooterSub.zeroEncoder()).ignoringDisable(true));
    }

    private static double getRotation(double joyY, double joyX) {
        double rotation = Math.atan(joyY / joyX);

        if(joyY < 0 && joyX < 0) rotation = Math.PI - rotation;
        else if(joyY > 0 && joyX < 0) rotation = Math.PI - rotation;
        else if(joyY < 0 && joyX > 0) rotation *= -1;
        else if(joyY > 0 && joyX > 0) rotation *= -1;
        else if(joyY > 0) rotation = -Math.PI/2;
        else if(joyY < 0) rotation = Math.PI/2;
        else if(joyX < 0) rotation = Math.PI;
        else if (joyX > 0) rotation = 0;
        else rotation = 0;
        return rotation;
    }


    public ChassisSpeeds getRobotFieldCentricVeloc() {
        return new ChassisSpeeds(
            -driveBezier.getOutput(DRIVER.getLeftY()) * maxSpeed * visionSub.getMaxSpeedMultiplier(),
            -driveBezier.getOutput(DRIVER.getLeftX()) * maxSpeed * visionSub.getMaxSpeedMultiplier(),
            -rotateBezier.getOutput(DRIVER.getRightX()) * maxAngularRate
        );
    }

    private void configureNamedCommands() { // Set up the named commands (Using NamedCommands.registerCommand())
        NamedCommands.registerCommand("ZeroIntake", new InstantCommand());
        // NamedCommands.registerCommand("IntakePush", CoordinationSubsystem.getInstance().setIntakePushing());
        NamedCommands.registerCommand("SetIntake", coordSub.setIntakeCommand());
        NamedCommands.registerCommand("SetIntakeTrue", coordSub.setIntakeCommand(true));
        NamedCommands.registerCommand("SetIntakeFalse", coordSub.setIntakeCommand(false));
        NamedCommands.registerCommand("SetFire", coordSub.setFireCommand());
        NamedCommands.registerCommand("SetFireTrue", coordSub.setFireCommand(true));
        NamedCommands.registerCommand("SetFireFalse", coordSub.setFireCommand(false));
        NamedCommands.registerCommand("SetAgitate", coordSub.setAgitate());
        NamedCommands.registerCommand("SetAgitateTrue", coordSub.setAgitate(true));
        NamedCommands.registerCommand("SetAgitateFalse", coordSub.setAgitate(false));
        NamedCommands.registerCommand("SmartWait", new SmartWait(2.5, 4));
        // NamedCommands.registerCommand("SetFastTransfer", CoordinationSubsystem.getInstance().setFastTransferCommand());
        // NamedCommands.registerCommand("SetHardTrenchOverrideTrue", CoordinationSubsystem.getInstance().setHardTrenchOverride(true));
        // NamedCommands.registerCommand("SetHardTrenchOverrideFalse", CoordinationSubsystem.getInstance().setHardTrenchOverride(false));

        NamedCommands.registerCommand("SetFerryTargetBottom", new InstantCommand(() -> visionSub.setFerryTarget("bottom")));
        NamedCommands.registerCommand("SetFerryTargetTop", new InstantCommand(() -> visionSub.setFerryTarget("top")));

        NamedCommands.registerCommand("LowerShooterPower", new InstantCommand(shooterSub::subtractManualVelocityShift));
        NamedCommands.registerCommand("IncreaseShooterPower", new InstantCommand(() -> shooterSub.addManualVelocityShift(.25)));
        
        NamedCommands.registerCommand("LeftTurretAngle", new InstantCommand(turretSub::increaseManualAdjust));
        NamedCommands.registerCommand("RightTurretAngle", new InstantCommand(turretSub::decreaseManualAdjust));

        NamedCommands.registerCommand("setIntakeVolts10", new InstantCommand(() -> intakeSub.setIntakeVolts(10)));
        NamedCommands.registerCommand("setIntakeVolts8", new InstantCommand(() -> intakeSub.setIntakeVolts(8)));

        // NamedCommands.registerCommand("ClimberDown", new InstantCommand());

        NamedCommands.registerCommand("ForceTrench", coordSub.setForceTrenchCommand());
        NamedCommands.registerCommand("ForceTrenchTrue", coordSub.setForceTrenchCommand(true));
        NamedCommands.registerCommand("ForceTrenchFalse", coordSub.setForceTrenchCommand(false));
        NamedCommands.registerCommand("SetVisionTrustTrue", visionSub.setOperatorOverrideVisionTrustCommand(true));
        NamedCommands.registerCommand("SetVisionTrustFalse", visionSub.setOperatorOverrideVisionTrustCommand(false));
        NamedCommands.registerCommand("UseCustomTarget", visionSub.setUseCustomTarget());
        NamedCommands.registerCommand("SetOverrideSpeedTrue", new InstantCommand(() -> visionSub.setOverrideSpeed(true)));
        NamedCommands.registerCommand("SetOverrideSpeedFalse", new InstantCommand(() -> visionSub.setOverrideSpeed(false)));
    }

    private void configureAutos() { // Set up the auto chooser (Using drivetrain.getAutoPath())
        // autoChooser.a("Test Auto", drivetrain.getAutoPath("4414 remake", false));
        autoChooser.addOption("4414 remake", drivetrain.getAutoPath("4414 remake", false));
        // autoChooser.addDefaultOption("DumpLeft", drivetrain.getAutoPath("Dump", false));
        autoChooser.addOption("DumpRight", drivetrain.getAutoPath("Dump", true));
        autoChooser.addOption("DumpLeft", drivetrain.getAutoPath("Dump", false));
        autoChooser.addOption("Test of 4414 remake", drivetrain.getAutoPath("Test of 4414 remake", false));
        autoChooser.addOption("Test", drivetrain.getAutoPath("Test", false));
        // autoChooser.addDefaultOption("DumpLeft", drivetrain.getAutoPath("Dump", false));
        autoChooser.addOption("Short Dump Left", drivetrain.getAutoPath("Short Dump", false));
        autoChooser.addOption("Short Dump Right", drivetrain.getAutoPath("Short Dump", true));
        autoChooser.addDefaultOption("SmartDumpLeft", drivetrain.getAutoPath("SmartDump", false));
        autoChooser.addOption("SmartDumpRight", drivetrain.getAutoPath("SmartDump", true));
    }

    public Command getAutonomousCommand() {
        return autoChooser.get();
    }
}
