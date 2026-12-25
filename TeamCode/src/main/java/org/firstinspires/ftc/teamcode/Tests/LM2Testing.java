package org.firstinspires.ftc.teamcode.Tests;

import static org.firstinspires.ftc.teamcode.MechanismsEldest.Drivetrain.l;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.MechanismsEldest.LightElder;
import org.firstinspires.ftc.teamcode.MechanismsEldest.Shooter.BlockerElder;
import org.firstinspires.ftc.teamcode.MechanismsEldest.Shooter.FlywheelElder;
import org.firstinspires.ftc.teamcode.MechanismsEldest.Shooter.HoodElder;
import org.firstinspires.ftc.teamcode.MechanismsEldest.Shooter.ShooterElder;
import org.firstinspires.ftc.teamcode.MechanismsEldest.Transfer.TransferElder;
import org.firstinspires.ftc.teamcode.MechanismsEldest.Shooter.TurretElder;
import org.firstinspires.ftc.teamcode.MechanismsEldest.Intake.DepollinatorElder;
import org.firstinspires.ftc.teamcode.MechanismsEldest.Intake.IntakeElder;
import org.firstinspires.ftc.teamcode.Utils.Utils;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class LM2Testing {
    // Miscellaneous
    HardwareMap hardwareMap;
    Gamepad gamepad1;
    Gamepad gamepad2;
    Telemetry telemetry;

    BlockerElder blockerElder;
    TransferElder transferElder;
    IntakeElder intakeElder;
    TurretElder turretElder;
    FlywheelElder flywheelElder;
    HoodElder hoodElder;
    DepollinatorElder depollinatorElder;
    LightElder light;
    ShooterElder shooterElder;

    boolean TUNING_PIDF = false;

    public Follower follower;

    public LM2Testing(HardwareMap hwMap, Gamepad gp1, Gamepad gp2, Telemetry tlm) {
        hardwareMap = hwMap;
        gamepad1 = gp1;
        gamepad2 = gp2;
        telemetry = tlm;

        follower = Constants.create(hardwareMap);

        blockerElder = new BlockerElder(hardwareMap.get(Servo.class, "blocker"));
        transferElder = new TransferElder(hardwareMap);
        turretElder = new TurretElder(hardwareMap);
        intakeElder = new IntakeElder(hardwareMap.get(DcMotorEx.class, "taker"));
        flywheelElder = new FlywheelElder(hwMap);

        hoodElder = new HoodElder(hardwareMap.get(Servo.class, "hood"));
        depollinatorElder = new DepollinatorElder(hardwareMap.get(Servo.class, "depollinator"));
        light = new LightElder(hardwareMap.get(Servo.class, "light"));

        flywheelElder.setMode(FlywheelElder.Mode.CONTROL);
        blockerElder.lower();
        transferElder.setMode(TransferElder.Mode.IDLE);
        depollinatorElder.setMode(DepollinatorElder.Mode.CONTROL);
        depollinatorElder.servo().setPosition(0);
        hoodElder.setPosition(0.58);
        shooterElder = new ShooterElder(follower, hardwareMap, tlm);
        flywheelElder.setTargetVelocity(2010);

        intakeElder.nulltake();
    }

    // Drive
    double x;
    double y;
    double heading;
    public Pose odometryResetPose = new Pose(48-l,72,0);

    public void positionUpdate() {
        x = follower.pose().x();
        y = follower.pose().y();
        heading = follower.pose().heading();
        Utils.syncPose(x,y,heading);
    }
    public void odometryResetControl() {
        if (gamepad1.startWasPressed()) {
            follower.setPose(odometryResetPose);
            follower.hold(odometryResetPose);
        }
    }
    public void driveControl() {
        positionUpdate();
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                heading
        );
        ManualDrive.driveOrHold(follower, powers);
        follower.update();
    }
    public void driveTelemetry() {
        telemetry.addLine("--------------- Drive ---------------");
        telemetry.addLine("Drive Controls: ");
        telemetry.addLine("Field Centric Driving - Left Stick");
        telemetry.addLine("Robot Centric Turning - Right Stick");
        telemetry.addLine("Reset Odometry - Start");
        telemetry.addLine("(Odometry Reset Position is at (24,24) facing 90 degrees)");
        telemetry.addData("X ", x);
        telemetry.addData("Y ", y);
        telemetry.addData("Heading", Math.toDegrees(heading));
        telemetry.addData("Hive distance: ", Utils.getHiveDistance());
    }

    public void blocker() {
        if (gamepad1.dpadUpWasPressed()) {
            blockerElder.servo().increment(1);
        } else if (gamepad1.dpadDownWasPressed()) {
            blockerElder.servo().increment(-1);
        }
        if (gamepad1.xWasPressed()) { //down
            blockerElder.servo().setPosition(0);
        } else if (gamepad1.bWasPressed()) { //up
            blockerElder.servo().setPosition(1);
        } else if (gamepad1.yWasPressed()) {
            blockerElder.servo().setPosition(0.5);
        }

        telemetry.addLine("--------------- Blocker ---------------");
        telemetry.addData("Blocker Position: ", blockerElder.servo().getPosition());
    }

    public void turretPosition() {
        if (gamepad1.dpadRightWasPressed()) {
            turretElder.increment(-1);
        } else if (gamepad1.dpadLeftWasPressed()) {
            turretElder.increment(1);
        } else if (gamepad1.xWasPressed()) {
            turretElder.setPosition(0.001);
        } else if (gamepad1.bWasPressed()) {
            turretElder.setPosition(1);
        } else if (gamepad1.aWasPressed()) {
            turretElder.setPosition(0.5);
        }

        telemetry.addLine("--------------- Turret ---------------");
        telemetry.addData("Turret Position: ", turretElder.getServos()[0].getPosition());
        telemetry.addData("Turret Angle", turretElder.getPositionToAngle(turretElder.getPosition()));
    }

    //transfer
    public void transfer() {
        if (gamepad1.left_trigger_pressed && gamepad1.right_trigger_pressed) {
            shooterElder.setMode(ShooterElder.Mode.FLUSH);
        } else if (gamepad1.left_trigger_pressed) {
            transferElder.setMode(TransferElder.Mode.ACTIVE);
        } else if (gamepad1.right_trigger_pressed) {
            transferElder.setMode(TransferElder.Mode.IDLE);
        } else {
            transferElder.setMode(TransferElder.Mode.STOPPED);
        }

        if (gamepad1.dpadUpWasPressed()) transferElder.setIdlePower(transferElder.idlePower() + 0.02);
        else if (gamepad1.dpadDownWasPressed()) transferElder.setIdlePower(transferElder.idlePower() - 0.02);
        else if (gamepad1.dpadRightWasPressed()) transferElder.setActivePower(transferElder.activePower() + 0.02);
        else if (gamepad1.dpadLeftWasPressed()) transferElder.setActivePower(transferElder.activePower() - 0.02);

        flywheelElder.setMode(FlywheelElder.Mode.OUTTAKE);

        flywheelElder.update();
        transferElder.update();
        shooterElder.update();

        telemetry.addLine("--------------- Transfer ---------------");
        telemetry.addData("Transfer Velocity: ", transferElder.motor().getVelocity());
        telemetry.addData("Filtered Velocity", transferElder.motor().getFilteredVelocity());
        telemetry.addData("Transfer Power: ", transferElder.motor().getPower());
        telemetry.addData("Error: ", transferElder.motor().getError());
        telemetry.addData("Target Velocity: ", transferElder.motor().getTargetVelocity());
        telemetry.addData("Idle Power: ", transferElder.idlePower());
        telemetry.addData("Active Power: ", transferElder.activePower());
    }

    public void taker() {
        if (gamepad1.rightBumperWasPressed()) {
            intakeElder.intake();
        } else if (gamepad1.leftBumperWasPressed()) {
            intakeElder.outtake();
        } else if (gamepad1.yWasPressed()) {
            intakeElder.nulltake();
        } else if (gamepad1.xWasPressed()) {
            transferElder.setMode(TransferElder.Mode.FLUSH);
        } else if (gamepad1.bWasPressed()) {
            transferElder.setMode(TransferElder.Mode.IDLE);
        }
        intakeElder.update();
        transferElder.update();

        telemetry.addLine("--------------- Taker ---------------");
        telemetry.addData("Taker Velocity: ", intakeElder.getMotor().getVelocity());
        telemetry.addData("Taker Power:", intakeElder.getMotor().getPower());
        telemetry.addData("Mode", intakeElder.getMode());
        telemetry.addData("Start Power", intakeElder.getStartPower());
        telemetry.addData("Target Power", intakeElder.getTargetPower());
        telemetry.addData("Start Mode", intakeElder.getStartMode());
        telemetry.addData("Start Lerp Time", intakeElder.getStartLerpTime());
        telemetry.addData("End Lerp Time", intakeElder.getEndLerpTime());
        telemetry.addData("Start Target Power", intakeElder.getStartTargetPower());
    }

    //shooter

    public void shooterTest() {
        if (gamepad1.startWasPressed()) TUNING_PIDF = !TUNING_PIDF;

        if (!TUNING_PIDF) {
            if (gamepad1.dpadUpWasPressed()) flywheelElder.setTargetVelocity(flywheelElder.getTargetVelocity() + 10);
            else if (gamepad1.dpadDownWasPressed()) flywheelElder.setTargetVelocity(flywheelElder.getTargetVelocity() - 10);

            if (gamepad1.dpadRightWasPressed()) hoodElder.servo().increment(1);
            else if (gamepad1.dpadLeftWasPressed()) hoodElder.servo().increment(-1);
        } else {
            if (gamepad1.dpadUpWasPressed()) {
                transferElder.setActivePower(transferElder.activePower() + 0.05);
            } else if (gamepad1.dpadDownWasPressed()) {
                transferElder.setActivePower(transferElder.activePower() - 0.05);
            }
            /*if (gamepad1.dpadUpWasPressed()) {
                p += 0.1;
                flywheel.setPIDF(p,i,d,f);
            } else if (gamepad1.dpadDownWasPressed()) {
                p -= 0.1;
                flywheel.setPIDF(p,i,d,f);
            } else if (gamepad1.dpadRightWasPressed()) {
                f += 0.1;
                flywheel.setPIDF(p,i,d,f);
            } else if (gamepad1.dpadLeftWasPressed()) {
                f -= 0.1;
                flywheel.setPIDF(p,i,d,f);
            } else if (gamepad1.rightBumperWasPressed()) {
                i += 1;
                flywheel.setPIDF(p,i,d,f);
            } else if (gamepad1.leftBumperWasPressed()) {
                i -= 1;
                flywheel.setPIDF(p,i,d,f);
            } else if (gamepad1.rightTriggerWasPressed()) {
                d += 0.1;
                flywheel.setPIDF(p,i,d,f);
            } else if (gamepad1.leftTriggerWasPressed()) {
                d -= 0.1;
                flywheel.setPIDF(p,i,d,f);
            }*/
        }
        
        if (gamepad1.bWasPressed()) {
            blockerElder.toggle();
        }
        if (gamepad1.aWasPressed()) {
            transferElder.toggle();
        }

        else if (gamepad1.xWasPressed()) intakeElder.getMotor().setPower(1);
        else if (gamepad1.yWasPressed()) {
            intakeElder.getMotor().deenergise();}
        else if (gamepad1.backWasPressed()) {
            transferElder.setMode(TransferElder.Mode.FLUSH);
            intakeElder.getMotor().setPower(-1);
        }

        flywheelElder.update();
        transferElder.update();
        telemetry.addLine("--------------- Shooter ---------------");
        telemetry.addData("Hood Position: ", hoodElder.servo().getPosition());
        telemetry.addData("Target Flywheel Velocity: ", flywheelElder.getTargetVelocity());
        telemetry.addData("Filtered Flywheel Velocity: ", flywheelElder.getFilteredVelocity());
        telemetry.addData("kP:", 0);
        telemetry.addData("kI:", 3);
        telemetry.addData("kD:", 1);
        telemetry.addData("kF:", 0);
        telemetry.addData("Transfer Amperage: ", transferElder.motor().motor().getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Transfer Active Power", transferElder.activePower());
        telemetry.addData("Tuning Accessory Variable", TUNING_PIDF);
    }

    public void incrementShooter() {
        if (gamepad1.dpadUpWasPressed()) {
            //flywheel.getMotors()[0].set
        }
    }

    public void powerTransfer() {
        transferElder.motor().setPower(1);
    }
    public void depollinator() {

        if (gamepad1.dpadUpWasPressed()) {
            depollinatorElder.servo().increment(1);
        } else if (gamepad1.dpadDownWasPressed()) {
            depollinatorElder.servo().increment(-1);
        } else if (gamepad1.dpadLeftWasPressed()) {
            depollinatorElder.servo().increment(10);
        } else if (gamepad1.dpadRightWasPressed()) {
            depollinatorElder.servo().increment(-10);
        } else if (gamepad1.xWasPressed()) { //up
            depollinatorElder.servo().setPosition(0);
            //depollinator.setMode(Depollinator.Mode.LOWER);
        } else if (gamepad1.bWasPressed()) { //down
            depollinatorElder.servo().setPosition(1);
            //depollinator.setMode(Depollinator.Mode.RAISE);
        }
        depollinatorElder.update();

        telemetry.addLine("--------------- Depollinator ---------------");
        telemetry.addData("Depollinator Position: ", depollinatorElder.servo().getPosition());
    }

    public void leftStickTurret(){
        double rx = gamepad1.right_stick_x;
        double ry = gamepad1.right_stick_y;
        double angle = Math.toDegrees(Math.atan2(ry, rx));
        if (angle >= 180){
            angle = -360 + angle;
        }
        turretElder.setAngle(angle);

        telemetry.addLine("--------------- Turret ---------------");
        telemetry.addData("Turret Position: ", turretElder.getPosition());
        telemetry.addData("Turret Angle", turretElder.getPositionToAngle(turretElder.getPosition()));
        telemetry.addData("Joystick Angle", angle);
    }

    public void autoTurret(){

        telemetry.addData("Turret angle: ", Utils.getHiveAngle());
        telemetry.addData("Angle", turretElder.getAngle());
        turretElder.setAngle(Utils.getHiveAngle());
    }

    public void light() {
        if (light.mode() == LightElder.Mode.JOYSTICK) {
            double rx = gamepad1.right_stick_x;
            double ry = gamepad1.right_stick_y;

            double angle = Math.toDegrees(Math.atan2(ry, rx));
            double colour = Math.abs(angle) / 180;

            light.setColour(colour);
        }
        if (gamepad1.aWasPressed()) {light.setMode(LightElder.Mode.SHOOTER_RESPONSE);}
        else if (gamepad1.bWasPressed()) {light.setMode(LightElder.Mode.AUTO);}
        else if (gamepad1.yWasPressed()) {light.setMode(LightElder.Mode.FULL);}
        else if (gamepad1.xWasPressed()) {light.setMode(LightElder.Mode.ENDGAME);}
        else if (gamepad1.startWasPressed()) {light.setMode(LightElder.Mode.OFF);}

        light.update();

        telemetry.addLine("--------------- Light ---------------");
        telemetry.addData("Position: ", light.servo().getPosition());
        telemetry.addData("Scaled Position: ", light.getColour());
        telemetry.addData("Mode: ", light.mode());
    }
}
