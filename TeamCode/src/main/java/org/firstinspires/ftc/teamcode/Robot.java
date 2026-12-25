package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.MechanismsEldest.Drivetrain;
import org.firstinspires.ftc.teamcode.MechanismsEldest.LightElder;
import org.firstinspires.ftc.teamcode.MechanismsEldest.Shooter.ShooterElder;
import org.firstinspires.ftc.teamcode.MechanismsEldest.Intake.DepollinatorElder;
import org.firstinspires.ftc.teamcode.MechanismsEldest.Intake.IntakeElder;
import org.firstinspires.ftc.teamcode.Utils.OpModeStorage;
import org.firstinspires.ftc.teamcode.Utils.Utils;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Robot {
    //Miscellaneous
    private final HardwareMap hardwareMap;
    private Gamepad gamepad1;
    private Gamepad gamepad2;
    private Telemetry telemetry;

    public Follower follower;

    //Mechanisms
    public ShooterElder shooterElder;
    public IntakeElder intakeElder;
    public DepollinatorElder depollinatorElder;
    Drivetrain drivetrain;
    LightElder light;

    //Timer
    Timer runtime;

    boolean singlePlayer = false;

    public Robot(HardwareMap hardwareMap, Gamepad gamepad1, Gamepad gamepad2, Telemetry telemetry){
        //Passed Objects
        this.hardwareMap = hardwareMap;
        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;
        this.telemetry = telemetry;
        follower = Constants.create(hardwareMap);

        //Mechanisms
        shooterElder = new ShooterElder(follower,hardwareMap,telemetry);
        intakeElder = new IntakeElder(hardwareMap.get(DcMotorEx.class, "taker"));
        depollinatorElder = new DepollinatorElder(hardwareMap.get(Servo.class,"depollinator"));
        drivetrain = new Drivetrain(follower, gamepad1,telemetry);
        light = new LightElder(hardwareMap.get(Servo.class,"light"));
        //Timer
        runtime = new Timer();
    }

    public void start(){
        runtime.reset();

        depollinatorElder.setMode(DepollinatorElder.Mode.LOWER);
        depollinatorElder.update();

        intakeElder.setMode(IntakeElder.Mode.IN);
        intakeElder.update();

        shooterElder.setMode(ShooterElder.Mode.IDLE);
        shooterElder.update();

        loadPose();
        follower.update();

    }
    public void savePose(){OpModeStorage.autonomousEndPose = follower.pose();}
    public void loadPose(){follower.setPose(OpModeStorage.autonomousEndPose);}
    public void autoStart(){
        runtime.reset();

        depollinatorElder.setMode(DepollinatorElder.Mode.RAISE);
        depollinatorElder.update();

        intakeElder.setMode(IntakeElder.Mode.IN);
        intakeElder.update();

        shooterElder.setMode(ShooterElder.Mode.IDLE);
        shooterElder.update();
    }

    public void stop(){
        depollinatorElder.setMode(DepollinatorElder.Mode.RAISE);
        depollinatorElder.update();

        shooterElder.setMode(ShooterElder.Mode.IDLE);
        shooterElder.update();

        intakeElder.setMode(IntakeElder.Mode.NULL);
        intakeElder.update();

        follower.hold(follower.pose());
        savePose();
        follower.update();
    }


    public void loop(){
        drivetrain.loop();

        taker();
        intakeElder.update();

        depollinatorControl();
        depollinatorElder.update();

        shooterControl();
        shooterElder.update();

        lightControl();
        light.SHOOTER_READY = shooterElder.isReady;
        light.update();

        telemetry.addData("Calced Target: ", Utils.getFlywheelTarget());
        telemetry.addData("Distance to Hive (Meters)",Utils.getHiveDistance());
        telemetry.addData("Angle to hive: ", Utils.getHiveAngle());
        telemetry.update();
        follower.update();
    }

    public void autoLoop(){
        drivetrain.positionUpdate();

        intakeElder.update();

        depollinatorElder.update();

        shooterElder.update();

        light.update();

        telemetry.addData("Calced Target: ", Utils.getFlywheelTarget());
        telemetry.addData("Distance to Hive (Meters)",Utils.getHiveDistance());

        telemetry.update();
        follower.update();
    }

    private void taker() {
        if (gamepad2.startWasPressed()) {
            singlePlayer = !singlePlayer;
        }
        if (singlePlayer) {
            if (gamepad1.rightBumperWasPressed()) {
                intakeElder.intake();
            } else if (gamepad1.leftBumperWasPressed()) {
                intakeElder.outtake();
            } else if (gamepad1.xWasPressed()) {
                intakeElder.nulltake();
            }
        } else {
            if (gamepad2.right_trigger_pressed && gamepad2.left_trigger_pressed) {
                shooterElder.setMode(ShooterElder.Mode.FLUSH);
                intakeElder.outtake();
            } else if (gamepad2.right_trigger_pressed) {
                intakeElder.intake();
            } else if (gamepad2.left_trigger_pressed) {
                intakeElder.outtake();
            } else {
                intakeElder.nulltake();
            }
        }
    }

    private void depollinatorControl() {
        if (gamepad1.yWasPressed()) {
            depollinatorElder.toggle();
        }
    }

    private void shooterControl(){
        if (!(gamepad2.right_trigger_pressed && gamepad2.left_trigger_pressed)) {
            if (runtime.seconds() < 0.1) {
                shooterElder.setMode(ShooterElder.Mode.SHOOTING);
            } else if (gamepad1.right_trigger < 0.12) {
                if (gamepad1.left_trigger > 0.12) {
                    shooterElder.setMode(ShooterElder.Mode.ACTIVE);
                } else if (gamepad1.left_trigger < 0.12) {
                    shooterElder.setMode(ShooterElder.Mode.IDLE);
                }
            } else {
                shooterElder.setMode(ShooterElder.Mode.SHOOTING);
            }

        }
    }

    public void lightControl() {
        if (gamepad2.aWasPressed()) {
            light.setMode(LightElder.Mode.SHOOTER_RESPONSE);
        } else if (gamepad2.xWasPressed()) {
            light.setMode(LightElder.Mode.ENDGAME);
        } else if (gamepad2.bWasPressed()) {
            light.setMode(LightElder.Mode.OFF);
        }
    }

    public Command cmdStart;
    public Command cmdStop;
    public Command cmdRaiseDepollinator;
    public Command cmdLowerDepollinator;
    public Command cmdShoot;
    public Command cmdIntake;
    public Command cmdOuttake;
    public Command cmdNulltake;

    public void commands(){
        cmdStart = sequential(
                shooterElder.cmdIdle,
                intakeElder.cmdNulltake,
                depollinatorElder.cmdRaise
                );

        cmdStop = sequential(
                shooterElder.cmdStop,
                intakeElder.cmdStop,
                depollinatorElder.cmdRaise
        );

        cmdRaiseDepollinator = depollinatorElder.cmdRaise;

        cmdLowerDepollinator = depollinatorElder.cmdLower;

        cmdShoot = sequential(
                shooterElder.cmdActive,
                waitMs(1000),
                shooterElder.cmdShooting,
                waitMs(1000),
                shooterElder.cmdIdle
        );

        cmdIntake = intakeElder.cmdIntake;

        cmdOuttake = intakeElder.cmdOuttake;

        cmdNulltake = intakeElder.cmdNulltake;

    }
}
