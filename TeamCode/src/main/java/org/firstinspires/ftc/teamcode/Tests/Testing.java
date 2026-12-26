package org.firstinspires.ftc.teamcode.Tests;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.Mechanisms.Intake.Depollinator;
import org.firstinspires.ftc.teamcode.Mechanisms.Intake.Intake;
import org.firstinspires.ftc.teamcode.Mechanisms.Light;
import org.firstinspires.ftc.teamcode.Mechanisms.Shooter.Flywheel.Flywheel;
import org.firstinspires.ftc.teamcode.Mechanisms.Shooter.Hood;
import org.firstinspires.ftc.teamcode.Mechanisms.Transfer.Blocker;
import org.firstinspires.ftc.teamcode.Mechanisms.Transfer.Transfer;
import org.firstinspires.ftc.teamcode.Mechanisms.Turret;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Testing {

    final boolean testDrivetrain   = false;
    final boolean testDepollinator = false;
    final boolean testIntake       = false;
    final boolean testTransfer     = false;
    final boolean testBlocker      = false;
    final boolean testTurret       = false;
    final boolean testHood         = false;
    final boolean testFlywheel     = false;
    final boolean testLight        = false;

    //miscellaneous
    HardwareMap hardwareMap;
    Gamepad gamepad1;
    Gamepad gamepad2;
    Telemetry telemetry;
    Follower follower;
    Drivetrain drivetrain;

    //mechanisms
    public Depollinator depollinator;
    public Intake intake;
    public Transfer transfer;
    public Blocker blocker;
    public Turret turret;
    public Hood hood;
    public Flywheel flywheel;
    public Light light;

    boolean bSide = false;

    public Testing(HardwareMap hamp, Gamepad gp1, Gamepad gp2, Telemetry tlm) {
        //miscellaneous
        hardwareMap = hamp;
        gamepad1 = gp1;
        gamepad2 = gp2;
        telemetry = tlm;
        follower = Constants.create(hamp);

        drivetrain = new Drivetrain(follower, gamepad1, telemetry);

        //mechanisms
        depollinator = new Depollinator(hardwareMap.get(Servo.class, "depollinator"));
        intake = new Intake(hardwareMap.get(DcMotorEx.class, "intake"));
        transfer = new Transfer(hardwareMap.get(DcMotorEx.class, "transfer"));
        blocker = new Blocker(hardwareMap.get(Servo.class, "blocker"));
        turret = new Turret(hardwareMap.get(Servo.class, "turret1"),
                hardwareMap.get(Servo.class, "turret2"));
        hood = new Hood(hardwareMap.get(Servo.class, "hood"));
        flywheel = new Flywheel(hardwareMap.get(DcMotorEx.class, "flywheel1"),
                hardwareMap.get(DcMotorEx.class, "flywheel2"));
        light = new Light(hardwareMap.get(Servo.class, "light"));

        //init stuff
        depollinator.setMin(0);
        depollinator.setMax(1);
        depollinator.control();
        depollinator.setTarget(0);

        intake.control();
        intake.setTarget(0);

        transfer.control();
        transfer.deenergise();

        blocker.lower();

        turret.controlPosition();
        turret.setTarget(0);

        hood.idle();

        flywheel.control();
        flywheel.setTarget(0.0001);

        light.off();
    }

    public void loop() {
        bSideControl();

        if (testDrivetrain)
            drivetrain.loop();

        if (testDepollinator) {
            depollinatorTest();
            depollinator.update();
        }

        if (testIntake) {
            intakeTest();
            intake.update();
        }

        if (testTransfer) {
            transfer.update();
        }

        if (testBlocker) {

        }

        if (testTurret) {
            turret.update();
        }

        if (testHood) {

        }

        if (testFlywheel) {
            flywheel.update();
        }

        if (testLight) {
            light.update();
        }

        follower.update();
        telemetry.update();
    }

    public void bSideControl() {
        if (gamepad1.startWasPressed())
            bSide = !bSide;

        telemetry.addLine("");
        telemetry.addData("B-Side", bSide);
        telemetry.addLine("");
    }

    public void depollinatorTest() {
        if (!bSide) {
            if (gamepad1.xWasPressed())
                depollinator.setTarget(0);
            else if (gamepad1.bWasPressed())
                depollinator.setTarget(1);
            else if (gamepad1.aWasPressed())
                depollinator.setTarget(0.5);

            else if (gamepad1.dpadRightWasPressed())
                depollinator.setTarget(depollinator.getTarget() + 0.01);
            else if (gamepad1.dpadLeftWasPressed())
                depollinator.setTarget(depollinator.getTarget() - 0.01);

            else if (gamepad1.dpadUpWasPressed())
                depollinator.setTarget(depollinator.getTarget() + 0.1);
            else if (gamepad1.dpadDownWasPressed())
                depollinator.setTarget(depollinator.getTarget() - 0.1);

            else if (gamepad1.right_trigger_pressed)
                depollinator.servo().setDirection(Servo.Direction.FORWARD);
            else if (gamepad1.left_trigger_pressed)
                depollinator.servo().setDirection(Servo.Direction.REVERSE);

            else if (gamepad1.rightStickButtonWasPressed())
                depollinator.setMax(depollinator.getTarget());
            else if (gamepad1.leftStickButtonWasPressed())
                depollinator.setMin(depollinator.getTarget());

        } else {
            if (gamepad1.aWasPressed())
                depollinator.toggle();
        }

        telemetry.addLine("");
        telemetry.addLine("          Depollinator");
        telemetry.addLine("");
        telemetry.addData("Position", depollinator.servo().getPosition());
        telemetry.addData("Direction", depollinator.servo().servo().getDirection());
    }

    public void intakeTest() {
        if (!bSide) {
            if (gamepad1.bWasPressed())
                intake.setTarget(2500);
            else if (gamepad1.xWasPressed())
                intake.setTarget(-2500);
            else if (gamepad1.aWasPressed())
                intake.setTarget(0);

            else if (gamepad1.dpadRightWasPressed())
                intake.setTarget(intake.getTarget() + 100);
            else if (gamepad1.dpadLeftWasPressed())
                intake.setTarget(intake.getTarget() - 100);
        } else {
            if (gamepad1.dpadUpWasPressed())
                intake.pidf().setP(intake.pidf().getP() + 0.1);
            else if (gamepad1.dpadUpWasPressed())
                intake.pidf().setP(intake.pidf().getP() - 0.1);

            else if (gamepad1.dpadRightWasPressed())
                intake.pidf().setF(intake.pidf().getF() + 0.1);
            else if (gamepad1.dpadLeftWasPressed())
                intake.pidf().setF(intake.pidf().getF() - 0.1);
        }

        telemetry.addLine("");
        telemetry.addLine("          Intake");
        telemetry.addLine("");
        telemetry.addData("Target Velocity", intake.getTarget());
        telemetry.addData("Filtered Velocity", intake.getFilteredVelocity());
        telemetry.addData("Measured Velocity", intake.motor().getVelocity());
        telemetry.addData("kP", intake.pidf().getP());
        telemetry.addData("kF", intake.pidf().getF());
    }
}
