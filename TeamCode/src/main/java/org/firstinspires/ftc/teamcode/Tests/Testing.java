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
import org.firstinspires.ftc.teamcode.Utils.Utils;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Testing {
    final boolean testDrivetrain     = false;
    final boolean testDepollinator   = false;
    final boolean testIntake         = false;
    final boolean testTransfer       = false;
    final boolean testBlocker        = false;
    final boolean testManualTurret   = false;
    final boolean testAutoTurret     = false;
    final boolean testHood           = false;
    final boolean testFlywheel       = false;
    final boolean testLight          = false;
    final boolean testShooterStatic  = false;
    final boolean testShooterDriving = true;
    final boolean tuneZone           = false;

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

    String transferState;

    public Testing(HardwareMap hamp, Gamepad gp1, Gamepad gp2, Telemetry tlm) {
        //miscellaneous
        hardwareMap = hamp;
        gamepad1 = gp1;
        gamepad2 = gp2;
        telemetry = tlm;
        follower = Constants.create(hamp);


        //mechanisms
        if (testDrivetrain)
            drivetrain = new Drivetrain(follower, gamepad1, telemetry);

        if (testDepollinator) {
            depollinator = new Depollinator(hardwareMap.get(Servo.class, "depollinator"));

            depollinator.control();
            depollinator.setMin(0);
            depollinator.setMax(1);
            depollinator.setTarget(0);
        }

        if (testIntake) {
            intake = new Intake(hardwareMap.get(DcMotorEx.class, "intake"));

            intake.control();
            intake.setTarget(0);
        }

        if (testTransfer) {
            transfer = new Transfer(hardwareMap.get(DcMotorEx.class, "transfer"));
            blocker = new Blocker(hardwareMap.get(Servo.class, "blocker"));

            blocker.lower();
            transfer.control();
            transfer.setTarget(0);
        }

        if (testBlocker) {
            blocker = new Blocker(hardwareMap.get(Servo.class, "blocker"));
            blocker.setMin(0.0);
            blocker.setMax(1.0);

            blocker.lower();
        }

        if (testAutoTurret || testManualTurret) {
            drivetrain = new Drivetrain(follower, gamepad1, telemetry);
            turret = new Turret(hardwareMap.get(Servo.class, "turret1"),
                    hardwareMap.get(Servo.class, "turret2"));
        }

        if (testHood) {
            hood = new Hood(hardwareMap.get(Servo.class, "hood"));
            hood.setMin(0.0);
            hood.setMax(1);
        }

        if (testFlywheel) {
            flywheel = new Flywheel(hardwareMap.get(DcMotorEx.class, "flywheel1"),
                    hardwareMap.get(DcMotorEx.class, "flywheel2"));

            flywheel.control();
            flywheel.setTarget(0);
            flywheel.controller().setPIDF(1,0,0,0);
        }

        if (testLight) {
            light = new Light(hardwareMap.get(Servo.class, "light"));
            flywheel = new Flywheel(hardwareMap.get(DcMotorEx.class, "flywheel1"),
                    hardwareMap.get(DcMotorEx.class, "flywheel2"));

            flywheel.control();
            flywheel.setTarget(0);

            light.off();
        }

        if (testShooterStatic) {
            blocker = new Blocker(hardwareMap.get(Servo.class, "blocker"));
            hood = new Hood(hardwareMap.get(Servo.class, "hood"));
            flywheel = new Flywheel(hardwareMap.get(DcMotorEx.class, "flywheel1"),
                    hardwareMap.get(DcMotorEx.class, "flywheel2"));

            blocker.lower();
            hood.idle();
            flywheel.control();
            flywheel.setTarget(0);
        }

        if (testShooterDriving || tuneZone) {
            drivetrain = new Drivetrain(follower, gamepad1, telemetry);
            follower.setPose(drivetrain.odometryResetPose);
            turret = new Turret(hardwareMap.get(Servo.class, "turret1"),
                    hardwareMap.get(Servo.class, "turret2"));
            intake = new Intake(hardwareMap.get(DcMotorEx.class, "intake"));
            transfer = new Transfer(hardwareMap.get(DcMotorEx.class, "transfer"));
            blocker = new Blocker(hardwareMap.get(Servo.class, "blocker"));
            hood = new Hood(hardwareMap.get(Servo.class, "hood"));
            flywheel = new Flywheel(hardwareMap.get(DcMotorEx.class, "flywheel1"),
                    hardwareMap.get(DcMotorEx.class, "flywheel2"));
            depollinator = new Depollinator(hardwareMap.get(Servo.class,"depollinator"));

            intake.deenergise();
            transfer.deenergise();
            blocker.lower();
            hood.idle();
            flywheel.control();
            flywheel.setTarget(0);
            depollinator.raise();

        }
    }

    public void loop() {
        bSideControl();


        if (testDrivetrain) {       //drivetrain
            drivetrain.loop();
            follower.update();
        }

        if (testDepollinator) {    //depollinator
            depollinatorTest();
            depollinator.update();
        }

        if (testIntake) {          //intake
            intakeTest();
            intake.update();
        }

        if (testTransfer) {        //transfer
            transferTest();
            transfer.update();
        }

        if (testBlocker) {         //blocker
            blockerTest();
        }

        if (testManualTurret) {    //manual turret
            turretManualTest();
            turret.update();
        }

        if (tuneZone){
            tuneZone();
        }

        if (testAutoTurret) {      //auto turret
            drivetrain.loop();
            turretAutoTest();
            turret.update();
        }

        if (testHood) {            //hood
            hoodTest();
        }

        if (testFlywheel) {        //flywheel
            flywheelTest();
            flywheel.update();
        }

        if (testLight) {           //light
            lightTest();
            light.update();
            flywheel.update();
        }

        if (testShooterStatic) {
            shooterStaticTest();
            flywheel.update();
        }

        if (testShooterDriving) {
            drivetrain.loop();
            shooterDrivingTest();
            intake.update();
            transfer.update();
            turret.update();
            flywheel.update();
        }

        follower.update();
        telemetry.update();
    }

    public void bSideControl() {
        if (gamepad1.startWasPressed())
            bSide = !bSide;

        telemetry.addData("B-Side", bSide);
    }

    //depollinator

    public void depollinatorTest() {
        if (!bSide) {
            //basic tuning
            if (gamepad1.xWasPressed())
                depollinator.setTarget(0);
            else if (gamepad1.bWasPressed())
                depollinator.setTarget(1);
            else if (gamepad1.aWasPressed())
                depollinator.setTarget(0.5);

            //position tuning
            else if (gamepad1.dpadRightWasPressed())
                depollinator.setTarget(depollinator.getTarget() + 0.01);
            else if (gamepad1.dpadLeftWasPressed())
                depollinator.setTarget(depollinator.getTarget() - 0.01);

            else if (gamepad1.dpadUpWasPressed())
                depollinator.setTarget(depollinator.getTarget() + 0.1);
            else if (gamepad1.dpadDownWasPressed())
                depollinator.setTarget(depollinator.getTarget() - 0.1);

            //fine tuning
            else if (gamepad1.right_trigger_pressed)
                depollinator.servo().setDirection(Servo.Direction.FORWARD);
            else if (gamepad1.left_trigger_pressed)
                depollinator.servo().setDirection(Servo.Direction.REVERSE);

            else if (gamepad1.rightStickButtonWasPressed())
                depollinator.setMax(depollinator.getTarget());
            else if (gamepad1.leftStickButtonWasPressed())
                depollinator.setMin(depollinator.getTarget());

        } else {
            //real test
            if (gamepad1.aWasPressed())
                depollinator.toggle();
        }

        telemetry.addLine("");
        telemetry.addLine("          Depollinator");
        telemetry.addLine("");

        telemetry.addLine("");

        telemetry.addData("Position", depollinator.servo().getPosition());
        telemetry.addData("Direction", depollinator.servo().servo().getDirection());
    }

    //intake

    public void intakeTest() {
        if (!bSide) {
            //basic tuning
            if (gamepad1.bWasPressed())
                intake.setTarget(2000);
            else if (gamepad1.xWasPressed())
                intake.setTarget(-2000);
            else if (gamepad1.aWasPressed())
                intake.setTarget(0);

            //velocity tuning
            else if (gamepad1.dpadRightWasPressed())
                intake.setTarget(intake.getTarget() + 100);
            else if (gamepad1.dpadLeftWasPressed())
                intake.setTarget(intake.getTarget() - 100);

            //pidf tuning
            if (gamepad1.leftBumperWasPressed())
                intake.pidf().setP(intake.pidf().getP() + 0.1);
            else if (gamepad1.leftTriggerWasPressed())
                intake.pidf().setP(intake.pidf().getP() - 0.1);

            else if (gamepad1.rightBumperWasPressed())
                intake.pidf().setF(intake.pidf().getF() +  0.05);
            else if (gamepad1.rightTriggerWasPressed())
                intake.pidf().setF(intake.pidf().getF() - 0.05);

        } else {
            //real test
            if (gamepad1.bWasPressed())
                intake.in();
            else if (gamepad1.xWasPressed())
                intake.out();
            else if (gamepad1.aWasPressed())
                intake.deenergise();
        }

        telemetry.addLine("");
        telemetry.addLine("          Intake");
        telemetry.addLine("");

        telemetry.addLine("Controls:");
        telemetry.addLine("b: full in");
        telemetry.addLine("x: full out");
        telemetry.addLine("a: off");
        telemetry.addLine("pad right/left: change velocity");
        telemetry.addLine("left bumper/trigger: tune kP");
        telemetry.addLine("right bumper/trigger: tune kF");
        telemetry.addLine("b-side b: in");
        telemetry.addLine("b-side x: out");
        telemetry.addLine("b-side a: off");
        telemetry.addLine("");

        telemetry.addLine("Data:");
        telemetry.addData("Target Velocity", intake.getTarget());
        telemetry.addData("Motor Target Velocity", intake.motor().getTarget());
        telemetry.addData("Filtered Velocity", intake.getFilteredVelocity());
        telemetry.addData("Measured Velocity", intake.motor().getVelocity());
        telemetry.addData("Error", intake.getError());
        telemetry.addData("kP", intake.pidf().getP());
        telemetry.addData("kF", intake.pidf().getF());
    }

    //transfer

    public void transferTest() {
        if (!bSide) {
            transferState = "Controlled";

            //basic tuning
            if (gamepad1.bWasPressed())
                transfer.setTarget(2000);
            else if (gamepad1.xWasPressed())
                transfer.setTarget(-2000);
            else if (gamepad1.aWasPressed())
                transfer.setTarget(0);

            //velocity tuning
            else if (gamepad1.dpadRightWasPressed())
                transfer.setTarget(transfer.getTarget() + 100);
            else if (gamepad1.dpadLeftWasPressed())
                transfer.setTarget(transfer.getTarget() - 100);

            //fine tuning
            else if (gamepad1.leftStickButtonWasPressed())
                transfer.setIdle(transfer.getTarget());
            else if (gamepad1.rightStickButtonWasPressed())
                transfer.setActive(transfer.getTarget());

            //pidf tuning
            else if (gamepad1.leftBumperWasPressed())
                transfer.pidf().setP(transfer.pidf().getP() + 0.1);
            else if (gamepad1.leftTriggerWasPressed())
                transfer.pidf().setP(transfer.pidf().getP() - 0.1);

            else if (gamepad1.rightBumperWasPressed())
                transfer.pidf().setF(transfer.pidf().getF() + 0.1);
            else if (gamepad1.rightTriggerWasPressed())
                transfer.pidf().setF(transfer.pidf().getF() - 0.1);
        } else {
            //real test
            if (gamepad1.bWasPressed()) {
                transfer.idle();
                transferState = "Idle";
            } else if (gamepad1.yWasPressed()) {
                transfer.active();
                transferState = "Active";
            } else if (gamepad1.xWasPressed()) {
                transfer.out();
                transferState = "Out";
            } else if (gamepad1.aWasPressed()) {
                transfer.deenergise();
                transferState = "Deenergised";
            }
        }

        telemetry.addLine("");
        telemetry.addLine("          Transfer");
        telemetry.addLine("");

        telemetry.addLine("Controls:");
        telemetry.addLine("b: full in");
        telemetry.addLine("x: full out");
        telemetry.addLine("a: off");
        telemetry.addLine("pad right/left: change velocity");
        telemetry.addLine("left bumper/trigger: tune kP");
        telemetry.addLine("right bumper/trigger: tune kF");
        telemetry.addLine("b-side b: idle");
        telemetry.addLine("b-side y: active");
        telemetry.addLine("b-side b: out");
        telemetry.addLine("b-side a: off");
        telemetry.addLine("");

        telemetry.addLine("Data:");
        telemetry.addData("Target Velocity", transfer.getTarget());
        telemetry.addData("Filtered Velocity", transfer.getFilteredVelocity());
        telemetry.addData("Measured Velocity", transfer.motor().getVelocity());
        telemetry.addData("Error", transfer.getError());
        telemetry.addData("State", transferState);
        telemetry.addData("Idle", transfer.getIdle());
        telemetry.addData("Active", transfer.getActive());
        telemetry.addData("kP", transfer.pidf().getP());
        telemetry.addData("kF", transfer.pidf().getF());
    }

    //blocker

    public void blockerTest() {
        //basic tuning
        if (gamepad1.xWasPressed())
            blocker.lower();
        else if (gamepad1.bWasPressed())
            blocker.raise();
        else if (gamepad1.aWasPressed())
            blocker.control(0.5);

        //position tuning
        else if (gamepad1.dpadRightWasPressed())
            blocker.increment(1);
        else if (gamepad1.dpadLeftWasPressed())
            blocker.increment(-1);

        else if (gamepad1.dpadUpWasPressed())
            blocker.increment(10);
        else if (gamepad1.dpadDownWasPressed())
            blocker.increment(-10);

        //fine tuning
        else if (gamepad1.right_trigger_pressed)
            blocker.servo().setDirection(Servo.Direction.FORWARD);
        else if (gamepad1.left_trigger_pressed)
            blocker.servo().setDirection(Servo.Direction.REVERSE);

        else if (gamepad1.leftStickButtonWasPressed())
            blocker.setMin(blocker.servo().getPosition());
        else if (gamepad1.rightStickButtonWasPressed())
            blocker.setMax(blocker.servo().getPosition());

        telemetry.addLine("");
        telemetry.addLine("          Blocker");
        telemetry.addLine("");
        telemetry.addData("Position", blocker.servo().getPosition());
        telemetry.addData("Direction", blocker.servo().servo().getDirection());
    }

    //turret manual

    public void turretManualTest() {
        if (!bSide) {
            turret.controlPosition();

            //basic tuning
            if (gamepad1.bWasPressed())
                turret.setTarget(1);
            else if (gamepad1.xWasPressed())
                turret.setTarget(0);
            else if (gamepad1.aWasPressed())
                turret.setTarget(0.5);

            //position tuning
            else if (gamepad1.dpadRightWasPressed())
                turret.increment(1);
            else if (gamepad1.dpadLeftWasPressed())
                turret.increment(-1);

            else if (gamepad1.dpadUpWasPressed())
                turret.increment(10);
            else if (gamepad1.dpadDownWasPressed())
                turret.increment(-10);
        }
        else {
            turret.controlAngle();

            if (gamepad1.bWasPressed())
                turret.setTarget(180);
            else if (gamepad1.xWasPressed())
                turret.setAngle(0);
            else if (gamepad1.aWasPressed())
                turret.setAngle(90);
            else if (gamepad1.yWasPressed())
                turret.setAngle(-90);
        }

        telemetry.addLine("");
        telemetry.addLine("          Turret");
        telemetry.addLine("");
        telemetry.addData("Position", turret.getPosition());
        telemetry.addData("Angle", turret.getAngle());
    }

    //turret auto

    public void turretAutoTest() {
        if (!bSide) {
            turret.controlAngle();

            double rx = gamepad1.right_stick_x;
            double ry = gamepad1.right_stick_y;
            double a = Math.toDegrees(Math.atan2(ry, rx));
            if (a >= 180){
                a = -360 + a;
            }
            turret.setTarget(a);
        } else {
            if (gamepad1.bWasPressed())
                turret.active();
            else if (gamepad1.aWasPressed())
                turret.idle();
        }

        telemetry.addLine("");
        telemetry.addLine("          Turret");
        telemetry.addLine("");
        telemetry.addData("Position", turret.getPosition());
        telemetry.addData("Angle", turret.getAngle());
    }

    //hood

    public void hoodTest() {
        //basic tuning
        if (gamepad1.xWasPressed())
            hood.setTarget(0);
        else if (gamepad1.bWasPressed())
            hood.setTarget(1);
        else if (gamepad1.aWasPressed())
            hood.setTarget(0.5);

        //position tuning
        else if (gamepad1.dpadRightWasPressed())
            hood.setTarget(hood.getTarget() + 0.01);
        else if (gamepad1.dpadLeftWasPressed())
            hood.setTarget(hood.getTarget() - 0.01);

        else if (gamepad1.dpadUpWasPressed())
            hood.setTarget(hood.getTarget() + 0.1);
        else if (gamepad1.dpadDownWasPressed())
            hood.setTarget(hood.getTarget() - 0.1);

        //fine tuning
        else if (gamepad1.right_trigger_pressed)
            hood.servo().setDirection(Servo.Direction.FORWARD);
        else if (gamepad1.left_trigger_pressed)
            hood.servo().setDirection(Servo.Direction.REVERSE);

        else if (gamepad1.leftStickButtonWasPressed())
            hood.setMin(hood.servo().getPosition());
        else if (gamepad1.rightStickButtonWasPressed())
            hood.setMax(hood.servo().getPosition());

        telemetry.addLine("");
        telemetry.addLine("          Hood");
        telemetry.addLine("");
        telemetry.addData("Position", hood.servo().getPosition());
        telemetry.addData("Direction", hood.servo().servo().getDirection());
    }

    //zone

    public void tuneZone() {
        flywheel.setTarget(Utils.getFlywheelTarget());
        flywheel.update();
        hood.setTarget(Utils.getHoodTarget());
        depollinator.update();
        Utils.updateAimpoint();
       if (gamepad1.dpadDownWasPressed()){
            Utils.currZone.incyAim(-0.25);
        }
        else if (gamepad1.dpadUpWasPressed()){
            Utils.currZone.incyAim(0.25);
        }
        else if (gamepad1.dpadLeftWasPressed()){
            Utils.currZone.incxAim(-0.25);
        }
        else if (gamepad1.dpadRightWasPressed()){
            Utils.currZone.incxAim(0.25);
        }
        telemetry.addData("x Aimpoint Offset: ", Utils.currZone.getxAim());
        telemetry.addData("y Aimpoint Offset: ", Utils.currZone.getyAim());

        if (gamepad1.aWasPressed()){
            Utils.currZone.setTps(Utils.getFlywheelTarget() - 10);
        }
        else if (gamepad1.yWasPressed()){
            Utils.currZone.setTps(Utils.getFlywheelTarget() + 10);
        }

        if (gamepad1.xWasPressed()){
            Utils.currZone.setAngle(Utils.getHoodTarget() + -0.01);
        }
        else if (gamepad1.bWasPressed()){
            Utils.currZone.setAngle(Utils.getHoodTarget() + +0.01);
        }

        if (gamepad1.right_trigger_pressed) { //shooting
            transfer.active();
            blocker.raise();
            flywheel.active();
        } else if (gamepad1.left_trigger_pressed) { //stopping
            flywheel.active();
        } else {
            transfer.idle();
            blocker.lower();
            intake.in();
        }
        intake.update();
        transfer.update();

        telemetry.addLine("");
        telemetry.addLine("          Flywheel");
        telemetry.addLine("");
        telemetry.addData("Target Velocity", flywheel.getTarget());
        telemetry.addData("Filtered Velocity", flywheel.controller().getFilteredVelocity());
        telemetry.addData("Measured Velocity (1)", flywheel.motors()[0].getVelocity());
        telemetry.addData("Measured Velocity (2)", flywheel.motors()[1].getVelocity());
        telemetry.addData("Error", flywheel.getError());
        telemetry.addData("PIDF Output", flywheel.getOutput());

        telemetry.addLine("");
        telemetry.addLine("          Hood");
        telemetry.addLine("");
        telemetry.addData("Position", hood.servo().getPosition());
        telemetry.addLine("");
        telemetry.addLine("          Zone");
        telemetry.addLine("");
        telemetry.addData("x Offset", Utils.currZone.getxAim());
        telemetry.addData("y Offset", Utils.currZone.getyAim());

    }

    //flywheel

    public void flywheelTest() {
        if (!bSide) {
            //basic tuning
            if (gamepad1.bWasPressed())
                flywheel.setTarget(2000);
            else if (gamepad1.xWasPressed())
                flywheel.setTarget(1500);
            else if (gamepad1.aWasPressed())
                flywheel.setTarget(0);

            //velocity tuning
            else if (gamepad1.dpadRightWasPressed())
                flywheel.setTarget(flywheel.getTarget() + 10);
            else if (gamepad1.dpadLeftWasPressed())
                flywheel.setTarget(flywheel.getTarget() - 10);

            else if (gamepad1.dpadUpWasPressed())
                flywheel.setTarget(flywheel.getTarget() + 100);
            else if (gamepad1.dpadDownWasPressed())
                flywheel.setTarget(flywheel.getTarget() - 100);
        }
        else {
            //kP
            if (gamepad1.dpadUpWasPressed())
                flywheel.controller().setP(flywheel.controller().getP() + 0.1);
            else if (gamepad1.dpadDownWasPressed())
                flywheel.controller().setP(flywheel.controller().getP() - 0.1);

            //kI
            if (gamepad1.leftBumperWasPressed())
                flywheel.controller().setI(flywheel.controller().getI() + 0.1);
            else if (gamepad1.leftTriggerWasPressed())
                flywheel.controller().setI(flywheel.controller().getI() - 0.1);

            //kD
            if (gamepad1.rightBumperWasPressed())
                flywheel.controller().setD(flywheel.controller().getD() + 0.1);
            else if (gamepad1.rightTriggerWasPressed())
                flywheel.controller().setD(flywheel.controller().getD() - 0.1);

            //kF
            else if (gamepad1.dpadRightWasPressed())
                flywheel.controller().setF(flywheel.controller().getF() + 0.1);
            else if (gamepad1.dpadLeftWasPressed())
                flywheel.controller().setF(flywheel.controller().getF() - 0.1);
        }

        telemetry.addLine("");
        telemetry.addLine("          Flywheel");
        telemetry.addLine("");
        telemetry.addData("Target Velocity", flywheel.getTarget());
        telemetry.addData("Filtered Velocity", flywheel.controller().getFilteredVelocity());
        telemetry.addData("Measured Velocity (1)", flywheel.motors()[0].getVelocity());
        telemetry.addData("Measured Velocity (2)", flywheel.motors()[1].getVelocity());
        telemetry.addData("Error", flywheel.getError());
        telemetry.addData("PIDF Output", flywheel.getOutput());
        telemetry.addData("kP", flywheel.controller().getP());
        telemetry.addData("kI", flywheel.controller().getI());
        telemetry.addData("kD", flywheel.controller().getD());
        telemetry.addData("kF", flywheel.controller().getF());
    }

    //light

    public void lightTest() {
        if (!bSide) {
            if (gamepad1.bWasPressed())
                light.reactive();
            else if (gamepad1.xWasPressed())
                light.endgame();
            else if (gamepad1.aWasPressed())
                light.off();
            else if (gamepad1.yWasPressed())
                light.auto();

            else if (gamepad1.dpadLeftWasPressed())
                flywheel.setTarget(0);
            else if (gamepad1.dpadRightWasPressed())
                flywheel.setTarget(1000);

            else if (gamepad1.dpadUpWasPressed())
                hood.setTarget(1);
            else if (gamepad1.dpadDownWasPressed())
                hood.setTarget(0);

            light.setReadiness(flywheel.isReady());
        } else {
            double rx = gamepad1.right_stick_x;
            double ry = gamepad1.right_stick_y;

            double angle = Math.toDegrees(Math.atan2(ry, rx));
            double colour = Math.abs(angle) / 180;

            light.setTarget(colour);
        }

        telemetry.addLine("");
        telemetry.addLine("          Light");
        telemetry.addLine("");
        telemetry.addData("Position (colour)", light.getTarget());
    }

    //shooter static

    public void shooterStaticTest() {
        if (gamepad1.right_trigger_pressed) { //shooting
            blocker.raise();
        } else if (gamepad1.left_trigger_pressed) { //stopping
            flywheel.deenergise();
        } else {
            blocker.lower();
        }

        //flywheel
        if (gamepad1.dpadUpWasPressed())
            flywheel.setTarget(flywheel.getTarget() + 10);
        else if (gamepad1.dpadDownWasPressed())
            flywheel.setTarget(flywheel.getTarget() - 10);
        else if (gamepad1.aWasPressed()) {
            flywheel.setTarget(2000);
        }

            //hood
        else if (gamepad1.dpadRightWasPressed())
            hood.setTarget(hood.getTarget() + 0.01);
        else if (gamepad1.dpadLeftWasPressed())
            hood.setTarget(hood.getTarget() - 0.01);
        else if (gamepad1.bWasPressed())
            hood.setTarget(0.5);

        telemetry.addLine("");
        telemetry.addLine("          Shooter");
        telemetry.addLine("");
        telemetry.addData("Ready", flywheel.isReady());
        telemetry.addData("Target Velocity", flywheel.getTarget());
        telemetry.addData("Filtered Flywheel Velocity", flywheel.controller().getFilteredVelocity());
        telemetry.addData("Hood Position", hood.servo().getPosition());
    }

    //shooter driving

    public void shooterDrivingTest() {
        if (gamepad1.right_trigger_pressed) { //shooting
            intake.in();
            transfer.active();
            blocker.raise();
        } else if (gamepad1.left_trigger_pressed) { //stopping
            intake.deenergise();
            transfer.deenergise();
            flywheel.deenergise();
        } else {
            transfer.idle();
            blocker.lower();
        }

        //flywheel
        if (gamepad1.dpadUpWasPressed())
            flywheel.setTarget(flywheel.getTarget() + 10);
        else if (gamepad1.dpadDownWasPressed())
            flywheel.setTarget(flywheel.getTarget() - 10);
        else if (gamepad1.aWasPressed())
            flywheel.setTarget(2000.0);

        //hood
        else if (gamepad1.dpadRightWasPressed())
            hood.setTarget(hood.getTarget() + 0.01);
        else if (gamepad1.dpadLeftWasPressed())
            hood.setTarget(hood.getTarget() - 0.01);
        else if (gamepad1.xWasPressed())
            hood.setTarget(0.5);

        //transfer
        else if (gamepad1.rightBumperWasPressed())
            transfer.setActive(transfer.getActive() + 0.05);
        else if (gamepad1.leftBumperWasPressed())
            transfer.setActive(transfer.getActive() - 0.05);

        //intake
        else if (gamepad1.bWasPressed())
            intake.in();
        else if (gamepad1.aWasPressed())
            intake.deenergise();

        //turret
        turret.active();

        telemetry.addLine("");
        telemetry.addLine("          Shooter");
        telemetry.addLine("");
        telemetry.addData("Ready", flywheel.isReady());
        telemetry.addData("Target Velocity", flywheel.getTarget());
        telemetry.addData("Hood Position", hood.servo().getPosition());
        telemetry.addData("Distance", Utils.getHiveDistance());
        telemetry.addData("X Position", Utils.x);
        telemetry.addData("Y Position", Utils.y);
    }
}
