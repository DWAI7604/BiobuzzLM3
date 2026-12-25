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
        depollinator.control();
        depollinator.setTarget(0);
        intake.deenergise();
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
        drivetrain.loop();

        depollinator.update();
        intake.update();
        transfer.update();
        turret.update();
        flywheel.update();
        light.update();

        follower.update();
        telemetry.update();
    }

}
