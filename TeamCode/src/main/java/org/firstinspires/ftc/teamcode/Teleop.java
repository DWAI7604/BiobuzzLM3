package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.MechanismsEldest.Intake.DepollinatorElder;

@TeleOp(name="LM2 Teleop")
public class Teleop extends OpMode {
    Robot bot;
    @Override
    public void init(){
        bot = new Robot(hardwareMap, gamepad1, gamepad2, telemetry);
    }

    @Override
    public void start(){bot.autoStart();}

    @Override
    public void loop(){bot.autoLoop();}

    @Override
    public void stop(){
        bot.stop();
    }
}