package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name="Teleop")
public class Teleop extends OpMode {
    Robot bot;
    @Override
    public void init(){
        bot = new Robot(hardwareMap, gamepad1, gamepad2, telemetry);
    }

    @Override
    public void start(){bot.teleopStart();}

    @Override
    public void loop(){bot.teleopLoop();}

    @Override
    public void stop(){
        bot.stop();
    }
}