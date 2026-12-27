package org.firstinspires.ftc.teamcode.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name="Testing Teleop")
public class TestingTeleop extends OpMode {
    Testing bot;

    @Override
    public void init() {
        bot = new Testing(hardwareMap, gamepad1, gamepad2, telemetry);
    }

    @Override
    public void start() {}

    @Override
    public void loop() {
        bot.loop();
    }

    @Override
    public void stop() {}
}