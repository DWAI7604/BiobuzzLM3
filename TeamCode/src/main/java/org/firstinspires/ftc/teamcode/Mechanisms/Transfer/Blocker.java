package org.firstinspires.ftc.teamcode.Mechanisms.Transfer;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Utils.Hardware.HwServo;

public class Blocker {
    HwServo servo;
    public HwServo servo() {return servo;}

    //servo range
    final double MIN_RANGE = 0.65;
    final double MAX_RANGE = 0.73;

    public Blocker(Servo s) {
        servo = new HwServo(s);
        servo.setRange(MIN_RANGE, MAX_RANGE);

        //commands
        cmdLower = instant(this::lower);
        cmdRaise = instant(this::raise);
    }

    public void control(double t) {servo.setPosition(t);}
    public void lower() {servo.setPosition(0);}
    public void raise() {servo.setPosition(1);}

    //commands
    public Command cmdLower;
    public Command cmdRaise;
}
