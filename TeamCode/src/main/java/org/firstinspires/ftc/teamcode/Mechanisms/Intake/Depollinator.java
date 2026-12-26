package org.firstinspires.ftc.teamcode.Mechanisms.Intake;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Utils.Hardware.HwServo;

public class Depollinator {
    HwServo servo;
    public HwServo servo() {return servo;}
    Timer timer;

    public enum Mode {
        CONTROLLED,
        LOWERED,
        RAISED
    }
    Mode mode;

    //servo range
    final double MIN_RANGE = 0.04;
    final double MAX_RANGE = 0.49;
    double min = MIN_RANGE;
    double max = MAX_RANGE;

    //jiggle settings
    final double JIGGLE_PERIOD = 0.125;
    final double JIGGLE_MAGNITUDE = 0.04;

    //target position for controlled mode
    double target;

    //commands
    public Command cmdLower;
    public Command cmdRaise;

    public Depollinator(Servo s) {
        servo = new HwServo(s);
        servo.setRange(MIN_RANGE, MAX_RANGE);
        servo.setDirection(Servo.Direction.REVERSE);

        timer = new Timer();

        setMode(Mode.RAISED);

        //commands
        cmdLower = instant(this::lower);
        cmdRaise = instant(this::raise);
    }

    public void update() {
        switch (mode) {
            case CONTROLLED -> servo.setPosition(target);
            case LOWERED -> servo.setPosition(0.96 +
                    (timer.seconds() % JIGGLE_PERIOD > JIGGLE_PERIOD / 2
                    ? JIGGLE_MAGNITUDE : -JIGGLE_MAGNITUDE));
            case RAISED -> servo.setPosition(0);
        }
    }

    public void setTarget(double t) {target = t;}
    private void setMode(Mode m) {mode = m;}

    public void control() {setMode(Mode.CONTROLLED);}
    public void lower() {setMode(Mode.LOWERED);}
    public void raise() {setMode(Mode.RAISED);}

    public void toggle() {setMode(mode == Mode.LOWERED ? Mode.RAISED : Mode.LOWERED);}

    public double getTarget() {return target;}

    public void setMin(double m) {
        min = m;
        servo.setRange(min, max);
    }
    public void setMax(double m) {
        max = m;
        servo.setRange(min, max);
    }
}
