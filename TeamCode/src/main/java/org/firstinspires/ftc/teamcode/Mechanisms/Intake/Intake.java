package org.firstinspires.ftc.teamcode.Mechanisms.Intake;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.utils.Utils.lerp;

import com.pedropathing.ivy.Command;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.Utils.Hardware.HwMotor;



public class Intake {
    HwMotor motor;
    public HwMotor motor() {return motor;}
    Timer timer;
    Timer lerpTimer;

    public enum Mode {
        STOPPED,
        DEENERGISED,
        IN,
        OUT
    }
    Mode mode;
    Mode startMode;

    boolean LERPING = false;

    double startPower;
    double startTarget;
    double startLerp;
    double endLerp;
    double target;

    final double DEENEGISE_POWER = -0.0001;
    final double IN_POWER = 1;
    final double OUT_POWER = -1;
    final double OUT_TIME = 0.75;

    public Intake(DcMotorEx m) {
        motor = new HwMotor(m);
        motor.setDirection(DcMotorSimple.Direction.REVERSE);

        timer = new Timer();

        //commands
        cmdStop = instant(stop);
        cmdDeenergise = instant(deenergise);
        cmdIn = instant(in);
        cmdOut = instant(out);
    }

    private double getModePower(Mode m) { //finds the corresponding power to each mode
        //stupidest most dumb possible way to find the power
        //binary search based on the lengths of the name of the enum
        return m.toString().length() < 4 ?
                (m.toString().length() < 3 ? IN_POWER : OUT_POWER)
                : (m.toString().length() > 7 ? DEENEGISE_POWER : 0);
    }

    private void lerpTo(Mode m) { //finds vars to spend the right amount of time lerping, sets mode and resets timer to initiate the lerp
        startMode = mode;
        startPower = motor.getPower();
        startTarget = getModePower(mode);

        setMode(m);

        target = getModePower(m);
        startLerp = Math.abs(startPower - target) / 2.0;
        endLerp = Math.abs(target - startTarget) / 2.0;
        timer.reset();
    }

    public void update() { //called every loop, facilitates motion profile
        switch (mode) {
            case STOPPED:
                motor.stop();

            case DEENERGISED:
                motor.deenergise();

            case IN:
                if (timer.seconds() < startLerp)
                    lerpPower(startPower, IN_POWER, startLerp);

            case OUT:
                if (timer.seconds() < startLerp)
                    lerpPower(startPower, OUT_POWER, startLerp);
                else if (timer.seconds() >= startLerp + OUT_TIME)
                    lerpPower(OUT_POWER, startTarget, endLerp);
                if (timer.seconds() >= startLerp + OUT_TIME + endLerp)
                    setMode(startMode);
        }
    }

    private void lerpPower(double start, double end, double time) { //lerps the power of the motor to profile the motion
        if (motor.getPower() != end && !LERPING) {
            lerpTimer.reset();
            LERPING = true;
        } else if (motor.getPower() == end)
            LERPING = false;

        if (LERPING)
            motor.setPower(lerp(start, end, lerpTimer.seconds() / time));
    }

    public void setMode(Mode m) {mode = m;}

    public void stop() {setMode(Mode.STOPPED);}
    public void deenergise() {setMode(Mode.DEENERGISED);}
    public void in() {lerpTo(Mode.IN);}
    public void out() {lerpTo(Mode.OUT);}

    //commands
    public Command cmdStop;
    public Command cmdDeenergise;
    public Command cmdIn;
    public Command cmdOut;

    private Runnable stop = () -> stop();
    private Runnable deenergise = () -> deenergise();
    private Runnable in = () -> in();
    private Runnable out = () -> out();
}
