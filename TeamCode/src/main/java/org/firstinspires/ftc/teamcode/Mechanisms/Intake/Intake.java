package org.firstinspires.ftc.teamcode.Mechanisms.Intake;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.utils.Utils.lerp;

import com.pedropathing.ivy.Command;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.teamcode.Utils.Hardware.HwMotor;



public class Intake {
    HwMotor motor;
    public HwMotor motor() {return motor;}

    Timer timer;
    Timer lerpTimer;

    PIDFController pidf;
    public PIDFController pidf() {return pidf;}

    public enum Mode {
        STOPPED,
        DEENERGISED,
        CONTROLLED,
        IN,
        OUT
    }
    Mode mode = Mode.STOPPED;
    Mode startMode;

    boolean LERPING = false;

    double start;
    double startTarget;
    double startLerp;
    double endLerp;
    double target;

    final double DEENERGISE = 0.0001;
    final double IN = 2500;
    final double OUT = -2500;
    final double OUT_TIME = 0.75;

    //commands
    public Command cmdStop;
    public Command cmdDeenergise;
    public Command cmdIn;
    public Command cmdOut;

    public Intake(DcMotorEx m) {
        motor = new HwMotor(m);
        motor.setEncoderMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setZeroPowerBehaviour(DcMotor.ZeroPowerBehavior.BRAKE);

        timer = new Timer();
        lerpTimer = new Timer();

        pidf = new PIDFController(1, 0.5, 0, 0);

        lerpTo(mode);

        //commands
        cmdStop = instant(this::stop);
        cmdDeenergise = instant(this::deenergise);
        cmdIn = instant(this::in);
        cmdOut = instant(this::out);
    }

    private double getModeVelocity(Mode m) { //finds the corresponding velocity to each mode
        //stupidest most dumb possible way to find the velocity
        //binary search based on the lengths of the name of the enum
        return m == Mode.IN ? IN
                : (m == Mode.OUT ? OUT
                   : (m == Mode.DEENERGISED ? DEENERGISE
                      : 0.0));
    }

    private void lerpTo(Mode m) { //finds vars to spend the right amount of time lerping, sets mode and resets timer to initiate the lerp
        startMode = mode;
        start = motor.getFilteredVelocity();
        startTarget = getModeVelocity(mode);

        setMode(m);

        target = getModeVelocity(m);
        startLerp = Math.abs(start - target) / 2.0;
        endLerp = Math.abs(target - startTarget) / 2.0;
        timer.reset();
    }

    public void update() { //called every loop, facilitates motion profile
        motor.updateFilter();
        //pidf.calculate(motor().getFilteredVelocity());

        switch (mode) {
            case STOPPED:
                motor.stop();

            case DEENERGISED:
                motor.deenergise();

            case CONTROLLED:
                motor.setVelocity(target);

            case IN:
                if (timer.seconds() < startLerp)
                    lerpVelocity(start, IN, startLerp);
                else {
                    motor.setVelocity(pidf.calculate());
                }

            case OUT:
                if (timer.seconds() < startLerp)
                    lerpVelocity(start, OUT, startLerp);
                else if (timer.seconds() >= startLerp + OUT_TIME)
                    lerpVelocity(OUT, startTarget, endLerp);
                if (timer.seconds() >= startLerp + OUT_TIME + endLerp)
                    setMode(startMode);
        }
    }

    private void lerpVelocity(double start, double end, double time) { //lerps the velocity of the motor to profile the motion
        if (!(Math.abs(motor.getFilteredVelocity() - end) < 100) && !LERPING) {
            lerpTimer.reset();
            LERPING = true;
        } else if (Math.abs(motor.getFilteredVelocity() - end) < 100)
            LERPING = false;

        if (LERPING)
            motor.setVelocity(lerp(start, end, lerpTimer.seconds() / time));
    }

    public void setTarget(double t) {target = t; pidf.setSetPoint(target);}
    public double getTarget() {return target;}

    private void setMode(Mode m) {mode = m;}

    public void stop() {setMode(Mode.STOPPED); target = getModeVelocity(mode); pidf.setSetPoint(0);}
    public void deenergise() {setMode(Mode.DEENERGISED); target = getModeVelocity(mode); pidf.setSetPoint(DEENERGISE);}
    public void control() {setMode(Mode.CONTROLLED);}
    public void in() {lerpTo(Mode.IN); target = getModeVelocity(mode); pidf.setSetPoint(IN);}
    public void out() {lerpTo(Mode.OUT); target = getModeVelocity(mode); pidf.setSetPoint(OUT);}

    public double getFilteredVelocity() {return motor.getFilteredVelocity();}
    public double getError() {return motor.getFilteredVelocity() - target;}
}
