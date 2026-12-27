package org.firstinspires.ftc.teamcode.Mechanisms;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Utils.Hardware.HwServo;

public class Light {
    HwServo light;
    public HwServo light() {return light;}

    Timer timer;

    public enum Mode {
        OFF,
        CONTROL,
        AUTO,
        REACTIVE,
        ENDGAME
    }
    Mode mode;

    //light range
    final double MIN_RANGE = 0.278;
    final double MAX_RANGE = 0.721;

    //miscellaneous times/colours
    final double LOOP_TIME = 7.5;
    final double UNREADY = 0.05;
    final double READY = 0.5;
    final double ENDGAME = 0.35;
    final double FLASH_TIME = 0.35;

    //target position for controlled mode
    double target;

    //readiness boolean to display
    boolean shooterReady;

    //commands
    public Command cmdOff;
    public Command cmdAuto;

    public Light(Servo l) {
        light = new HwServo(l);
        light.setRange(MIN_RANGE, MAX_RANGE);

        timer = new Timer();

        off();

        //commands
        cmdOff = instant(this::off);
        cmdAuto = instant(this::auto);
    }

    public void update() {
        switch (mode) {
            case OFF:
                light.setPosition(0);
                break;

            case CONTROL:
                light.setPosition(target);
                break;

            case AUTO:
                light.setPosition(timer.seconds() < LOOP_TIME / 2
                        ? (timer.seconds() * 2) / LOOP_TIME : (LOOP_TIME - timer.seconds()) / timer.seconds());
                if (timer.seconds() > LOOP_TIME) timer.reset();
                break;

            case REACTIVE:
                light.setPosition(shooterReady ? READY : UNREADY);
                break;

            case ENDGAME:
                if (timer.seconds() % FLASH_TIME * 2 < FLASH_TIME) light.setPosition(ENDGAME);
                else off();
                break;
        }
    }

    public void setReadiness(boolean r) {shooterReady = r;}
    public void setTarget(double t) {target = t;}
    private void setMode(Mode m) {mode = m;}

    public void off() {setMode(Mode.OFF);}
    public void control() {setMode(Mode.CONTROL);}
    public void auto() {setMode(Mode.AUTO);}
    public void reactive() {setMode(Mode.REACTIVE);}
    public void endgame() {setMode(Mode.ENDGAME);}

    public double getTarget() {return target;}
}
