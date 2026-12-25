package org.firstinspires.ftc.teamcode.MechanismsEldest.Shooter;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;

import com.pedropathing.follower.Follower;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.MechanismsEldest.Transfer.TransferElder;
import org.firstinspires.ftc.teamcode.Utils.Utils;

public class ShooterElder {
    public enum Mode {
        STOPPED,
        IDLE,
        ACTIVE,
        SHOOTING,
        FLUSH
    }

    Follower follower;
    Telemetry telemetry;

    TransferElder transferElder;
    HoodElder hoodElder;
    FlywheelElder flywheelElder;
    TurretElder turretElder;
    BlockerElder blockerElder;
    VoltageSensor voltageSensor;

    Mode mode = Mode.STOPPED;
    public boolean isReady = false;

    public ShooterElder(Follower fwr, HardwareMap hardwareMap, Telemetry tlm) {
        follower = fwr;
        telemetry = tlm;

        transferElder = new TransferElder(hardwareMap);
        hoodElder = new HoodElder(hardwareMap.get(Servo.class, "hood"));
        flywheelElder = new FlywheelElder(hardwareMap);
        turretElder = new TurretElder(hardwareMap);
        blockerElder = new BlockerElder(hardwareMap.get(Servo.class, "blocker"));
        voltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        commands();
    }

    public void update() {
        isReady = (flywheelElder.isReady() && hoodElder.isReady());
        switch (mode) {
            case STOPPED:
                flywheelElder.setMode(FlywheelElder.Mode.STOPPED);
                transferElder.setMode(TransferElder.Mode.STOPPED);
                break;

            case IDLE:
                flywheelElder.setMode(FlywheelElder.Mode.IDLE);
                transferElder.setMode(TransferElder.Mode.IDLE);
                turretElder.setAngle(0);
                hoodElder.idle();
                isReady = false;
                blockerElder.lower();
                break;

            case ACTIVE:
                Utils.updateAimpoint();
                flywheelElder.setMode(FlywheelElder.Mode.TRACKING);
                hoodElder.setTargetPosition(Utils.getHoodTarget());
                hoodElder.setPosition(Utils.getHoodTarget());
                turretElder.setAngle(Utils.getHiveAngle());
                transferElder.setMode(TransferElder.Mode.INTERMEDIARY);
                blockerElder.lower();
                break;

            case SHOOTING:
                Utils.updateAimpoint();
                flywheelElder.setMode(FlywheelElder.Mode.TRACKING);
                hoodElder.setTargetPosition(Utils.getHoodTarget());
                hoodElder.setPosition(Utils.getHoodTarget());
                turretElder.setAngle(Utils.getHiveAngle());
                transferElder.setMode(TransferElder.Mode.ACTIVE);
                blockerElder.raise();
                break;

            case FLUSH:
                flywheelElder.setMode(FlywheelElder.Mode.IDLE);
                transferElder.setMode(TransferElder.Mode.FLUSH);
                blockerElder.raise();
                break;
        }
        flywheelElder.update();
        transferElder.update();
    }
    public void setMode(Mode m) {mode = m;}
    public BlockerElder blocker() {return blockerElder;}
    public TransferElder transfer() {return transferElder;}

    public ShooterElder.Mode getMode() {return mode;}


    Runnable stop = () -> setMode(Mode.STOPPED);
    Runnable idle = () -> setMode(Mode.IDLE);
    Runnable active = () -> setMode(Mode.ACTIVE);
    Runnable shoot = () -> setMode(Mode.SHOOTING);

    public Command cmdStop;
    public Command cmdIdle;
    public Command cmdActive;
    public Command cmdShooting;

    public void commands() {
        cmdStop = instant(() -> setMode(Mode.STOPPED));
                /*Command.build()
                .setStart(()-> setMode(Mode.STOPPED))
                .setDone(() -> true)
                .requiring(flywheel.flywheel.getMotors()[0], flywheel.flywheel.getMotors()[1], transfer.motor().motor(), blocker.servo().servo());*/
        cmdIdle = instant(() -> setMode(Mode.IDLE));
                /*Command.build()
                .setStart(()-> setMode(Mode.IDLE))
                .setDone(() -> true)
                .requiring(flywheel.flywheel.getMotors()[0], flywheel.flywheel.getMotors()[1],
                        transfer.motor().motor(),
                        hood.servo().servo(),
                        turret.getServos()[0], turret.getServos()[1],
                        blocker.servo().servo());*/
        cmdActive = instant(() -> setMode(Mode.ACTIVE));/*Command.build()
                .setStart(()-> setMode(Mode.ACTIVE))
                .setDone(() -> true)
                .requiring(flywheel.flywheel.getMotors()[0], flywheel.flywheel.getMotors()[1], transfer.motor().motor(), hood.servo().servo(), turret.getServos()[0], turret.getServos()[1], blocker.servo().servo());*/
        cmdShooting = instant(() -> setMode(Mode.SHOOTING));/*Command.build()
                .setStart(()-> setMode(Mode.SHOOTING))
                .setDone(() -> true)
                .requiring(flywheel.flywheel.getMotors()[0], flywheel.flywheel.getMotors()[1], transfer.motor().motor(), hood.servo().servo(), turret.getServos()[0], turret.getServos()[1], blocker.servo().servo());*/
    }
}