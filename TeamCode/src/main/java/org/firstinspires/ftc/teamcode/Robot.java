package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Mechanisms.Intake.Depollinator;
import org.firstinspires.ftc.teamcode.Mechanisms.Intake.Intake;
import org.firstinspires.ftc.teamcode.Mechanisms.Light;
import org.firstinspires.ftc.teamcode.Mechanisms.Shooter.Flywheel.Flywheel;
import org.firstinspires.ftc.teamcode.Mechanisms.Shooter.Hood;
import org.firstinspires.ftc.teamcode.Mechanisms.Transfer.Blocker;
import org.firstinspires.ftc.teamcode.Mechanisms.Transfer.Transfer;
import org.firstinspires.ftc.teamcode.Mechanisms.Turret;
import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.Utils.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

//TODO incorporate light response with flywheel/hood readiness
public class Robot {
    //miscellaneous
    public Follower follower;
    HardwareMap hardwareMap;
    Gamepad gamepad1;
    Gamepad gamepad2;
    Telemetry telemetry;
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

    //timer
    Timer runtime;

    //used for singleplayer or multiplayer intake controls
    boolean singlePlayer = false;

    //commands
    public Command cmdShoot;

    public Robot(HardwareMap hamp, Gamepad gp1, Gamepad gp2, Telemetry tlm) {
        //miscellaneous
        follower = Constants.create(hardwareMap);

        hardwareMap = hamp;
        gamepad1 = gp1;
        gamepad2 = gp2;
        telemetry = tlm;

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

        runtime = new Timer();

        //init stuff
        depollinator.raise();
        intake.in();
        transfer.idle();
        turret.idle();
        flywheel.idle();
        light.off();
        //blocker and hood need to be set in the start, not the init (they are not state machines)

        //commands
        cmdShoot = sequential(
                transfer.cmdIdle,
                blocker.cmdLower,
                turret.cmdActive,
                hood.cmdActive,
                flywheel.cmdActive,
                waitMs(750),
                intake.cmdIn,
                transfer.cmdActive,
                blocker.cmdRaise,
                waitMs(500),
                transfer.cmdIdle,
                blocker.cmdLower,
                turret.cmdIdle,
                hood.cmdIdle,
                flywheel.cmdIdle
        );
    }

    public void savePose(){OpModeStorage.autonomousEndPose = follower.pose();}
    public void loadPose(){follower.setPose(OpModeStorage.autonomousEndPose);}

    public void autoStart() {
        runtime.reset();

        depollinator.raise();
        intake.in();
        transfer.idle();
        blocker.lower();
        turret.idle();
        hood.idle();
        flywheel.idle();
        light.auto();
    }
    public void teleopStart() {
        runtime.reset();

        depollinator.raise();
        intake.in();
        transfer.idle();
        blocker.lower();
        turret.idle();
        hood.idle();
        flywheel.idle();
        light.reactive();

        loadPose();
    }

    public void stop() {
        depollinator.raise();
        depollinator.update();
        intake.deenergise();
        intake.update();
        transfer.deenergise();
        transfer.update();
        blocker.lower();
        turret.idle();
        turret.update();
        hood.idle();
        light.off();
        light.update();

        follower.hold(follower.pose());
        savePose();
        follower.update();
    }

    public void autoLoop() {
        drivetrain.positionUpdate();

        depollinator.update();
        intake.update();
        transfer.update();
        turret.update();
        flywheel.update();
        light.update();

        follower.update();
        telemetry.update();
    }

    public void teleopLoop() {
        drivetrain.loop();

        depollinatorControl();
        depollinator.update();

        singlePlayerControl();
        intakeControl();
        intake.update();
        transferControl();
        transfer.update();
        flushControl();

        shootControl();
        turret.update();
        flywheel.update();

        lightControl();
        light.update();

        follower.update();
        telemetry.update();
    }

    public void depollinatorControl() {
        if (gamepad1.yWasPressed()) {
            depollinator.toggle();
        }
    }

    public void singlePlayerControl() {
        if (gamepad1.backWasPressed()) {
            singlePlayer = !singlePlayer;
        }
    }
    public void intakeControl() {
        if (singlePlayer) {
            if (gamepad1.rightBumperWasPressed()) {
                intake.in();
            } else if (gamepad1.leftBumperWasPressed()) {
                intake.out();
            } else if (gamepad1.xWasPressed()) {
                intake.deenergise();
            }
        } else {
            //Allows intake control as long as both triggers are not presses together
            if (!(gamepad2.right_trigger_pressed && gamepad2.left_trigger_pressed)) {
                if (gamepad2.right_trigger_pressed)
                    intake.in();
                else if (gamepad2.left_trigger_pressed)
                    intake.out();
                else
                    intake.deenergise();
            }
        }
    }
    public void transferControl() {
        if (!(gamepad2.right_trigger_pressed && gamepad2.left_trigger_pressed)) {
            if (gamepad1.right_trigger_pressed)
                transfer.active();
            else
                transfer.idle();
        }
    }
    public void flushControl() {
        if (gamepad2.right_trigger_pressed && gamepad2.left_trigger_pressed) {
            intake.out();
            transfer.out();
        }
    }
    public void shootControl() {
        if (gamepad1.right_trigger_pressed) {
            intake.in();
            transfer.active();
            blocker.raise();
            turret.active();
            hood.active();
            flywheel.active();
        } else if (gamepad1.left_trigger_pressed) {
            transfer.idle();
            blocker.lower();
            turret.active();
            hood.active();
            flywheel.active();
        } else {
            transfer.idle();
            blocker.lower();
            turret.idle();
            hood.idle();
            flywheel.idle();
        }

        //Updates light readiness while in shooting || aiming mode
        if (gamepad1.left_trigger_pressed || gamepad1.right_trigger_pressed) {
            light.setReadiness(flywheel.isReady());
        }
    }

    public void lightControl() {
        if (gamepad1.bWasPressed())
            light.off();
        else if (gamepad1.aWasPressed())
            light.reactive();
        else if (gamepad1.xWasPressed())
            light.endgame();
    }
}
