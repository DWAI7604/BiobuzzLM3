package org.firstinspires.ftc.teamcode.Autos;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.Robot;

@Autonomous(name = "Two Tip", group = "Autonomous")
public class twoTip extends LinearOpMode {

    Follower f;
    Robot bot;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(30.3173, 11.2717, 90);
    private final Pose gardenApproach1 = poseFactory.of(7.3125, 11.2, -90);
    private final Pose gardenApproach1Control1 = poseFactory.of(6.75, 20.75, 0);
    private final Pose gardenRetreat = poseFactory.of(7.75, 13.75, -90);
    private final Pose gardenApproach2 = poseFactory.of(7.31, 11.2, -90);
    private final Pose push = poseFactory.of(12.75, 94.75, -90);
    private final Pose pushControl1 = poseFactory.of(8.75, 26.75, 0);
    private final Pose pushControl2 = poseFactory.of(31.75, 53.75, 0);
    private final Pose pushControl3 = poseFactory.of(0, 61.75, 0);
    private final Pose pushControl4 = poseFactory.of(7.75, 55.75, 0);
    private final Pose pushSegment1Heading = poseFactory.of(12.75, 94.75, -90);
    private final Pose pushSegment2Start = poseFactory.of(12.75, 94.75, -90);
    private final Pose pushSegment2End = poseFactory.of(12.75, 94.75, -98);
    private final Pose pushSegment4Start = poseFactory.of(12.75, 94.75, -70.6169);
    private final Pose pushSegment4End = poseFactory.of(12.75, 94.75, -90);
    private final Pose pushSegment5Heading = poseFactory.of(12.75, 94.75, -90);
    private final Pose hive1 = poseFactory.of(35.75, 118.75, 63.6874);
    private final Pose hive1Control1 = poseFactory.of(21.75, 76.75, 0);
    private final Pose hive1Control2 = poseFactory.of(29.75, 106.75, 0);
    private final Pose hive1Segment1Heading = poseFactory.of(35.75, 118.75, -90);
    private final Pose hive1Segment2Start = poseFactory.of(35.75, 118.75, -90);
    private final Pose hive1Segment2End = poseFactory.of(35.75, 118.75, 65);
    private final Pose hive1Segment3Target = poseFactory.of(47, 141.5, 0);
    private final Pose flower1Approach1Start = poseFactory.of(35.75, 118.75, 64);
    private final Pose flower1Approach1 = poseFactory.of(46.75, 119.75, 90);
    private final Pose flower1Approach1Control1 = poseFactory.of(46.75, 112.75, 0);
    private final Pose flower1Retreat = poseFactory.of(46.75, 117.75, 90);
    private final Pose flower1Approach2 = poseFactory.of(46.75, 119.75, 90);
    private final Pose flower2Approach1 = poseFactory.of(21.75, 46.75, 180);
    private final Pose flower2Approach1Control1 = poseFactory.of(46.75, 111.75, 0);
    private final Pose flower2Approach1Control2 = poseFactory.of(25.75, 96.75, 0);
    private final Pose flower2Approach1Control3 = poseFactory.of(30.75, 46.75, 0);
    private final Pose flower2Approach1Segment1Start = poseFactory.of(21.75, 46.75, 90);
    private final Pose flower2Approach1Segment1End = poseFactory.of(21.75, 46.75, 67);
    private final Pose flower2Approach1Segment3Start = poseFactory.of(21.75, 46.75, 79.0689);
    private final Pose flower2Approach1Segment3End = poseFactory.of(21.75, 46.75, 180);
    private final Pose flower2Approach1Segment4Heading = poseFactory.of(21.75, 46.75, 180);
    private final Pose flower2Retreat = poseFactory.of(24.75, 46.75, 180);
    private final Pose flower2Approach2 = poseFactory.of(21.75, 46.75, 180);
    private final Pose hive2 = poseFactory.of(29.75, 127.75, -90);
    private final Pose hive2Control1 = poseFactory.of(29.75, 46.75, 0);
    private final Pose hive2Segment1Start = poseFactory.of(29.75, 127.75, 180);
    private final Pose hive2Segment1End = poseFactory.of(29.75, 127.75, -97);
    private final Pose park = poseFactory.of(9.75, 117.75, 0);
    private final Pose parkControl1 = poseFactory.of(9.75, 129.75, 0);
    private final Pose parkSegment1Start = poseFactory.of(9.75, 117.75, -90);
    private final Pose parkSegment1End = poseFactory.of(9.75, 117.75, 0);
    private final Pose parkSegment2Heading = poseFactory.of(9.75, 117.75, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                race(
                    sequential(
                        //first volley
                        bot.cmdShoot,

                        //garden
                        race(
                                waitMs(2000),
                                follow(f, gardenApproach1())
                        ),
                        waitMs(500),
                        follow(f, gardenRetreat()),
                        race(
                                waitMs(2000),
                                follow(f, gardenApproach2())
                        ),

                        //push
                        race(
                                waitMs(4000),
                                follow(f, push())
                        ),
                        bot.intake.cmdDeenergise,

                        //second volley
                        follow(f, hive1()),
                        parallel(
                                bot.depollinator.cmdLower,
                                bot.cmdShoot
                        ),

                        //third volley
                        follow(f, flower1Approach1()),
                        follow(f, flower1Retreat()),
                        follow(f, flower1Approach2()),
                        bot.cmdShoot,

                        //fourth volley
                        parallel(
                                sequential(
                                        waitMs(600),
                                        bot.depollinator.cmdRaise,
                                        bot.intake.cmdDeenergise,
                                        waitMs(1500),
                                        bot.depollinator.cmdLower,
                                        bot.intake.cmdIn
                                ),
                                follow(f, flower2Approach1())
                        ),
                        follow(f, flower2Retreat()),
                        follow(f, flower2Approach2()),
                        parallel(
                                sequential(
                                        waitMs(600),
                                        bot.depollinator.cmdRaise
                                ),
                                follow(f, hive2())
                        ),
                        bot.cmdShoot,
                        bot.intake.cmdStop

                        //park

                        ),
                    waitMs(27000)),
                    bot.flywheel.cmdCharge,
                    follow(f, park())
        );
    }
    @Override
    public void runOpMode() {
        bot = new Robot(hardwareMap,gamepad1,gamepad2,telemetry);
        f = bot.follower;
        Scheduler.reset();

        f.setPose(start);
        f.update();

        bot.light.auto();

        waitForStart();
        bot.autoStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            bot.autoLoop();

            Scheduler.execute();

            telemetry.addData("x", f.pose().x());
            telemetry.addData("y", f.pose().y());
            telemetry.addData("heading", f.pose().heading());

            if (f.currentPath() != null) {
                telemetry.addData("Current path distance remaining", f.distanceToEndpoint());
                telemetry.addData("Path number", f.pathIndex());
            }

        }
        bot.stop();
    }

    public Path gardenApproach1() {
        return Paths.curve(start, gardenApproach1Control1, gardenApproach1).constant(gardenApproach1);
    }

    public Path gardenRetreat() {
        return Paths.line(gardenApproach1, gardenRetreat).constant(gardenRetreat);
    }

    public Path gardenApproach2() {
        return Paths.line(gardenRetreat, gardenApproach2).constant(gardenApproach2);
    }

    public Path push() {
        return Paths.curve(gardenApproach2, pushControl1, pushControl2, pushControl3, pushControl4, push).heading(Interpolator.piecewise().until(0.1181, Interpolator.constant(pushSegment1Heading)).until(0.3425, Interpolator.linear(pushSegment2Start, pushSegment2End)).until(0.5039, Interpolator.tangent.reverse()).until(0.7441, Interpolator.linear(pushSegment4Start, pushSegment4End)).until(1, Interpolator.constant(pushSegment5Heading)));
    }

    public Path hive1() {
        return Paths.curve(push, hive1Control1, hive1Control2, hive1).heading(Interpolator.piecewise().until(0.0787, Interpolator.constant(hive1Segment1Heading)).until(0.4173, Interpolator.linear(hive1Segment2Start, hive1Segment2End)).until(1, Interpolator.facingPoint(hive1Segment3Target)));
    }

    public Path flower1Approach1() {
        return Paths.curve(flower1Approach1Start, flower1Approach1Control1, flower1Approach1).linear(flower1Approach1Start, flower1Approach1);
    }

    public Path flower1Retreat() {
        return Paths.line(flower1Approach1, flower1Retreat).constant(flower1Retreat);
    }

    public Path flower1Approach2() {
        return Paths.line(flower1Retreat, flower1Approach2).constant(flower1Approach2);
    }

    public Path flower2Approach1() {
        return Paths.curve(flower1Approach2, flower2Approach1Control1, flower2Approach1Control2, flower2Approach1Control3, flower2Approach1).heading(Interpolator.piecewise().until(0.2126, Interpolator.linear(flower2Approach1Segment1Start, flower2Approach1Segment1End)).until(0.752, Interpolator.tangent.reverse()).until(0.876, Interpolator.linear(flower2Approach1Segment3Start, flower2Approach1Segment3End)).until(1, Interpolator.constant(flower2Approach1Segment4Heading)));
    }

    public Path flower2Retreat() {
        return Paths.line(flower2Approach1, flower2Retreat).constant(flower2Retreat);
    }

    public Path flower2Approach2() {
        return Paths.line(flower2Retreat, flower2Approach2).tangent();
    }

    public Path hive2() {
        return Paths.curve(flower2Approach2, hive2Control1, hive2).heading(Interpolator.piecewise().until(0.185, Interpolator.linear(hive2Segment1Start, hive2Segment1End)).until(1, Interpolator.tangent.reverse()));
    }

    public Path park() {
        return Paths.curve(hive2, parkControl1, park).heading(Interpolator.piecewise().until(0.6772, Interpolator.linear(parkSegment1Start, parkSegment1End)).until(1, Interpolator.constant(parkSegment2Heading)));
    }
}
