package org.firstinspires.ftc.teamcode.Utils;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;

public class Utils {
    //Drivetrain -> Shooter variables
    public static double x;
    public static double y;
    private static double heading;
    private final static double shooterOffset = 0; //inches
    static double hd;
    static double dx;
    static double dy;
    static double da;
    static double ax = 60;
    static double ay = 56;
    static double vx = 0;
    static double vy = 0;
    static Pose p;
    public static Zone currZone;

    static int hive = 1;

    public static double d(double d) {return Math.pow((getHiveDistance() * 0.0254), d);}

    //Returns the current closest alliance specific Hive
    public static int getHive() {
        if (y < 60){hive = 0;} else if(y > 84) {hive = 1;}
        return hive;
    }

    //Synchronizes the Utils hive calculations with the passed x,y and heading
    public static void syncPose(Pose p){
        Utils.x = p.x();
        Utils.y = p.y();
        Utils.heading = p.heading();
        Utils.p = p;
    }

    public static void syncVel(double vx, double vy){
        Utils.vx = vx;
        Utils.vy = vy;
    }
    //Method override to return the x,y and heading information
    public static double[] syncPose(){
        return new double[] {x,y,heading};
    }

    //Updates the hive distance and angle measurements within Utils
    public static void updateAimpoint() {
        currZone = getZone() != null ? getZone() : currZone;
        hd = Math.toDegrees(heading);
        double tax = ax + getZone().getxOff();
        double tay = ay + getZone().getyOff();
        dx = tax - x + (y < 72 ? 0 : 4);
        dy = y < 72 ? tay - y : -(tay - (141.5 - y));
    }

    public static void SOTMAimpoint(){
        double mx = ax + vx*1.3;
        double my = ay + vy*1.3;
        hd = Math.toDegrees(heading);
        dx = mx - x - (Math.cos(Math.toRadians(hd)) * shooterOffset);
        dy = (my + ((92 - my) * getHive())) - y - (Math.sin(Math.toRadians(hd)) * shooterOffset);
        dy += Math.signum(dy) * Math.abs(dx/12); //shifts aimpoint as x grows farther from hive
    }

    //Returns the angle in degrees wrapped between 0 and 360 from the bot to the hive
    public static double getHiveAngle() { //returns angle in degrees
        updateAimpoint();
        da = (Math.toDegrees(Math.atan2(dy,dx)) + 90)%360;
        double angle = hd - da;
        if (angle >= 180){
            angle = -360 + angle;
        }
        return (angle);
    }
    //Returns the absolute distance from the bot to hive, as the hypotenuse of a triangle with legs dx and dy
    public static double getHiveDistance() { //returns distance in inches
        return Math.hypot(dy, dx);
    }
    public static double getFlywheelTarget() {
        return (currZone.getTps());
    }

    public static double getHoodTarget() {
        return (currZone.getAngle());
    }

    public static void tuneHivePoint(Gamepad gamepad2){
        if (gamepad2.dpadRightWasPressed()) {
            ax -= 1;
        }
        if (gamepad2.dpadLeftWasPressed()) {
            ax -= 1;
        }
        if (gamepad2.dpadUpWasPressed()) {
            ay += 1;
        }
        if (gamepad2.dpadDownWasPressed()) {
            ay -= 1;
        }

    }

    public static double wrap(double a,double b, double c){return Math.max(a,Math.min(b,c));}
    //TODO Add zones :sob:
    public static Zone[] zones  = new Zone[] {};
    public static Zone getZone(){
        for (Zone z : zones) {
            //If the current hive is alliance then check normal Zone else check Base zone
            if (hive == 0 ? z.inZone(p) : z.mirror().inZone(p)) {
                return hive == 0 ? z : z.mirror();
            }
        }
        return null;

    }
}
