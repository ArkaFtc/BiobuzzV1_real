package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.PIDFController;
import org.firstinspires.ftc.teamcode.utils.SimpleMotorFeedforward;
import org.firstinspires.ftc.teamcode.utils.CachedServo;
import org.firstinspires.ftc.teamcode.utils.CachedMotor;

@Configurable
public class Shooter {

    private CachedMotor shooterCachedMotor1, shooterCachedMotor2, shooterEncoder1, shooterEncoder2;
    private Servo turret1, turret2;

    private CachedServo gate, hood;

    VoltageSensor voltageSensor;
    // Voltage reads aren't bulk cached, so only re-read every voltageReadInterval seconds
    public static double voltageReadInterval = 0.25;
    private double cachedVoltage = 12;
    private long lastVoltageRead = 0;

    private PIDFController pidf;
    private SimpleMotorFeedforward feedforward;
    private double ticksPerDeg = 0.0029444444444444444;
    private double targetVelocity = 0.0;
    private double currentVelocity = 0.0;
    public static double diffTurret = -0.003; // 0.004
    // --- Flywheel PIDF coefficients ---
    public static double kP = 0.0046;
    public static double kD = 0.000007;

    public static double kS = 0.0613641; // Static feedforward
    public static double kV = 0.00042;
    public static boolean invertEncoder = true;// Velocity feedforward

    public static boolean enablePIDF = true;


    // --- Hood bounds ---
    public static double hoodLowerBound = 0.09;
    public static double hoodUpperBound = 0.8;

    public static double turretMidPos = 0.5; //0.49
    public static double turretUpperBound = 0.95;
    public static double turretLowerBound = 0.05;

    static Pose RightBlueGoalPose = new Pose(83, 87);
    static Pose LeftBlueGoalPose = new Pose(83, 51);
    static Pose RightRedGoalPose = new Pose(60, 51);
    static Pose LeftRedGoalPose = new Pose(57, 84); //60, 87 >> 57, 84


    // Each alliance has a left and right goal; the shooter aims at whichever is closer
    public enum Goal {
        RED(LeftRedGoalPose, RightRedGoalPose),
        BLUE(LeftBlueGoalPose, RightBlueGoalPose);

        final Pose left, right;

        Goal(Pose left, Pose right) {
            this.left = left;
            this.right = right;
        }

        public static Goal of(Alliance alliance) {
            return alliance == Alliance.RED ? RED : BLUE;
        }

        public double distanceToLeft(Pose currPosition) {
            return Math.hypot(left.x() - currPosition.x(), left.y() - currPosition.y());
        }

        public double distanceToRight(Pose currPosition) {
            return Math.hypot(right.x() - currPosition.x(), right.y() - currPosition.y());
        }

        public boolean isLeftCloser(Pose currPosition) {
            return distanceToLeft(currPosition) <= distanceToRight(currPosition);
        }

        public Pose closest(Pose currPosition) {
            return isLeftCloser(currPosition) ? left : right;
        }
    }

    // Flywheel velocity added to the lookup table, one per goal; only the goal being aimed at is applied
    public static double leftGoalPowerOffset = 0;
    public static double rightGoalPowerOffset = 0;
    public static double hoodOffset = 0;
    // Shifts the aimed goal along y (inches), set from teleop
    public static double goalYOffset = 0;
    // Shifts each goal along x (inches), set from teleop; only the side being aimed at gets nudged
    public static double leftGoalXOffset = 0;
    public static double rightGoalXOffset = 0;


    public static double upperGateOpenPos = 0.67;
    public static double upperGateClosedPos = 0.5;


    private double prevTargetVelocity = 0.0;
    private long prevTargetTime;

    public Shooter(HardwareMap hardwareMap) {
        shooterCachedMotor1 = new CachedMotor(hardwareMap, "shooterMotor1");
        shooterCachedMotor2 = new CachedMotor(hardwareMap, "shooterMotor2");

        shooterEncoder1 = new CachedMotor(hardwareMap, "shooterMotor1");
        shooterEncoder2 = new CachedMotor(hardwareMap, "shooterMotor2");


        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        gate = new CachedServo(hardwareMap, "gate");
        turret1 = hardwareMap.servo.get("turret1");
        turret2 = hardwareMap.servo.get("turret2");

        hood = new CachedServo(hardwareMap, "hood");

        pidf = new PIDFController(kP, 0, kD, 0);
        feedforward = new SimpleMotorFeedforward(kS, kV);

        prevTargetTime = System.nanoTime();
    }

    public double convertAngletoPos(double angle) {
        return (angle * ticksPerDeg + turretMidPos);

    }

    public void setTurretPos(double pos) {
        turret1.setPosition(pos + diffTurret);
        turret2.setPosition(pos - diffTurret);

    }

    public void setGate(boolean open) {
        if (open) {
            gate.setPosition(upperGateOpenPos);
        } else {
            gate.setPosition(upperGateClosedPos);
        }
    }

    public double[] getAngleDistance(Pose currPosition, Alliance alliance) {
        return getAngleDistance(currPosition, getClosestGoal(currPosition, alliance));
    }

    public Pose getClosestGoal(Pose currPosition, Alliance alliance) {
        Goal goals = Goal.of(alliance);
        boolean left = goals.isLeftCloser(currPosition);
        Pose goal = left ? goals.left : goals.right;
        double xOffset = left ? leftGoalXOffset : rightGoalXOffset;
        return new Pose(goal.x() + xOffset, goal.y() + goalYOffset);
    }

    public double getLeftGoalDistance(Pose currPosition, Alliance alliance) {
        return Goal.of(alliance).distanceToLeft(currPosition);
    }

    public double getRightGoalDistance(Pose currPosition, Alliance alliance) {
        return Goal.of(alliance).distanceToRight(currPosition);
    }

    // "Left" or "Right": the goal aimAtTarget picks (the closer one)
    public String getAimedGoalSide(Pose currPosition, Alliance alliance) {
        return Goal.of(alliance).isLeftCloser(currPosition) ? "Left" : "Right";
    }

    public double[] getAngleDistance(Pose currPosition, Pose target) {
        double dx = target.x() - currPosition.x();
        double dy = target.y() - currPosition.y();
        double angle = Math.atan2(dy, dx);
        // Turret mid position (0 deg) faces the back of the robot, hence the +180
        double turretAngle = Math.toDegrees(-angle + currPosition.heading()) + 180;

        while (Math.abs(turretAngle) >= 180) {
            if (turretAngle > 0) {
                turretAngle -= 360;
            } else {
                turretAngle += 360;
            }
        }

        double distance = Math.hypot(dx, dy);

        return new double[]{turretAngle, distance};
    }


    public void aimAtTarget(Pose currPosition, Alliance alliance) {
        double powerOffset = Goal.of(alliance).isLeftCloser(currPosition) ? leftGoalPowerOffset : rightGoalPowerOffset;
        aimAtTarget(currPosition, getClosestGoal(currPosition, alliance), powerOffset);
    }

    public void aimAtTarget(Pose currPosition, Pose target) {
        aimAtTarget(currPosition, target, 0);
    }

    private void aimAtTarget(Pose currPosition, Pose target, double powerOffset) {
        double[] angleDistance = getAngleDistance(currPosition, target);
        double angle = angleDistance[0];
        double distance = angleDistance[1];
        setTargetVelocity(Tables.getShooterVelocity(distance) + powerOffset);
        setHood(Tables.getHoodPosition(distance) + hoodOffset);
        setTurretAngle(angle);
    }

    // Points only the turret at the closest goal, leaving velocity and hood alone
    public void aimTurret(Pose currPosition, Alliance alliance) {
        aimTurret(currPosition, alliance, 0);
    }

    // posOffset is added to the servo position after aiming (for manual nudging)
    public void aimTurret(Pose currPosition, Alliance alliance, double posOffset) {
        setTurretAngle(getAngleDistance(currPosition, alliance)[0], posOffset);
    }

    // Same as aimTurret, but adds leftOffsetDeg / rightOffsetDeg to the turret angle depending on which goal is aimed at
    public void aimTurretWithGoalOffsets(Pose currPosition, Alliance alliance, double leftOffsetDeg, double rightOffsetDeg) {
        double angle = getAngleDistance(currPosition, alliance)[0];
        angle += Goal.of(alliance).isLeftCloser(currPosition) ? leftOffsetDeg : rightOffsetDeg;
        setTurretAngle(angle);
    }

    private void setTurretAngle(double angle) {
        setTurretAngle(angle, 0);
    }

    private void setTurretAngle(double angle, double posOffset) {
        // Clipped so the turret never goes past its physical limits
        setTurretPos(Range.clip(convertAngletoPos(angle) + posOffset, turretLowerBound, turretUpperBound));
    }

    public void setTargetVelocity(double target) {
        // Only reset the controller when the target changes, so calling this every loop keeps its state
        if (target != targetVelocity) {
            pidf.reset();
        }
        targetVelocity = target;
    }

    // Apply new gains while running (the controllers otherwise only read kP/kS/kV once at startup)
    public void setGains(double p, double s, double v) {
        pidf.setP(p);
        feedforward = new SimpleMotorFeedforward(s, v);
    }

    // NEW: apply every flywheel gain while running: PIDF controller (p, i, d, f) and feedforward (s, v)
    public void setGains(double p, double i, double d, double f, double s, double v) {
        pidf = new PIDFController(p, i, d, f);
        feedforward = new SimpleMotorFeedforward(s, v);
    }

    public double getCurrentVelocity() {
        return currentVelocity;
    }

    public void setDirectPower(double power) {
        long now = System.nanoTime();
        if (now - lastVoltageRead >= voltageReadInterval * 1e9) {
            lastVoltageRead = now;
            double v = voltageSensor.getVoltage();
            if (v > 0) cachedVoltage = v;
        }
        power = power * 12 / cachedVoltage;
        shooterCachedMotor1.set(-power);
        shooterCachedMotor2.set(power);
    }

    public double getShooter1Current() {
        return shooterCachedMotor1.getCurrentDraw();
    }

    public double getShooter2Current() {
        return shooterCachedMotor2.getCurrentDraw();
    }

    public void setHood(double pos) {
        hood.setPosition(Range.clip(pos, hoodLowerBound, hoodUpperBound));
    }

    // Use instead of update() to run the flywheel at a fixed power, skipping velocity control
    public void updateDirect(double power) {
        currentVelocity = getCurrentVelo();
        setDirectPower(power);
        gate.update();
        update_motors();
    }

    public void update() {
        // Measure velocity
        currentVelocity = getCurrentVelo();

        long currTime = System.nanoTime();
        double dt = (currTime - prevTargetTime) / 1e9;
        double accel = 0.0;
        if (prevTargetTime != 0 && dt > 0) {
            accel = (targetVelocity - prevTargetVelocity) / dt;
        }
        prevTargetVelocity = targetVelocity;
        prevTargetTime = currTime;

        double outputPower;

        if (targetVelocity <= 0) {
            outputPower = 0;
        } else {
            outputPower = feedforward.calculate(targetVelocity, accel);
            if (enablePIDF) {
                double error = (targetVelocity - currentVelocity);

                if (Math.abs(error) > 60)
                    outputPower = Math.signum(error);
                else
                    outputPower += pidf.calculate(currentVelocity, targetVelocity);
            }
        }

        setDirectPower(Math.max(outputPower, 0));
        gate.update();
        hood.update();
        update_motors();
    }

    public void update_motors() {
        shooterCachedMotor1.update();
        shooterCachedMotor2.update();
    }

    public double getTargetVelo() {
        return targetVelocity;
    }

    public double getCurrentVelo() {
        double v = shooterEncoder1.getVelocity();
        return invertEncoder ? -v : v;
    }

    public static class Tables {
        private static final double[] DISTANCES = {
                23, 27.7, 33, 38.91, 45.9,
                52.5, 56.6, 64.76, 74, 86
        };

        private static final double[] HOOD = {
                0.8, 0.66, 0.58, 0.54, 0.44,
                0.426, 0.4, 0.38, 0.24, 0.2
        };

        private static final double[] VELOCITY = {
                1460, 1460, 1460, 1490, 1510,
                1570, 1570, 1610, 1710, 1830
        };

        public static double getHoodPosition(double distance) {
            return interpolate(distance, DISTANCES, HOOD);
        }


        public static double getShooterVelocity(double distance) {
            return interpolate(distance, DISTANCES, VELOCITY);
        }

        private static double interpolate(double x, double[] xValues, double[] yValues) {

            // Clamp below smallest value
            if (x <= xValues[0])
                return yValues[0];

            // Clamp above largest value
            if (x >= xValues[xValues.length - 1])
                return yValues[yValues.length - 1];

            // Find interval
            for (int i = 0; i < xValues.length - 1; i++) {

                if (x >= xValues[i] && x <= xValues[i + 1]) {

                    double x1 = xValues[i];
                    double x2 = xValues[i + 1];

                    double y1 = yValues[i];
                    double y2 = yValues[i + 1];

                    double t = (x - x1) / (x2 - x1);

                    return y1 + t * (y2 - y1);
                }
            }

            // Should never happen
            return yValues[yValues.length - 1];
        }
    }
}
