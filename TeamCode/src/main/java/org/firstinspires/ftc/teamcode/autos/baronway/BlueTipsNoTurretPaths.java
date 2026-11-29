package org.firstinspires.ftc.teamcode.autos.baronway;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;

// BLUE paths for BlueAutoNoTurret. Every point is the red point from TipsNoTurretPaths at
// (144 - x, 144 - y) with heading = red heading + 180. If a red point changes, update it here too.
// Suffixes say which cases use a point/path: G1G2, G1B2, B1G2, B1B2 (good/bad hive check 1, good/bad hive check 2).
public class BlueTipsNoTurretPaths {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start;
    private final Pose gardenIntake;
    private final Pose toShoot2, toShoot2Control1, toShoot2Control2;
    private final Pose flower1Intake, flower1IntakeControl1B1G2B1B2;
    private final Pose toShoot3;
    private final Pose preloadIntake, preloadIntakeControl1, preloadIntakeControl2;
    private final Pose toShoot4G1G2G1B2, toShoot4G1G2G1B2Control1, toShoot4G1G2G1B2Control2;
    private final Pose toShoot4B1G2B1B2, toShoot4B1G2B1B2Control1, toShoot4B1G2B1B2Control2;
    private final Pose return1ShootG1B2, return1ShootG1B2Control1, return1ShootG1B2Control2;
    private final Pose return1ShootB1G2B1B2, return1ShootB1G2B1B2Control1, return1ShootB1G2B1B2Control2;
    private final Pose flower2Intake;
    private final Pose flower2IntakeControl1G1G2, flower2IntakeControl2G1G2;
    private final Pose flower2IntakeControl1G1B2B1G2B1B2, flower2IntakeControl2G1B2B1G2B1B2;
    private final Pose toShoot5, toShoot5Control1, toShoot5Segment2Start;
    private final Pose park, parkControl1;

    public BlueTipsNoTurretPaths() {
        start = p(89, 136, 0);
        gardenIntake = p(135.5036, 137, 0);
        toShoot2 = p(97, 24, 270);
        toShoot2Control1 = p(95.76, 129.58, 180);
        toShoot2Control2 = p(122.3, 33.89, 180);
        flower1Intake = p(96.9853, 13.9728, 270);
        flower1IntakeControl1B1G2B1B2 = p(126.0293, 75.3314, 180);
        toShoot3 = p(97, 24, 270);
        preloadIntake = p(136, 46.5, 90);
        preloadIntakeControl1 = p(133.51, 32.4, 180);
        preloadIntakeControl2 = p(133.94, 22.09, 180);
        toShoot4G1G2G1B2 = p(91.6158, 128.128, 0);
        toShoot4G1G2G1B2Control1 = p(87.65, 5.36, 180);
        toShoot4G1G2G1B2Control2 = p(129.5585, 125.0473, 180);
        toShoot4B1G2B1B2 = p(97, 28, 0);
        toShoot4B1G2B1B2Control1 = p(135.51, 14.57, 180);
        toShoot4B1G2B1B2Control2 = p(136, 31, 180);
        return1ShootG1B2 = p(97.0223, 23.8279, 0);
        return1ShootG1B2Control1 = p(68.5251, 64.3943, 180);
        return1ShootG1B2Control2 = p(88.8904, 26.6485, 180);
        return1ShootB1G2B1B2 = p(100, 125, 330);
        return1ShootB1G2B1B2Control1 = p(104.68, 35.34, 180);
        return1ShootB1G2B1B2Control2 = p(126.3, 75.59, 180);
        flower2Intake = p(132, 97, 0);
        flower2IntakeControl1G1G2 = p(110, 98, 180);
        flower2IntakeControl2G1G2 = p(117, 97, 180);
        flower2IntakeControl1G1B2B1G2B1B2 = p(119.46, 25.85, 180);
        flower2IntakeControl2G1B2B1G2B1B2 = p(93.66, 99.31, 180);
        toShoot5 = p(100, 128, 300);
        toShoot5Control1 = p(114.87, 95.57, 180);
        toShoot5Segment2Start = p(100, 125, 307.6565);
        park = p(132, 54, 90);
        parkControl1 = p(134, 102, 180);
    }

    private Pose p(double x, double y, double headingDeg) {
        return poseFactory.of(x, y, headingDeg);
    }

    public Pose start() {
        return start;
    }

    // ---- All cases ----
    public Path gardenIntake() {
        return Paths.line(start, gardenIntake).constant(gardenIntake);
    }

    // Hive check 1 happens here (top shooting spot)
    public Path toShoot2() {
        return Paths.curve(gardenIntake, toShoot2Control1, toShoot2Control2, toShoot2).reverseTangent();
    }

    // The path file turns to 90 at the end of toShoot2
    public Pose toShoot2Turned() {
        return toShoot2;
    }

    // ---- Good 1 (G1G2, G1B2) ----
    public Path flower1IntakeG1G2G1B2() {
        return Paths.line(toShoot2, flower1Intake).constant(flower1Intake);
    }

    // ---- Bad 1 (B1G2, B1B2) ----
    public Path return1ShootB1G2B1B2() {
        return Paths.curve(toShoot2, return1ShootB1G2B1B2Control1, return1ShootB1G2B1B2Control2, return1ShootB1G2B1B2).reverseTangent();
    }

    public Pose return1ShootB1G2B1B2Turned() {
        return return1ShootB1G2B1B2;
    }

    // Holds 90 the whole way so the flower arm faces the flower when it arrives
    public Path flower1IntakeB1G2B1B2() {
        return Paths.curve(return1ShootB1G2B1B2, flower1IntakeControl1B1G2B1B2, flower1Intake).constant(flower1Intake);
    }

    // ---- All cases ----
    public Path toShoot3() {
        return Paths.line(flower1Intake, toShoot3).reverseTangent();
    }

    public Path preloadIntake() {
        return Paths.curve(toShoot3, preloadIntakeControl1, preloadIntakeControl2, preloadIntake).tangent();
    }

    // Same curve as preloadIntake(), split at splitT (0-1 along the curve) so the end can be driven
    // slower: everything after splitT is capped at endSpeed (in/s). Both pieces trace the exact same curve.
    public Path preloadIntake(double splitT, double endSpeed) {
        Pose[] pts = {toShoot3, preloadIntakeControl1, preloadIntakeControl2, preloadIntake};
        // De Casteljau split of the cubic bezier
        Pose a = lerp(pts[0], pts[1], splitT), b = lerp(pts[1], pts[2], splitT), c = lerp(pts[2], pts[3], splitT);
        Pose d = lerp(a, b, splitT), e = lerp(b, c, splitT);
        Pose mid = lerp(d, e, splitT);
        Path first = Paths.curve(pts[0], a, d, mid).tangent();
        Path end = Paths.curve(mid, e, c, pts[3]).tangent()
                .with(Constants.foresightConfig.maxPathSpeed.at(endSpeed));
        return Paths.path(first, end);
    }

    private static Pose lerp(Pose p, Pose q, double t) {
        return new Pose(p.x() + (q.x() - p.x()) * t, p.y() + (q.y() - p.y()) * t);
    }

    // Hive check 2 happens here for G1 cases (bottom shooting spot)
    public Path toShoot4G1G2G1B2() {
        return Paths.curve(preloadIntake, toShoot4G1G2G1B2Control1, toShoot4G1G2G1B2Control2, toShoot4G1G2G1B2).reverseTangent();
    }

    public Path toShoot4B1G2B1B2() {
        return Paths.curve(preloadIntake, toShoot4B1G2B1B2Control1, toShoot4B1G2B1B2Control2, toShoot4B1G2B1B2).reverseTangent();
    }

    // ---- G1B2 only ----
    public Path return1ShootG1B2() {
        return Paths.curve(toShoot4G1G2G1B2, return1ShootG1B2Control1, return1ShootG1B2Control2, return1ShootG1B2).tangent();
    }

    public Pose return1ShootG1B2Turned() {
        return return1ShootG1B2;
    }

    // ---- flower2Intake ----
    public Path flower2IntakeG1G2() {
        return Paths.curve(toShoot4G1G2G1B2, flower2IntakeControl1G1G2, flower2IntakeControl2G1G2, flower2Intake).tangent();
    }

    public Path flower2IntakeG1B2() {
        return Paths.curve(return1ShootG1B2, flower2IntakeControl1G1B2B1G2B1B2, flower2IntakeControl2G1B2B1G2B1B2, flower2Intake).tangent();
    }

    public Path flower2IntakeB1G2B1B2() {
        return Paths.curve(toShoot4B1G2B1B2, flower2IntakeControl1G1B2B1G2B1B2, flower2IntakeControl2G1B2B1G2B1B2, flower2Intake).tangent();
    }

    // Hive check 2 happens here for B1 cases (bottom shooting spot)
    public Path toShoot5() {
        // Reverse tangent for most of the path, then blend the heading to toShoot5's heading at the end
        return Paths.curve(flower2Intake, toShoot5Control1, toShoot5).heading(Interpolator.piecewise()
                .until(0.6993, Interpolator.tangent.reverse())
                .until(1, Interpolator.linear(toShoot5Segment2Start, toShoot5)));
    }

    // ---- park ----
    public Path parkG1G2G1B2B1G2() {
        return Paths.curve(toShoot5, parkControl1, park).reverseTangent();
    }
}
