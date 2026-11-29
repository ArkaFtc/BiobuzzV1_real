package org.firstinspires.ftc.teamcode.autos.baronway;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import android.util.Size;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.CommandOpMode;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.function.BooleanSupplier;

// Shared auto; redAutoNoTurret / blueAutoNoTurret pick the alliance (blue paths are mirrored in TipsNoTurretPaths)
// Two hive checks pick the route (same idea as "AprilTag Seen (webcam)": can we see the hive's tags, yes or no):
//   check 1 at toShoot2 (top spot), check 2 at the next bottom spot (toShoot4 for G1, toShoot5 for B1).
//   Tags seen = good (shoot here). No tags = bad (hive tipped, drive to the other spot and shoot there).
@Configurable
public abstract class AutoNoTurret extends CommandOpMode {
    public static double pathTimeoutMs = 4000;
    public static double spinUpTimeoutMs = 1500;
    public static double velocityTolerance = 40;
    public static double gateOpenMs = 100;
    public static double shootMs = 700;
    public static double shootFeedPower = 0.84;
    // The flower arm + dropdown go down BEFORE the robot starts driving to a flower; wait this long for them to finish moving
    public static double flowerArmSettleMs = 500;
    // Flower path completion that counts as "at the flower"; the arm-down timer starts here
    public static double flowerArriveCompletion = 0.9;
    // How long the flower arm stays down at the flower before lifting and moving on
    public static double flowerArmDownMs = 1000;
    // Speed cap (in/s) while driving into a flower (same idea as gardenIntakeSpeed)
    public static double flowerIntakeSpeed = 30;
    // Path completion on the way back from a flower at which the intake dropdown goes down
    public static double flower1ReturnDropCompletion = 0.1;
    public static double flower2ReturnDropCompletion = 0.5;
    public static double turnToleranceDeg = 5;
    public static double turnTimeoutMs = 1500;
    public static double idleFrontPower = 0.6;
    // Speed cap (in/s) for the garden intake path; max achievable forward is ~71
    public static double gardenIntakeSpeed = 30;
    // Preload intake path: everything after this point along the curve (0-1) is capped at preloadEndSpeed (in/s)
    public static double preloadSlowFromT = 0.75;
    public static double preloadEndSpeed = 20;

    // Turret angle offset (deg) added when aiming at the left / right goal (auto only)
    // Named by RED's goals (left = upper goal, right = lower goal); on blue they follow the mirrored goal
    public static double leftGoalTurretOffsetDeg = 6;
    public static double rightGoalTurretOffsetDeg = -4;

    // Shooter velocity / hood for each shooting spot (set when the robot starts driving to that spot)
    public static double startVelo = 1560, startHood = 0.44;
    public static double toShoot2Velo = 1440, toShoot2Hood = 0.62;
    public static double return1ShootB1G2B1B2Velo = 1470, return1ShootB1G2B1B2Hood = 0.5;
    public static double toShoot3Velo = 1420, toShoot3Hood = 0.62;
    public static double toShoot4G1G2G1B2Velo = 1460, toShoot4G1G2G1B2Hood = 0.64;
    public static double return1ShootG1B2Velo = 1420, return1ShootG1B2Hood = 0.58;
    public static double toShoot4B1G2B1B2Velo = 1410, toShoot4B1G2B1B2Hood = 0.64;
    public static double toShoot5Velo = 1440, toShoot5Hood = 0.54;

    // Flywheel gains for each shooting spot: P, I, D, F (PIDF controller) and S, V (feedforward).
    // -1 = not set: P, S, V use Shooter.kP / kS / kV, and I, D, F use defaultI / defaultD / defaultF below.
    // GoalX / GoalY = where the turret aims from that spot (field inches). -1 = use Shooter's default goal
    // (the closer of the alliance's two goals, same as before) for that value.
    // Default I, D, F (Shooter builds its controller with 0, 0, 0, so these start at 0)
    public static double defaultI = 0, defaultD = 0, defaultF = 0;
    // Blue goal X/Y in shotSettings: MIRROR = mirror the red goal (x -> 144 - x)
    static final double MIRROR = -2;
    public static double startP = -1, startI = -1, startD = -1, startF = -1, startS = -1, startV = -1;
    public static double startGoalX = -1, startGoalY = -1;
    public static double toShoot2P = -1, toShoot2I = -1, toShoot2D = -1, toShoot2F = -1, toShoot2S = -1, toShoot2V = -1;
    public static double toShoot2GoalX = -1, toShoot2GoalY = -1;
    public static double return1ShootB1G2B1B2P = -1, return1ShootB1G2B1B2I = -1, return1ShootB1G2B1B2D = -1, return1ShootB1G2B1B2F = -1, return1ShootB1G2B1B2S = -1, return1ShootB1G2B1B2V = -1;
    public static double return1ShootB1G2B1B2GoalX = -1, return1ShootB1G2B1B2GoalY = -1;
    public static double toShoot3P = -1, toShoot3I = -1, toShoot3D = -1, toShoot3F = -1, toShoot3S = -1, toShoot3V = -1;
    public static double toShoot3GoalX = -1, toShoot3GoalY = -1;
    public static double toShoot4G1G2G1B2P = -1, toShoot4G1G2G1B2I = -1, toShoot4G1G2G1B2D = -1, toShoot4G1G2G1B2F = -1, toShoot4G1G2G1B2S = -1, toShoot4G1G2G1B2V = -1;
    public static double toShoot4G1G2G1B2GoalX = -1, toShoot4G1G2G1B2GoalY = -1;
    public static double return1ShootG1B2P = -1, return1ShootG1B2I = -1, return1ShootG1B2D = -1, return1ShootG1B2F = -1, return1ShootG1B2S = -1, return1ShootG1B2V = -1;
    public static double return1ShootG1B2GoalX = -1, return1ShootG1B2GoalY = -1;
    public static double toShoot4B1G2B1B2P = -1, toShoot4B1G2B1B2I = -1, toShoot4B1G2B1B2D = -1, toShoot4B1G2B1B2F = -1, toShoot4B1G2B1B2S = -1, toShoot4B1G2B1B2V = -1;
    public static double toShoot4B1G2B1B2GoalX = -1, toShoot4B1G2B1B2GoalY = -1;
    public static double toShoot5P = -1, toShoot5I = -1, toShoot5D = -1, toShoot5F = -1, toShoot5S = -1, toShoot5V = -1;
    public static double toShoot5GoalX = -1, toShoot5GoalY = -1;


    // ---- Hive tip check (Logitech C270 webcam, "Webcam 1"; the SDK has a built-in C270 calibration at 640x480) ----
    // How long the robot stops and looks for the hive's tags at a check spot (moves on sooner if it sees one)
    public static double tipCheckMs = 1000;
    // false = check 1 looks at the upper basket's tags, check 2 at the lower basket's. true = any tag on our hive counts
    public static boolean checkWholeHive = false;
    static final String WEBCAM_NAME = "Webcam 1";
    // Tag IDs per basket (same as AprilTagSeenWebcamOpMode)
    static final int[] RED_UPPER_TAGS = {30, 31, 32, 33};    // B
    static final int[] RED_LOWER_TAGS = {34, 35, 36, 37};    // A
    static final int[] BLUE_UPPER_TAGS = {42, 43, 44, 45};   // Y, right side (top spot, check 1)
    static final int[] BLUE_LOWER_TAGS = {38, 39, 40, 41};   // X, left side (bottom spot, check 2)

    final Alliance alliance;
    TipsNoTurretPaths paths;
    Robot robot;
    boolean intaking = false;

    VisionPortal portal;
    AprilTagProcessor aprilTag;
    boolean hive1Good = true;   // result of check 1 (true = tags seen)
    boolean hive2Good = true;   // result of check 2
    boolean tagSeenNow = false;
    String routeName = "checking...";
    String gainsInfo = "default";
    // Goal for the current spot (-1 = Shooter's default goal); set by shotSettings
    double goalX = -1, goalY = -1;

    public AutoNoTurret(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    public void init() {
        reset();
        robot = new Robot(hardwareMap, alliance);
        paths = new TipsNoTurretPaths(alliance);

        robot.pose(paths.start());
        robot.shooter.setGate(false);
        robot.intake.setDropDown(false);
        robot.intake.setPower(0);
        robot.flowermech.setFlowerArm(false);

        // Webcam: SDK 12 single-tag library (IDs 0-100, 3.25 in) so every tag keeps its own ID
        AprilTagLibrary.Builder lib = new AprilTagLibrary.Builder();
        for (int id = 0; id <= 100; id++) {
            lib.addTag(id, "Tag " + id, 3.25, DistanceUnit.INCH);
        }
        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(lib.build())
                .build();
        aprilTag.setDecimation(2);
        portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, WEBCAM_NAME))
                .setCameraResolution(new Size(640, 480))
                .addProcessor(aprilTag)
                .build();
    }

    // Scheduled on start, not init: Scheduler.schedule starts the first command immediately,
    // which turned the intake on during init
    @Override
    public void start() {
        schedule(
                sequential(
                        instant(() -> {
                            robot.pose(paths.start());
                            robot.intake.setIntakePower(idleFrontPower);
                        }),
                        shotSettings(1545, 0.43, 0.008, -1, 0.00002, startF, startS, startV, 65, 51, MIRROR, MIRROR), // 0.44, 1580

                        // Preloads: shoot all 4 from the start spot
                        shoot(),

                        // Garden (intake stays on the whole auto)
                        intakeOn(),
                        drive(paths.gardenIntake().with(Constants.foresightConfig.maxPathSpeed.at(gardenIntakeSpeed))),
                        shotSettings(1450, toShoot2Hood, 0.008, toShoot2I, 0.00001, toShoot2F, toShoot2S, toShoot2V, 59, toShoot2GoalY, MIRROR, MIRROR),
                        drive(paths.toShoot2()),
                        turnTo(paths.toShoot2Turned()),

                        // Hive check 1 (top spot, upper basket)
                        hiveCheck(1),

                        // ===== GOOD 1: shoot here, flower 1, preload, bottom spot =====
                        onlyIf(() -> hive1Good, sequential(
                                shoot(),
                                intakeOn(),
                                flowerDrive(paths.flower1IntakeG1G2G1B2()),
                                shotSettings(1460, toShoot2Hood, 0.0078, toShoot3I, 0.00001, toShoot3F, toShoot3S, toShoot3V, 59, toShoot3GoalY, MIRROR, MIRROR), //1450
                                flowerReturn(paths.toShoot3(), flower1ReturnDropCompletion),
                                shoot(),
                                intakeOn(),
                                drive(paths.preloadIntake(preloadSlowFromT, preloadEndSpeed)),
                                shotSettings(1500, 0.56, 0.008, toShoot4G1G2G1B2I, 0.00001, toShoot4G1G2G1B2F, toShoot4G1G2G1B2S, toShoot4G1G2G1B2V, 65, toShoot4G1G2G1B2GoalY, MIRROR, MIRROR),
                                drive(paths.toShoot4G1G2G1B2()),

                                // Hive check 2 (bottom spot, lower basket)
                                hiveCheck(2),

                                // G1G2: shoot here, then flower 2
                                onlyIf(() -> hive2Good, sequential(
                                        shoot(),
                                        intakeOn(),
                                        flowerDrive(paths.flower2IntakeG1G2())
                                )),
                                // G1B2: go back to the top spot to shoot, then flower 2
                                onlyIf(() -> !hive2Good, sequential(
                                        shotSettings(1480, return1ShootG1B2Hood, 0.008, return1ShootG1B2I, 0.00001, return1ShootG1B2F, return1ShootG1B2S, return1ShootG1B2V, 55, return1ShootG1B2GoalY, MIRROR, MIRROR), //change to 1460
                                        drive(paths.return1ShootG1B2()),
                                        turnTo(paths.return1ShootG1B2Turned()),
                                        shoot(),
                                        intakeOn(),
                                        flowerDrive(paths.flower2IntakeG1B2())
                                )),

                                shotSettings(1490, 0.52, 0.0075, toShoot5I, 0.00004, toShoot5F, toShoot5S, toShoot5V, 62, toShoot5GoalY, MIRROR, MIRROR),
                                flowerReturn(paths.toShoot5(), flower2ReturnDropCompletion),
                                shoot(),
                                intakeOn(),
                                drive(paths.parkG1G2G1B2B1G2())
                        )),

                        // ===== BAD 1: drive to the bottom spot and shoot there =====
                        onlyIf(() -> !hive1Good, sequential(
                                shotSettings(return1ShootB1G2B1B2Velo, return1ShootB1G2B1B2Hood, 0.008, return1ShootB1G2B1B2I, 0.00001, return1ShootB1G2B1B2F, return1ShootB1G2B1B2S, return1ShootB1G2B1B2V, 65, return1ShootB1G2B1B2GoalY, MIRROR, MIRROR),
                                drive(paths.return1ShootB1G2B1B2()),
                                turnTo(paths.return1ShootB1G2B1B2Turned()),
                                shoot(),
                                intakeOn(),
                                flowerDrive(paths.flower1IntakeB1G2B1B2()),
                                shotSettings(1440, 0.64, 0.008, toShoot3I, 0.00002, toShoot3F, toShoot3S, toShoot3V, 57, toShoot3GoalY, MIRROR, MIRROR),
                                flowerReturn(paths.toShoot3(), flower1ReturnDropCompletion),
                                shoot(),
                                intakeOn(),
                                drive(paths.preloadIntake(preloadSlowFromT, preloadEndSpeed)),
                                shotSettings(1440, toShoot4B1G2B1B2Hood, 0.008, toShoot4B1G2B1B2I, 0.00001, toShoot4B1G2B1B2F, toShoot4B1G2B1B2S, toShoot4B1G2B1B2V, toShoot4B1G2B1B2GoalX, toShoot4B1G2B1B2GoalY, MIRROR, MIRROR),
                                drive(paths.toShoot4B1G2B1B2()),
                                shoot(),
                                intakeOn(),
                                flowerDrive(paths.flower2IntakeB1G2B1B2()),
                                shotSettings(1460, 0.52, 0.008, toShoot5I, 0.00001, toShoot5F, toShoot5S, toShoot5V, toShoot5GoalX, toShoot5GoalY, MIRROR, MIRROR),
                                flowerReturn(paths.toShoot5(), flower2ReturnDropCompletion),

                                // Hive check 2 (bottom spot, lower basket)
                                hiveCheck(2),

                                // B1G2: shoot here and park
                                onlyIf(() -> hive2Good, sequential(
                                        shoot(),
                                        intakeOn(),
                                        drive(paths.parkG1G2G1B2B1G2())
                                )),
                                // B1B2: skip the trip to the top spot, park straight from the bottom spot
                                onlyIf(() -> !hive2Good, sequential(
                                        intakeOn(),
                                        drive(paths.parkG1G2G1B2B1G2())
                                ))
                        ))
                ),
                infinite(() -> {
                    robot.update();
                    // Turret always tracks the closest goal; flywheel velocity/hood are not set here
                    // Aims at this spot's goal (goalX / goalY), or Shooter's default goal where they are -1
                    Pose goal = aimGoal();
                    aimTurretAt(goal);
                    telemetry.addData("turret angle (deg)", robot.shooter.getAngleDistance(robot.pose(), goal)[0]);
                    telemetry.addData("goal", String.format("(%.1f, %.1f)", goal.x(), goal.y()));
                    String aimedSide = robot.shooter.getAimedGoalSide(robot.pose(), alliance);
                    telemetry.addData("aimed goal", aimedSide);
                    telemetry.addData("turret offset (deg)", turretOffsetDeg());
                    if (intaking)
                        robot.intake.setTransferPower(robot.intake.hasBack2() ? 0 : 1);

                    telemetry.addData("route", routeName);
                    telemetry.addData("hive tag seen now", tagSeenNow);
                    telemetry.addData("pose", robot.pose());
                    telemetry.addData("shooter target", robot.shooter.getTargetVelo());
                    telemetry.addData("shooter velocity", robot.shooter.getCurrentVelocity());
                    telemetry.addData("shooter gains", gainsInfo);
                    telemetry.update();
                })
        );
    }

    @Override
    public void init_loop() {
        robot.update();
        telemetry.addData("Camera", portal.getCameraState());
        telemetry.addData("upper basket tags seen", anySeen(1));
        telemetry.addData("lower basket tags seen", anySeen(2));
        telemetry.addData("pose", robot.pose());
        telemetry.addData("turret angle (deg)", robot.shooter.getAngleDistance(robot.pose(), alliance)[0]);
        telemetry.addData("shooter target", robot.shooter.getTargetVelo());
        telemetry.addData("shooter velocity", robot.shooter.getCurrentVelocity());
        telemetry.update();
    }

    CommandBuilder drive(Path path) {
        return follow(robot.follower, path).raceWith(waitMs(pathTimeoutMs));
    }

    // Lowers the flower arm first, waits for it to get down, then drives the flower path; moves on flowerArmDownMs after reaching the flower
    // instead of waiting for the path to finish (which can stall against the wall until the timeout)
    CommandBuilder flowerDrive(Path path) {
        return sequential(
                instant(() -> {
                    robot.flowermech.setFlowerArm(true);
                    robot.intake.setDropDownMid();
                }),
                waitMs(flowerArmSettleMs),
                instant(() -> robot.follower.follow(path.with(Constants.foresightConfig.maxPathSpeed.at(flowerIntakeSpeed)))),
                // Arm is down early; start the timer once the robot is at the flower so long paths still get the full time
                waitUntil(() -> robot.follower.completion() > flowerArriveCompletion)
                        .raceWith(waitMs(pathTimeoutMs)),
                waitMs(flowerArmDownMs)
        );
    }

    // Drives back from a flower, dropping the intake dropdown once the robot has started moving
    CommandBuilder flowerReturn(Path path, double dropCompletion) {
        return follow(robot.follower, path)
                .with(
                        waitUntil(() -> robot.follower.completion() > dropCompletion)
                                .then(instant(() -> robot.intake.setDropDown(true)))
                )
                .raceWith(waitMs(pathTimeoutMs));
    }

    // Turns in place to the target pose's heading (follower picks the shortest direction)
    CommandBuilder turnTo(Pose target) {
        return sequential(
                instant(() -> robot.follower.hold(target)),
                waitUntil(() -> {
                    double error = Math.toDegrees(robot.pose().heading() - target.heading());
                    error = ((error % 360) + 540) % 360 - 180;
                    return Math.abs(error) < turnToleranceDeg;
                }).raceWith(waitMs(turnTimeoutMs))
        );
    }

    // Sets the flywheel target and hood for the next shot; placed right before the drive to that spot
    // Uses the default gains
    CommandBuilder shotSettings(double velo, double hood) {
        return shotSettings(velo, hood, -1, -1, -1, -1, -1, -1, -1, -1, MIRROR, MIRROR);
    }

    // Same, plus flywheel gains for this spot. Any gain below 0 (-1) falls back to its default
    // (needs Shooter.setGains(p, i, d, f, s, v), see STEPS.md)
    // gx / gy = goal to aim the turret at from this spot ON RED; below 0 (-1) = Shooter's default goal for that value
    // blueGx / blueGy = same goal ON BLUE. MIRROR = use the red one mirrored (x -> 144 - x, y stays the same);
    // put a number there to set blue's goal yourself (-1 = Shooter's default blue goal)
    CommandBuilder shotSettings(double velo, double hood, double p, double i, double d, double f, double s, double v,
                                double gx, double gy, double blueGx, double blueGy) {
        return instant(() -> {
            if (alliance == Alliance.BLUE) {
                goalX = blueGx != MIRROR ? blueGx : (gx >= 0 ? 144 - gx : -1);
                goalY = blueGy != MIRROR ? blueGy : gy;
            } else {
                goalX = gx;
                goalY = gy;
            }
            double useP = p >= 0 ? p : Shooter.kP;
            double useI = i >= 0 ? i : defaultI;
            double useD = d >= 0 ? d : defaultD;
            double useF = f >= 0 ? f : defaultF;
            double useS = s >= 0 ? s : Shooter.kS;
            double useV = v >= 0 ? v : Shooter.kV;
            robot.shooter.setGains(useP, useI, useD, useF, useS, useV);
            robot.shooter.setTargetVelocity(velo);
            robot.shooter.setHood(hood);
            gainsInfo = "P " + useP + ", I " + useI + ", D " + useD + ", F " + useF + ", S " + useS + ", V " + useV;
        });
    }

    // Goal the turret aims at: goalX / goalY, or Shooter's default (closest) goal for any value below 0
    Pose aimGoal() {
        Pose def = robot.shooter.getClosestGoal(robot.pose(), alliance);
        return new Pose(goalX >= 0 ? goalX : def.x(), goalY >= 0 ? goalY : def.y());
    }

    // Same as Shooter.aimTurretWithGoalOffsets, but aims at the given goal (uses only Shooter's public methods)
    void aimTurretAt(Pose goal) {
        double angle = robot.shooter.getAngleDistance(robot.pose(), goal)[0];
        angle += turretOffsetDeg();
        robot.shooter.setTurretPos(Range.clip(robot.shooter.convertAngletoPos(angle),
                Shooter.turretLowerBound, Shooter.turretUpperBound));
    }

    // Offset for the goal being aimed at. left/rightGoalTurretOffsetDeg are named by RED's goals
    // (red Left = upper goal, red Right = lower goal). Blue's goals are mirrored, so blue's "Left" goal
    // is the lower one: it gets the red Right offset, and blue's "Right" (upper) gets the red Left offset.
    double turretOffsetDeg() {
        boolean left = robot.shooter.getAimedGoalSide(robot.pose(), alliance).equals("Left");
        if (alliance == Alliance.BLUE) left = !left;
        return left ? leftGoalTurretOffsetDeg : rightGoalTurretOffsetDeg;
    }

    CommandBuilder intakeOn() {
        return instant(() -> {
            robot.flowermech.setFlowerArm(false);
            robot.shooter.setGate(false);
            robot.intake.setDropDown(true);
            robot.intake.setIntakePower(1);
            intaking = true;
        });
    }

    CommandBuilder hold() {
        return instant(() -> {
            intaking = false;
            robot.flowermech.setFlowerArm(false);
            robot.shooter.setGate(false);
            robot.intake.setDropDown(false);
            robot.intake.setIntakePower(idleFrontPower);
            robot.intake.setTransferPower(0);
        });
    }

    // Turret is already tracking; wait for spin-up, then same order as tele: open gate, then feed everything through
    CommandBuilder shoot() {
        return sequential(
                waitUntil(() -> Math.abs(robot.shooter.getTargetVelo() - robot.shooter.getCurrentVelocity()) < velocityTolerance)
                        .raceWith(waitMs(spinUpTimeoutMs)),
                instant(() -> {
                    intaking = false;
                    robot.flowermech.setFlowerArm(false);
                    robot.intake.setDropDown(true);
                    robot.intake.setIntakePower(idleFrontPower);
                    robot.intake.setTransferPower(0);
                    robot.shooter.setGate(true);
                }),
                waitMs(gateOpenMs),
                instant(() -> robot.intake.setPower(shootFeedPower)),
                waitMs(shootMs),
                instant(() -> {
                    robot.intake.setIntakePower(idleFrontPower);
                    robot.intake.setTransferPower(0);
                    robot.shooter.setGate(false);
                })
        );
    }

    CommandBuilder stopAll() {
        return instant(() -> {
            intaking = false;
            robot.flowermech.setFlowerArm(false);
            robot.shooter.setGate(false);
            robot.intake.setDropDown(false);
            robot.intake.setIntakePower(idleFrontPower);
            robot.intake.setTransferPower(0);
        });
    }

    // ---- Hive tip check ----

    // Looks for the hive's tags for up to tipCheckMs. Seen at any moment = good, never seen = bad (tipped)
    CommandBuilder hiveCheck(int check) {
        return sequential(
                instant(() -> tagSeenNow = false),
                waitUntil(() -> {
                    tagSeenNow = anySeen(check);
                    return tagSeenNow;
                }).raceWith(waitMs(tipCheckMs)),
                instant(() -> {
                    if (check == 1) hive1Good = tagSeenNow;
                    else hive2Good = tagSeenNow;
                    routeName = (hive1Good ? "G1" : "B1") + (check == 2 ? (hive2Good ? "G2" : "B2") : "");
                })
        );
    }

    // Runs cmd only if cond is true when this step is reached; otherwise skips it without starting it
    CommandBuilder onlyIf(BooleanSupplier cond, CommandBuilder cmd) {
        return waitUntil(() -> !cond.getAsBoolean())
                .raceWith(sequential(waitUntil(() -> cond.getAsBoolean()), cmd));
    }

    // True if the webcam sees any of the tags for this check (1 = upper basket, 2 = lower basket)
    boolean anySeen(int check) {
        boolean red = alliance != Alliance.BLUE;
        int[] upper = red ? RED_UPPER_TAGS : BLUE_UPPER_TAGS;
        int[] lower = red ? RED_LOWER_TAGS : BLUE_LOWER_TAGS;
        for (AprilTagDetection d : aprilTag.getDetections()) {
            // SDK 12: only a single-tag detection has an id
            if (!(d instanceof AprilTagSingleDetection)) continue;
            int id = ((AprilTagSingleDetection) d).id;
            if ((checkWholeHive || check == 1) && contains(upper, id)) return true;
            if ((checkWholeHive || check == 2) && contains(lower, id)) return true;
        }
        return false;
    }

    static boolean contains(int[] ids, int id) {
        for (int i : ids) if (i == id) return true;
        return false;
    }

    @Override
    public void stop() {
        robot.saveEnd();
        if (portal != null) portal.close();
        super.stop();
    }
}
