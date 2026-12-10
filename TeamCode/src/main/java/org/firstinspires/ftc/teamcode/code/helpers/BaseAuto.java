package org.firstinspires.ftc.teamcode.code.helpers;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.code.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.system.FollowerOdometryModule;
import org.firstinspires.ftc.teamcode.system.PathPlanRunner;
import org.firstinspires.ftc.teamcode.system.PathRoute;
import org.firstinspires.ftc.teamcode.system.PathServer;
import org.firstinspires.ftc.teamcode.system.PedroPathBuilder;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.io.Reader;
import java.util.List;

// Base autonomous: follows a Path Planner route with Pedro Pathing (Follower from pedro/Constants)
// and runs the robot-specific tags as Ivy commands. Subclasses either point jsonFilename at an asset
// (readJson = true) or, like PathPlanner, hand in the route uploaded to PathServer.
//
// Like TeleOp, the turrets always point at the CELL and the flywheels and hoods are always set by the
// ShotTable for where each turret is, so the robot doesn't have to face anywhere to shoot.
//
// Tags:
//   velocity, pause, timeout   built into PathPlanRunner / PedroPathBuilder
//   intake                     > 0 runs intake + transfer in, < 0 reverses, 0 stops
//   flower                     > 0 up (open), 0 down (closed) to pick up from a FLOWER ("FLOWER:", not on the robot yet)
//   shoot                      stop at the node and shoot for <value> seconds (turning only if the CELL is
//                              behind the robot, out of the turrets' reach)
//   startShoot / endShoot      shoot while moving between the two tags
// Shooting uses the same rule as TeleOp: the blocker opens and the intake feeds only while ready (both turrets
// on the CELL, both flywheel speeds and both hood angles right for where each turret is).
@Config
public abstract class BaseAuto extends OpMode implements PathPlanRunner.TagHandler {
    // Where the robot was when Auto ended, so TeleOp starts from there instead of a guessed pose
    public static Pose2D lastPose = null;

    public static double shootHeadingRetargetDeg = 0.5;

    protected Reader jsonReader;
    protected boolean readJson;
    protected String jsonFilename;
    public double shooterDelay = 0.0;
    public String alliance;

    protected Follower follower;
    protected FollowerOdometryModule odometry;
    protected RobotHardware robot;
    protected AutoAimer autoAimer;
    // LIMELIGHT: protected BallCounter ballCounter;

    // The route to run. PathPlanner sets this from PathServer before calling start(); asset based
    // autos fill it in start() from jsonFilename.
    protected PathRoute route;
    protected List<PedroPathBuilder.Chunk> chunks;
    private Command routeCommand;
    private Command shootOnMoveService;

    private boolean isShooting;
    private double intakePower = 0;   // what the intake tag last asked for, restored after shooting

    // Reads a route from jsonReader (planner export, version 1 or 2).
    public void parseJsonFromString() throws IOException, JSONException {
        BufferedReader br = new BufferedReader(jsonReader);
        StringBuilder sb = new StringBuilder();
        String line;
        while ((line = br.readLine()) != null) sb.append(line);
        br.close();
        route = PathRoute.fromJson(new JSONObject(sb.toString()));
        alliance = route.alliance;
    }

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        PathPlanRunner.publishRobotLimits(follower);   // lets the planner preview timing with real limits
        odometry = new FollowerOdometryModule(follower);

        robot = new RobotHardware(hardwareMap);
        autoAimer = new AutoAimer(robot, odometry::getPosition, false);
        // LIMELIGHT: ballCounter = new BallCounter(robot);
        // LIMELIGHT: BallCounter.reset();
        // The turrets must be pointed straight forward at init
        robot.zeroTurrets();
    }

    @Override
    public void init_loop() {
        follower.update();
    }

    @Override
    public void start() {
        if (readJson) {
            try {
                if (jsonFilename != null && !jsonFilename.isEmpty()) {
                    InputStream is = hardwareMap.appContext.getAssets().open(jsonFilename);
                    jsonReader = new InputStreamReader(is);
                }
                parseJsonFromString();
            } catch (IOException | JSONException e) {
                throw new RuntimeException(e);
            }
        }
        if (route == null) route = PathRoute.empty();
        if (alliance == null) alliance = route.alliance;
        autoAimer.setRed("red".equals(alliance));

        follower.setPose(PedroPathBuilder.toPose(route.start));

        PedroPathBuilder.Options options = new PedroPathBuilder.Options();
        options.policy = (segmentIndex, segment, tags) -> {
            if (PedroPathBuilder.hasTag(tags, "pause")) return true;
            for (PathServer.Tag t : tags) if ("shoot".equals(t.name) && t.value > 0) return true;
            return false;
        };

        chunks = PedroPathBuilder.build(route, options);
        routeCommand = PathPlanRunner.build(follower, chunks, this);

        // Runs for the whole auto and shoots whenever startShoot turned shooting on.
        shootOnMoveService = Command.build()
                .setExecute(() -> { if (isShooting) shootLoop(0); })
                .setDone(() -> false);

        robot.blocker.close();
        Scheduler.schedule(routeCommand, shootOnMoveService);
    }

    @Override
    public void loop() {
        follower.update();
        // Before the commands, so shooting checks targets set for where the robot is now
        autoAimer.aim(0, 0);
        Scheduler.execute();
        // LIMELIGHT: ballCounter.update();

        Pose2D pos = odometry.getPosition();
        telemetry.addData("Pose", "%.1f, %.1f, %.1f", pos.getX(DistanceUnit.INCH),
                pos.getY(DistanceUnit.INCH), pos.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Following", follower.following());
        telemetry.addData("Sub-path", follower.pathIndex());
        telemetry.addData("Route done", routeCommand != null && !routeCommand.isScheduled());
        telemetry.addData("Target side", autoAimer.getActiveSide().name);
        telemetry.addData("Ready to shoot", robot.shootersReady());
        // LIMELIGHT: ballCounter.addTelemetry(telemetry);
        robot.pollenTurret.addTelemetry(telemetry, "Pollen");
        // NECTAR: robot.nectarTurret.addTelemetry(telemetry, "Nectar");
        robot.pollen.addTelemetry(telemetry, "Pollen");
        // NECTAR: robot.nectar.addTelemetry(telemetry, "Nectar");
        telemetry.update();
    }

    @Override
    public void stop() {
        lastPose = odometry.getPosition();
        Scheduler.reset();
        if (follower != null) follower.stop();
    }

    // ---- shooting helpers -----------------------------------------------------------------

    // One loop of shooting, same rule as TeleOp: open the blocker and feed (after the delay) only while
    // ready. The turrets, flywheels and hoods were already aimed this loop.
    private void shootLoop(double delayLeft) {
        boolean ready = robot.shootersReady();
        if (ready) {
            robot.blocker.open();
        } else {
            robot.blocker.close();
        }
        if (ready && delayLeft <= 0) {
            robot.intake.in();
        } else {
            robot.intake.stop();
        }
    }

    private void setIntake(double power) {
        intakePower = power;
        if (power > 0) robot.intake.in();
        else if (power < 0) robot.intake.reverse();
        else robot.intake.stop();
    }

    // ---- tags ------------------------------------------------------------------------------

    @Override
    public Command commandFor(String name, double value) {
        return commandFor(new PathServer.Tag(name, value, -1), null);
    }

    @Override
    public Command commandFor(PathServer.Tag tag, PathPlanRunner.TagContext ctx) {
        switch (tag.name) {
            case "intake":
                return Commands.instant(() -> setIntake(tag.value));

            // FLOWER: case "flower":
            // FLOWER:     return Commands.instant(() -> {
            // FLOWER:         if (tag.value > 0) robot.flower.open();
            // FLOWER:         else robot.flower.close();
            // FLOWER:     });

            case "shoot":
                if (tag.value <= 0) return null;
                return shoot(tag.value, ctx);

            case "startShoot":
                return Commands.instant(() -> isShooting = true);

            case "endShoot":
                return Commands.instant(() -> {
                    isShooting = false;
                    robot.blocker.close();
                    setIntake(intakePower);
                });

            default:
                return null;
        }
    }

    // Stopped shooting sequence: hold the node (turned only if the turrets can't reach the CELL from its
    // heading), feed once ready, and close again after <seconds>.
    private Command shoot(double seconds, PathPlanRunner.TagContext ctx) {
        final ElapsedTime timer = new ElapsedTime();
        final Pose[] holdPose = new Pose[1];
        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    holdPose[0] = ctx != null ? ctx.chunk.startPose : follower.pose();
                })
                .setExecute(() -> {
                    shootLoop(shooterDelay - timer.seconds());
                    double currentDeg = Math.toDegrees(holdPose[0].heading());
                    double wantedDeg = autoAimer.getShootingHeading(currentDeg);
                    if (Math.abs(normalize(wantedDeg - currentDeg)) > shootHeadingRetargetDeg) {
                        holdPose[0] = holdPose[0].withHeading(Math.toRadians(wantedDeg));
                        follower.hold(holdPose[0]);
                    }
                })
                .setDone(() -> timer.seconds() >= seconds)
                .setEnd(end -> {
                    robot.blocker.close();
                    setIntake(intakePower);
                });
    }

    private static double normalize(double degrees) {
        double a = degrees;
        while (a > 180) a -= 360;
        while (a <= -180) a += 360;
        return a;
    }
}
