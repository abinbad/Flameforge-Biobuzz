package org.firstinspires.ftc.teamcode.RRAutos;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.skeletonarmy.marrow.prompts.OptionPrompt;
import com.skeletonarmy.marrow.prompts.Prompter;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Launcher;
import org.firstinspires.ftc.teamcode.tuning.RobotGeometry;
import org.firstinspires.ftc.teamcode.tuning.TankDrive;

@Autonomous(name = "Main Auto (Prompter)")
public class MainAuto extends LinearOpMode {

    // ------------------------------------------------------------------
    // The allowed answers for each question
    // ------------------------------------------------------------------
    enum Alliance { RED, BLUE }

    enum Route {
        TWO_SHOT("2 Shot Auto"),
        HIVE_DOWN_PARK("Hive Down Park"),
        SIMPLE_PARK("Simple Park"),
        HIVE_DOWN_SHOOT_PARK("Hive Down Shoot and Park");

        private final String label;
        Route(String label) { this.label = label; }

        @Override
        public String toString() { return label; }   // this is the text the Driver Hub shows
    }

    enum Park { LEFT, RIGHT }

    // ------------------------------------------------------------------
    // Fields: visible to every method in this class
    // ------------------------------------------------------------------
    private Action autoAction;     // the finished path; stays null until the prompts are done
    private Launcher launcher;
    private Intake intake;

    // ------------------------------------------------------------------
    // The OpMode itself
    // ------------------------------------------------------------------
    @Override
    public void runOpMode() throws InterruptedException {

        launcher = new Launcher(hardwareMap);
        intake = new Intake(hardwareMap);

        Prompter prompter = new Prompter(telemetry, gamepad1, gamepad2);

        // Question 1: alliance, Question 2: route, Question 3: park
        prompter.prompt("alliance", new OptionPrompt<>("Select Alliance", Alliance.RED, Alliance.BLUE))
                    .label("Alliance")
                .prompt("route", new OptionPrompt<>("Select Auto", Route.values()))
                    .label("Auto")
                .prompt("park", new OptionPrompt<>("Select Park", Park.LEFT, Park.RIGHT))
                    .label("Park")
                .showSummary()

                // Runs once, after every answer is confirmed
                .onComplete(() -> {
                    Alliance alliance = prompter.get("alliance");
                    Route route = prompter.get("route");
                    Park park = prompter.get("park");

                    // The start pose depends on the alliance and route, so the drive is made here
                    Pose2d begin = RobotGeometry.pivotFromCenter(centerStartPose(alliance, route));
                    TankDrive drive = new TankDrive(hardwareMap, begin);

                    // Pick the right one of the 16 paths and save it
                    autoAction = buildAuto(drive, begin, alliance, route, park);
                });

        // During init: keep running Prompter so it can show questions and read the gamepad
        while (!isStarted() && !isStopRequested()) {
            prompter.run();
        }
        if (isStopRequested()) return;

        // START was pressed: run the saved path
        if (autoAction != null) {
            Actions.runBlocking(autoAction);
        } else {
            telemetry.addLine("Prompts were not finished, so nothing ran!");
            telemetry.update();
        }
    }

    // ------------------------------------------------------------------
    // Start pose (center of the robot) for each alliance + route
    // ------------------------------------------------------------------
    private Pose2d centerStartPose(Alliance alliance, Route route) {
        boolean hiveDown = (route == Route.HIVE_DOWN_PARK || route == Route.HIVE_DOWN_SHOOT_PARK);

        if (alliance == Alliance.RED) {
            if (hiveDown) return new Pose2d(-61, -12, Math.toRadians(180));
            else          return new Pose2d(61, -12, Math.toRadians(0));
        } else {
            if (hiveDown) return new Pose2d(61, 12, Math.toRadians(0));
            else          return new Pose2d(-61, 12, Math.toRadians(180));
        }
    }

    // ------------------------------------------------------------------
    // Chooses which of the 8 methods below to use (each one handles LEFT and RIGHT)
    // ------------------------------------------------------------------
    private Action buildAuto(TankDrive drive, Pose2d begin, Alliance alliance, Route route, Park park) {
        if (alliance == Alliance.RED) {
            if (route == Route.TWO_SHOT)            return red2Shot(drive, begin, park);
            if (route == Route.HIVE_DOWN_PARK)      return redHiveDownPark(drive, begin, park);
            if (route == Route.SIMPLE_PARK)         return redSimplePark(drive, begin, park);
            return redHiveDownShootPark(drive, begin, park);
        } else {
            if (route == Route.TWO_SHOT)            return blue2Shot(drive, begin, park);
            if (route == Route.HIVE_DOWN_PARK)      return blueHiveDownPark(drive, begin, park);
            if (route == Route.SIMPLE_PARK)         return blueSimplePark(drive, begin, park);
            return blueHiveDownShootPark(drive, begin, park);
        }
    }

    // ==================================================================
    //                              RED
    // ==================================================================

    // RED 2 SHOT: the original path has no park, so a park move was added at the end
    private Action red2Shot(TankDrive drive, Pose2d begin, Park park) {
        TrajectoryActionBuilder b = drive.actionBuilder(begin)
                .stopAndAdd(launcher.close_fire())
                .lineToX(48)
                .turnTo(Math.toRadians(270))
                .stopAndAdd(intake.startIntake())
                .splineTo(new Vector2d(60, -43), Math.toRadians(270))
                .lineToY(-63)
                .waitSeconds(3)
                .setReversed(true).splineTo(new Vector2d(44, -44), Math.toRadians(150))
                .stopAndAdd(intake.stopIntake())
//                .setReversed(false).splineTo(new Vector2d(50, -48), Math.toRadians(320))
                .setReversed(true).splineTo(new Vector2d(0, -34), Math.toRadians(180))
                .splineTo(new Vector2d(-30, -34), Math.toRadians(180))
                .splineTo(new Vector2d(-46, -56), Math.toRadians(230))
                .turn(Math.toRadians(180))
                .stopAndAdd(launcher.close_fire());

        if (park == Park.LEFT) {
            b = b.setReversed(false).splineTo(new Vector2d(-48, -59), Math.toRadians(236));
        } else {
            b = b.turnTo(Math.toRadians(352))
                 .setReversed(false).splineTo(new Vector2d(-24, -59), Math.toRadians(352));
        }
        return b.build();
    }

    // RED HIVE DOWN PARK: original = LEFT (-48,-59)
    private Action redHiveDownPark(TankDrive drive, Pose2d begin, Park park) {
        TrajectoryActionBuilder b = drive.actionBuilder(begin);

        if (park == Park.LEFT) {
            b = b.setReversed(true).splineTo(new Vector2d(-48, -59), Math.toRadians(270));
        } else {
            b = b.setReversed(true).splineTo(new Vector2d(-46,-36), Math.toRadians(270)).splineTo(new Vector2d(-24, -59), Math.toRadians(270));
        }
        return b.build();
    }

    // RED SIMPLE PARK: original = RIGHT (-24,-59)
    private Action redSimplePark(TankDrive drive, Pose2d begin, Park park) {
        TrajectoryActionBuilder b = drive.actionBuilder(begin)
                .stopAndAdd(launcher.close_fire())
                .setReversed(true).splineTo(new Vector2d(24, -36), Math.toRadians(180))
                .setReversed(true).splineTo(new Vector2d(0, -36), Math.toRadians(180));

        if (park == Park.LEFT) {
            b = b.setReversed(true).splineTo(new Vector2d(-48, -59), Math.toRadians(270));
        } else {
            b = b.setReversed(true).splineTo(new Vector2d(-24, -59), Math.toRadians(270));
        }
        return b.build();
    }

    // RED HIVE DOWN SHOOT AND PARK: original = LEFT (-48,-59)
    private Action redHiveDownShootPark(TankDrive drive, Pose2d begin, Park park) {
        TrajectoryActionBuilder b = drive.actionBuilder(begin)
                .waitSeconds(15)
                .stopAndAdd(launcher.close_fire());

        if (park == Park.LEFT) {
            b = b.setReversed(true).splineTo(new Vector2d(-48, -59), Math.toRadians(270));
        } else {
            b = b.setReversed(true).splineTo(new Vector2d(-46,-36), Math.toRadians(270)).splineTo(new Vector2d(-24, -59), Math.toRadians(270));
        }
        return b.build();
    }

    // ==================================================================
    //   BLUE  (red with every x and y times -1, and every angle + 180 degrees)
    // ==================================================================

    // BLUE 2 SHOT
    private Action blue2Shot(TankDrive drive, Pose2d begin, Park park) {
        TrajectoryActionBuilder b = drive.actionBuilder(begin)
                .stopAndAdd(launcher.close_fire())
                .lineToX(-48)
                .turnTo(Math.toRadians(90))
                .stopAndAdd(intake.startIntake())
                .splineTo(new Vector2d(-60, 43), Math.toRadians(90))
                .lineToY(63)
                .waitSeconds(3)
                .setReversed(true).splineTo(new Vector2d(-44, 44), Math.toRadians(330))
                .stopAndAdd(intake.stopIntake())
//                .setReversed(false).splineTo(new Vector2d(-50, 48), Math.toRadians(140))
                .setReversed(true).splineTo(new Vector2d(0, 34), Math.toRadians(0))
                .splineTo(new Vector2d(30, 34), Math.toRadians(0))
                .splineTo(new Vector2d(46, 56), Math.toRadians(50))
                .turn(Math.toRadians(180))     // relative turn: unchanged by the field flip
                .stopAndAdd(launcher.close_fire());

        if (park == Park.LEFT) {
            b = b.setReversed(false).splineTo(new Vector2d(48, 59), Math.toRadians(56));
        } else {
            b = b.turnTo(Math.toRadians(172))
                 .setReversed(false).splineTo(new Vector2d(24, 59), Math.toRadians(172));
        }
        return b.build();
    }

    // BLUE HIVE DOWN PARK
    private Action blueHiveDownPark(TankDrive drive, Pose2d begin, Park park) {
        TrajectoryActionBuilder b = drive.actionBuilder(begin);

        if (park == Park.LEFT) {
            b = b.setReversed(true).splineTo(new Vector2d(48, 59), Math.toRadians(90));
        } else {
            b = b.setReversed(true).splineTo(new Vector2d(46,36), Math.toRadians(90)).splineTo(new Vector2d(24, 59), Math.toRadians(90));
        }
        return b.build();
    }

    // BLUE SIMPLE PARK
    private Action blueSimplePark(TankDrive drive, Pose2d begin, Park park) {
        TrajectoryActionBuilder b = drive.actionBuilder(begin)
                .stopAndAdd(launcher.close_fire())
                .setReversed(true).splineTo(new Vector2d(-24, 36), Math.toRadians(0))
                .setReversed(true).splineTo(new Vector2d(0, 36), Math.toRadians(0));

        if (park == Park.LEFT) {
            b = b.setReversed(true).splineTo(new Vector2d(48, 59), Math.toRadians(90));
        } else {
            b = b.setReversed(true).splineTo(new Vector2d(24, 59), Math.toRadians(90));
        }
        return b.build();
    }

    // BLUE HIVE DOWN SHOOT AND PARK
    private Action blueHiveDownShootPark(TankDrive drive, Pose2d begin, Park park) {
        TrajectoryActionBuilder b = drive.actionBuilder(begin)
                .waitSeconds(15)
                .stopAndAdd(launcher.close_fire());

        if (park == Park.LEFT) {
            b = b.setReversed(true).splineTo(new Vector2d(48, 59), Math.toRadians(90));
        } else {
            b = b.setReversed(true).splineTo(new Vector2d(46,36), Math.toRadians(90)).splineTo(new Vector2d(24, 59), Math.toRadians(90));
        }
        return b.build();
    }
}