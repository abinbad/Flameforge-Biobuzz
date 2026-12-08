package org.firstinspires.ftc.teamcode.RRAutos.Red;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.tuning.RobotGeometry;
import org.firstinspires.ftc.teamcode.tuning.TankDrive;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Launcher;

@Disabled
@Autonomous (name = "Red: 2 Shot Auto")
public class Red2Tip extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {


        Pose2d beginPose = RobotGeometry.pivotFromCenter(new Pose2d(61, -12, Math.toRadians(0)));

        TankDrive drive = new TankDrive(hardwareMap, beginPose);

        Launcher shoot = new Launcher(hardwareMap);
        Intake intake = new Intake(hardwareMap);

        waitForStart();

        Action path = drive.actionBuilder(beginPose)
                 .stopAndAdd(shoot.close_fire())
                .lineToX(48)
                .turnTo(Math.toRadians(270))
                .stopAndAdd(intake.startIntake())
                .splineTo(new Vector2d(60,-43), Math.toRadians(270))
                .lineToY(-63)
                .waitSeconds(3)
//                         .lineToY(-60) .lineToY(-63) .waitSeconds(3)
                .setReversed(true).splineTo(new Vector2d(44,-44), Math.toRadians(150))
                .stopAndAdd(intake.stopIntake())
                .setReversed(false).splineTo(new Vector2d(50, -48), Math.toRadians(320))
                .setReversed(true).splineTo(new Vector2d(0,-34), Math.toRadians(180))
                .splineTo(new Vector2d(-30,-34), Math.toRadians(180))
                .splineTo(new Vector2d(-46, -56), Math.toRadians(230))
                .turn(Math.toRadians(180))
                 .stopAndAdd(shoot.close_fire())
                .build();

        Actions.runBlocking(new SequentialAction(path));

    }

}
