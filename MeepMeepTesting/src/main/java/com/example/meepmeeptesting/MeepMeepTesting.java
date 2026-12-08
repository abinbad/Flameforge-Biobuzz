package com.example.meepmeeptesting;

import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeBlueLight;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeRedLight;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.DriveTrainType;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

import javax.imageio.ImageIO;
import java.awt.Image;
import java.io.IOException;
import java.io.InputStream;

public class MeepMeepTesting {
    public static void main(String[] args) throws IOException {
        MeepMeep meepMeep = new MeepMeep(800);

        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                .setConstraints(45, 70, 1.5*Math.PI, 1.5*Math.PI, 15)
                .setColorScheme(new ColorSchemeBlueLight())
                .setDimensions(16.75, 18)
                .setDriveTrainType(DriveTrainType.TANK)
                .build();


         myBot.runAction(myBot.getDrive().actionBuilder(new Pose2d(61, 12, Math.toRadians(0)))
//                 .stopAndAdd(launcher.close_fire())
                 .lineToX(48)
                 .turnTo(Math.toRadians(270))
//                 .stopAndAdd(intake.startIntake())
                 .splineTo(new Vector2d(60, -43), Math.toRadians(270))
                 .lineToY(-63)
                 .waitSeconds(3)
                 .setReversed(true).splineTo(new Vector2d(44, -44), Math.toRadians(150))
//                 .stopAndAdd(intake.stopIntake())
                .setReversed(false).splineTo(new Vector2d(50, -48), Math.toRadians(320))
                 .setReversed(true).splineTo(new Vector2d(0, -34), Math.toRadians(180))
                 .splineTo(new Vector2d(-30, -34), Math.toRadians(180))
                 .splineTo(new Vector2d(-44, -54), Math.toRadians(230))
                 .turn(Math.toRadians(180))
//                 .stopAndAdd(launcher.close_fire());
                         .build()
         );

         RoadRunnerBotEntity bot2 = new DefaultBotBuilder(meepMeep)
                 .setConstraints(60, 60, Math.toRadians(180), Math.toRadians(180), 15)
                 .setColorScheme(new ColorSchemeRedLight())
                 .build();

        bot2.runAction(bot2.getDrive().actionBuilder(new Pose2d(62, -12, 0))
                .setReversed(true).splineTo(new Vector2d(24, -36), Math.toRadians(180))
                .setReversed(true).splineTo(new Vector2d(-0, -36), Math.toRadians(180))
                .setReversed(true).splineTo(new Vector2d(-48, -59), Math.toRadians(270))
                .build()
        );

        Image img;
        try (InputStream in = MeepMeepTesting.class.getResourceAsStream("/Juice-BIOBUZZ-Dark.png")) {
            if (in == null) {
                throw new IOException("Image not found on classpath.");
            }
            img = ImageIO.read(in);
            if (img == null) {
                throw new IOException("Found the file but no ImageIO reader could decode it.");
            }
        }

        meepMeep.setBackground(img)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot)
                .addEntity(bot2)
                .start();
    }
}