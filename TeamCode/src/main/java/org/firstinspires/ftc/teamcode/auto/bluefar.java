package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.HardwareClasses.testHardware;
import org.firstinspires.ftc.teamcode.roadrunner.MecanumDrive;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name="bluefar", group="BlueSide")
public class bluefar extends LinearOpMode {

    private final testHardware robot = new testHardware();
    private ElapsedTime runtime = new ElapsedTime();

    public void runOpMode() throws InterruptedException {
        Pose2d initialPose = new Pose2d(-63, -51, Math.toRadians(45));
        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);
        robot.init(hardwareMap);
        Vector2d firstRowStartPos = new Vector2d(-15, -40);
        Vector2d firstRowEndPos = new Vector2d(-15,-56);
        waitForStart();
        Vector2d releasePos = new Vector2d(-23,-23);

        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());

        if (!isStopRequested() && opModeIsActive()) {
            TrajectoryActionBuilder action2 = drive.actionBuilder(initialPose)
                    .strafeToConstantHeading(releasePos);
            TrajectoryActionBuilder action3 = action2.endTrajectory().fresh()
                    .strafeToLinearHeading(firstRowStartPos, Math.toRadians(-1 * 90));
            TrajectoryActionBuilder action4 = action3.endTrajectory().fresh()
                    .strafeToConstantHeading(firstRowEndPos, drive.slowVelConstraint, drive.slowAccelConstraint);
            TrajectoryActionBuilder action5 = action4.endTrajectory().fresh()
                            .strafeToLinearHeading(releasePos, Math.toRadians(45));
            Actions.runBlocking(action2.build());
            sleep(200);
            robot.outtakeLeft.setPower(0.85);
            robot.outtakeRight.setPower(0.85);
            robot.barrier.setPosition(-0.2);
            sleep(1000);
            robot.roller.setPower(0.85);
            sleep(3000);
            robot.outtakeRight.setPower(0);
            robot.outtakeLeft.setPower(0);
            robot.barrier.setPosition(0.4);
            Actions.runBlocking(action3.build());
            sleep(500);
            Actions.runBlocking(action4.build());
            sleep(500);
            Actions.runBlocking(action5.build());
            sleep(200);
            robot.roller.setPower(0);
            robot.barrier.setPosition(-0.2);
            robot.outtakeLeft.setPower(0.85);
            robot.outtakeRight.setPower(0.85);
            sleep(2000);
            robot.roller.setPower(0.85);
            sleep(3000);
            robot.outtakeRight.setPower(0);
            robot.outtakeLeft.setPower(0);
        }
    }
}


//MEEP MEEP
//This is the associated MeepMeep with the above code. To run it, switch over to the "MeepMeepTesting"
//branch and run "myClass".
//Vector2d basketPos = new Vector2d(-56, -56);
//        Vector2d releasePos = new Vector2d(-58,-58);
//        Vector2d firstPiecePos = new Vector2d(-48.5,-33.25);
//        Vector2d secondPiecePos = new Vector2d(-57,-33.25);
////        Vector2d thirdPiecePos = new Vector2d()
//        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
//                // Set bot constraints: maxVel, maxAccel, maxAngVel, maxAngAccel, track width
//                .setColorScheme(new ColorSchemeRedLight())
//                .setConstraints(60, 60, Math.toRadians(180), Math.toRadians(180), 15)
//                .setDimensions(17.5, 14.5)
//                .setStartPose(new Pose2d(-34, -63, Math.toRadians(90)))
//                .build();
//        myBot.runAction(myBot.getDrive().actionBuilder(new Pose2d(-34, -63, Math.toRadians(90)))
//                .strafeTo(basketPos)
//                .waitSeconds(1)
//                .turn(Math.toRadians(-45))
//                .waitSeconds(1)
//                .strafeTo(releasePos)
//                .waitSeconds(1)
//                //release preload
//                .strafeTo(basketPos)
//                .waitSeconds(1)
//                .strafeToSplineHeading(firstPiecePos, Math.toRadians(90)) //grab first sample
//                .waitSeconds(1)
//                .strafeToSplineHeading(basketPos, Math.toRadians(45))
//                .waitSeconds(1)
//                .strafeToSplineHeading(releasePos, Math.toRadians(45))
//                .waitSeconds(1)
//                .strafeToSplineHeading(basketPos, Math.toRadians(45))
//                .waitSeconds(1)
//                .strafeToSplineHeading(secondPiecePos, Math.toRadians(90))
//                .waitSeconds(1)
//                //drop sample
//                .strafeToSplineHeading(basketPos, Math.toRadians(45))
//                .waitSeconds(1)
//                .strafeToSplineHeading(releasePos, Math.toRadians(45))
//                .waitSeconds(1)
//                .strafeToSplineHeading(basketPos, Math.toRadians(45))
//                .waitSeconds(1)
//                //drop sample
////                THIRD SAMPLE
//                .splineToLinearHeading(new Pose2d(-55, -36, Math.toRadians(90)), Math.PI/2)
//                .waitSeconds(1)
//                .splineToLinearHeading(new Pose2d(-34, -9, Math.toRadians(90)), Math.PI/2)
//                .waitSeconds(1)
//                .splineToLinearHeading(new Pose2d(-25, -12, Math.toRadians(90)), Math.PI/2)
//                .waitSeconds(1)