package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;

public class PedroAuto extends LinearOpMode {

    //
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose redStartPose = p.of(56, 10, 90);
    private final Pose blueStartPose = p.of(85, 133, -90);

    // for 1 auto tip
    // tip positions need updating
    private final Pose redTip1 = p.of(56, 10, 90);
    private final Pose blueTip1 = p.of(85, 133, -90);
    private final Pose redPark1 = p.of(10, 97, 90);
    private final Pose bluePark1 = p.of(132, 45, -90);

    // for 2 auto tips
    // tip positions need updating
    private final Pose redTip2 = p.of(56, 10, 90);
    private final Pose blueTip2 = p.of(85, 133, -90);
    private final Pose redPark2 = p.of(10, 119, -90);
    private final Pose bluePark2 = p.of(132, 26, 90);

    // unedited control pose (in the middle of a path)
    private final Pose controlPose = p.of(36, 60, 45);

    /*
    private Path park() {
        return curve(startPose, controlPose, park).linear(startPose, park);
    }
    private Path park() {
        return curve(startPose, controlPose, park).linear(startPose, park);
    }
     */

    public Path park() {
        return curve(redStartPose, controlPose, redPark1).linear(redStartPose, redPark1);
    }

    public void runOpMode(){
        //init()
        while (opModeInInit()) {
            follower = Constants.create(hardwareMap);
            follower.setPose(redStartPose);
        }

        waitForStart();
        // start()


        //loop()
        while (opModeIsActive()) {
            printTelemetry();
        }
    }

    private void printTelemetry() {
        telemetry.update();
    }





}
