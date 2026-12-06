package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.OTOSConfig;
import com.pedropathing.revhub.localizers.OTOSLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {


    //Needs updating for new robot
    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {
                c.frontLeftName.set("frontleft");
                c.backLeftName.set("rearleft");
                c.frontRightName.set("frontright");
                c.backRightName.set("rearright");
                c.frontLeftDirection.set(DcMotorEx.Direction.FORWARD);
                c.backLeftDirection.set(DcMotorEx.Direction.FORWARD);
                c.frontRightDirection.set(DcMotorEx.Direction.REVERSE);
                c.backRightDirection.set(DcMotorEx.Direction.REVERSE);

                c.manualBrakeMode.set(true);
            }
    );

    // Needs updating for new robot
    public static OTOSConfig localizerConfig = new OTOSConfig(c -> {
        c.name.set("odometry");
        c.linearScalar.set(9.467001327014218);
        c.angularScalar.set(1.0266259166023104);

        // get pose from limelight?
        c.offset.set(new Pose(0.15619232898622049, -0.2463032880167323));

        // convert to meters potentially
        c.linearUnit.set(DistanceUnit.INCH);
    });

    // Missing Foresight constants still
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new OTOSLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
                //return null;
        );
    }

}