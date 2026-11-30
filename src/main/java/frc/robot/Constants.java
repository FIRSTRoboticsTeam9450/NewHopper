package frc.robot;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.DriverStation;

public final class Constants { // TODO: Replace -1 IDs with real values
    public static final int DRIVER_CONTROLLER_PORT = 0;
    public static final int OPERATOR_CONTROLLER_PORT = 1;
    
    public static final class RobotConstants {
        public static final String DRIVEBASE_CANBUS_NAME = "Drivebase";
        public static final String MAIN_SYSTEMS_CANBUS_NAME = "UpperCAN";
        public static final String RIO_BUS_NAME = "rio";

        public static final CANBus DRIVEBASE_CANBUS = new CANBus(DRIVEBASE_CANBUS_NAME);
        public static final CANBus MAIN_SYSTEMS_CANBUS = new CANBus(MAIN_SYSTEMS_CANBUS_NAME);
        public static final CANBus RIO_BUS = new CANBus(RIO_BUS_NAME);

        public static final NeutralModeValue DEFAULT_NEUTRAL_MODE_VALUE = NeutralModeValue.Brake;
        public static final boolean ENABLE_FOC = false;

        public static final int DRIVER_CONTROLLER_PORT = 0;
        public static final int OPERATOR_CONTROLLER_PORT = 1;
    }

    public final class TurretConstants{
        public static final class DeviceIDs {
            public static final int kMotorID = 28;
            public static final int kEncoderId = 29;
            public static final int kSideMotorID = -1;
        }

        public static final Transform2d OFFSET_WRT_CENTER_OF_ROBOT = new Transform2d(new Translation2d(-.1079, -.1824), new Rotation2d(0)); // .1778
        public static final double ENCODER_MAGNET_OFFSET = -0.046630859375;//0.134521484375; -0.3779296875;//

        //To find the ratios, divide if reduction, multiply if increase.
        //Example, if all reductions, and 7.5 -> 7 -> 7 -> 7.5: 7.5/7/7/7.5
        public static final double ROTOR_TO_SENSOR_RATIO = 52.5;//01632653; //42.552137677193921189;// 0.02350058198; //1 cycoidal, 1 7.5:1: 0.0625850 //Both Cycoidals: 0.001827990359168
        public static final double SENSOR_TO_MECHANISM_RATIO = 0.921;

        public static final double TURRET_OFFSET_TO_ZERO = 360;
        public static final double TURRET_OFFSET_TO_TARGET = 90; // 0.25; // 1.25 // -66.3

        public static final double TOTAL_ROTATION_DEGREES = 355; //320
        public static final double TOTAL_ROTATION_RADIANS = Math.toRadians(TOTAL_ROTATION_DEGREES);

        public static final double DEGREE_CHANGE_PER_MOTOR_REVOLUTION = 6.857142857; //2.24;
        // public static final double DEGREE_CHANGE_PER_MOTOR_ROTATION = 360; //2.24;
        public static final double DEGREE_CHANGE_PER_MOTOR_ROTATION = 360/(SENSOR_TO_MECHANISM_RATIO*52.5); //2.24;
        public static final double ABS_ENCDR_POS_TO_ANGLE = 360;

    }


    public static final class TransferConstants {
        public static final class DeviceIDs {
            public static final int kTransferUpperMotorID = 25;
            public static final int kTransferLowerMotorID = 24;
        }
    }

    public static final class IntakeConstants {
        public static final class DeviceIDs {
            public static final int kDeployMotorID = 20;
            public static final int kIntakeLeftMotorID = 22;
            public static final int kIntakeRightMotorID = 21;
        }
        public static final double DEPLOY_TOL = 0.05;
        public static final double DEPLOY_MAX = 19.29;
    }

    public static final class ShooterConstants {
        public static final class DeviceIDs {
            public static final int kAngleMotorID = 35;
            public static final int kLeftShooterMotorID = 36;
            public static final int kRightShooterMotorID = 37;
        }
        public static final class HoodConstants {
            public static final double degreesPerMotorRev = 0;
        }
    }

    public static final class SidesweeperConstants {
        public static final class DeviceIDs {
            public static final int kRampMotorID = 30;
            public static final int kSidesweeperUpperMotorID = 27;
            public static final int kSidesweeperLowerMotorID = 26;
            public static final int kVerticalRollerMotorID = 29;
        }
    }

    public static final class VisionConstants { // TODO: Vision constants (Including Limelight names)
        public static final int kDisabledThrottle = 200;
        public static final int kEnabledThrottle = 100;
        public static final int kDisabledIMUMode = IMUMode.EXTERNAL_SEED;
        public static final int kEnabledIMUMode = IMUMode.EXTERNAL_ONLY;

        /** MT2 IMU mode. Info copied from Limelight docs. */
        public static final class IMUMode {
            /** No internal IMU processing. MT2 uses interpolated yaw from robot's gyro sent via SetRobotOrientation(). */
            public static final int EXTERNAL_ONLY = 0;

            /** Internal IMU offset is calibrated to match external yaw each frame (seeding). MT2 still uses external yaw for botpose. */
            public static final int EXTERNAL_SEED = 1;

            /** Uses internal IMU's fused yaw only. No external input required. */
            public static final int INTERNAL_ONLY = 2;

            /** Complementary filter fuses internal IMU with MT1 vision yaw. When MT1 gets a valid pose, it slowly corrects internal IMU drift. */
            public static final int INTERNAL_MT1_ASSIST = 3;
            
            /** Complementary filter fuses internal IMU with external yaw from SetRobotOrientation(). This is the recommended mode, as the internal IMU's 1khz update rate is utilized for frame-by-frame motion while the robot's IMU corrects for any drift over time. */
            public static final int INTERNAL_EXTERNAL_ASSIST = 4;
        }

        public static final class Limelights {
            public static final class Left {
                public static final String NAME = "limelight-l";
                public static final double LOCATION_X = 0.271457252;
                public static final double LOCATION_Y = -0.26510724;
                public static final double LOCATION_Z = 0.22526;
                public static final double PITCH = 28.1;
                public static final double ROLL = 0;
                public static final double YAW = 45;
                public static final Pose3d POSE = new Pose3d(new Translation3d(LOCATION_X, LOCATION_Y, LOCATION_Z), new Rotation3d(ROLL, PITCH, YAW));
            }

            public static final class Right {
                public static final String NAME = "limelight-r";
                public static final double LOCATION_X = 0.271457252;
                public static final double LOCATION_Y = 0.26510724;
                public static final double LOCATION_Z = 0.22526;
                public static final double PITCH = 28.1;
                public static final double ROLL = 0;
                public static final double YAW = -45;
                public static final Pose3d POSE = new Pose3d(new Translation3d(LOCATION_X, LOCATION_Y, LOCATION_Z), new Rotation3d(ROLL, PITCH, YAW));
            }

            public static final class Back {
                public static final String NAME = "limelight-b";
                public static final double LOCATION_X = -0.271457252;
                public static final double LOCATION_Y = -0.26510724;
                public static final double LOCATION_Z = 0.22526;
                public static final double PITCH = 28.1;
                public static final double ROLL = 0;
                public static final double YAW = 135;
                public static final Pose3d POSE = new Pose3d(new Translation3d(LOCATION_X, LOCATION_Y, LOCATION_Z), new Rotation3d(ROLL, PITCH, YAW));
            }
        }
    }

    public static final class FieldConstants {
        public static boolean isBlueAlliance = DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Blue;

        public static AprilTagFieldLayout FIELD_LAYOUT;

        static {
            FIELD_LAYOUT = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
            FIELD_LAYOUT.setOrigin(AprilTagFieldLayout.OriginPosition.kBlueAllianceWallRightSide);
        }

        /**
         * Ferry Poses are from blue alliance driver box perspective
         */
        public static final class ImportantFieldPoses {
            public static final Translation2d BLUE_HUB_CENTER = new Translation2d(4.6256, 4.0345);
            public static final Translation2d RED_HUB_CENTER = new Translation2d(11.9154, 4.0345);

            public static final Translation2d FERRY_TOP_TARGET = new Translation2d(2.54,7.0); //  new Translation2d(2.54, 6.1976); // Used to be .455, 6.95, 2.112, 6.432
            public static final Translation2d FERRY_BOTTOM_TARGET = new Translation2d(2.54,1.0); //(2.54, 1.8), (2.54, 6.1976)
            public static final Translation2d NEUTRAL_TARGET_BOTTOM = new Translation2d(2.396,  4.041);
            public static final Translation2d NEUTRAL_TARGET_TOP = new Translation2d(2.396,  4.041);
            public static final Translation2d FERRY_MID_RIGHT_TARGET = new Translation2d(3.418,  .5);
            public static final Translation2d FERRY_MID_LEFT_TARGET = new Translation2d(3.418,  7.6);
            public static final Translation2d FERRY_MID_TARGET = new Translation2d(2.446, 4.046);

            /* ========= HARD CODED POSES ======== */
            public static final Translation2d BLUE_LEFT_FERRY_TARGET = new Translation2d();
            public static final Translation2d BLUE_RIGHT_FERRY_TARGET = new Translation2d();

            public static final Translation2d RED_LEFT_FERRY_TARGET = new Translation2d();
            public static final Translation2d RED_RIGHT_FERRY_TARGET = new Translation2d();

            public static final Translation2d BLUE_TOWER = new Translation2d(1.063, 3.75);
            public static final Translation2d RED_TOWER = new Translation2d(15.475, 4.325);
        }

        public static final class AprilTagIDs {
            public static final int RED_BOTTOM_TRENCH_NEUTRAL_SIDE = 1;
            public static final int RED_BOTTOM_HUB_NEUTRAL_SIDE = 2;
            public static final int RED_NEUTRAL_HUB_SIDE_LOWER = 3;
            public static final int RED_NEUTRAL_HUB_SIDE_HIGHER = 4;
            public static final int RED_TOP_HUB_NEUTRAL_SIDE = 5;
            public static final int RED_TOP_TRENCH_NEUTRAL_SIDE = 6;
            public static final int RED_TOP_TRENCH_ALLIANCE_SIDE = 7;
            public static final int RED_TOP_HUB_ALLIANCE_SIDE = 8;
            public static final int RED_ALLIANCE_HUB_SIDE_HIGHER = 9;
            public static final int RED_ALLIANCE_HUB_SIDE_LOWER = 10;
            public static final int RED_BOTTOM_HUB_ALLIANCE_SIDE = 11;
            public static final int RED_BOTTOM_TRENCH_ALLIANCE_SIDE = 12;
            public static final int RED_OUTPOST_LOWER = 13;
            public static final int RED_OUTPOST_HIGHER = 14;
            public static final int RED_TOWER_LOWER = 15;
            public static final int RED_TOWER_HIGHER = 16;

            public static final int BLUE_TOP_TRENCH_NEUTRAL_SIDE = 17;
            public static final int BLUE_TOP_HUB_NEUTRAL_SIDE = 18;
            public static final int BLUE_NEUTRAL_HUB_SIDE_HIGHER = 19;
            public static final int BLUE_NEUTRAL_HUB_SIDE_LOWER = 20;
            public static final int BLUE_BOTTOM_HUB_NEUTRAL_SIDE = 21;
            public static final int BLUE_BOTTOM_TRENCH_NEUTRAL_SIDE = 22;
            public static final int BLUE_BOTTOM_TRENCH_ALLIANCE_SIDE = 23;
            public static final int BLUE_BOTTOM_HUB_ALLIANCE_SIDE = 24;
            public static final int BLUE_ALLIANCE_HUB_SIDE_LOWER = 25;
            public static final int BLUE_ALLIANCE_HUB_SIDE_HIGHER = 26;
            public static final int BLUE_TOP_HUB_ALLIANCE_SIDE = 27;
            public static final int BLUE_TOP_TRENCH_ALLIANCE_SIDE = 28;
            public static final int BLUE_OUTPOST_HIGHER = 29;
            public static final int BLUE_OUTPOST_LOWER = 30;
            public static final int BLUE_TOWER_HIGHER = 31;
            public static final int BLUE_TOWER_LOWER = 32;
        }

        public static Pose3d getTag3dPose(int tagID) {
            return FIELD_LAYOUT.getTagPose(tagID).orElseThrow(() -> {
                final String errorMsg = String.format("getTagPose called for unexpected tag, %d", tagID);
                return new RuntimeException(errorMsg);
            });
        }

        /**BLUE                      RED
         * -----------------------------
         * |    1 | 2          5 | 6   |
         * |     HUB            HUB    |
         * |    3 | 4          7 | 8   |
         * -----------------------------
         */
        public static final class TrenchManeuvering {
            public static enum TrenchLocationWRTBlueOrigin {
                CLOSE_LEFT,
                CLOSE_RIGHT,
                FAR_LEFT,
                FAR_RIGHT
            }
            
            public static final Translation2d trenchOne = new Translation2d(2.618, 7.435);
            public static final Translation2d trenchTwo = new Translation2d(6.618, 7.435);
            public static final Translation2d trenchThree = new Translation2d(2.618, 0.627);
            public static final Translation2d trenchFour = new Translation2d(6.618, 0.627);

            public static final Translation2d trenchFive = new Translation2d(9.618, 7.435);
            public static final Translation2d trenchSix = new Translation2d(14.618, 7.435);
            public static final Translation2d trenchSeven = new Translation2d(9.618, 0.627);
            public static final Translation2d trenchEight = new Translation2d(14.618, 0.627);
        }
        
    public static final class ZoneConstants {

      public static final class ZoneConstantsWelded {
        public static final Translation2d RED_CORNER = new Translation2d(16.54, 8.069326);
        public static final double MAJOR_ZONE_X_LOW = 0;
        public static final double MAJOR_ZONE_X_HIGH = 4.625594; // inches 182.11;
        public static final double MAJOR_ZONE_Y_LOW = 0;
        public static final double MAJOR_ZONE_Y_HIGH = 8.06936; // inches 317.69;

        // RIGHT SIDE POINTS
        public static final double FERRY_ZONE_NORMAL_SECTION_X_LOW = 4.764;
        public static final double FERRY_ZONE_NORMAL_SECTION_X_HIGH = 16.499;
        // public static final double FERRY_ZONE_RIGHT_NORMAL_SECTION_Y_LOW = 0;
        // public static final double FERRY_ZONE_RIGHT_NORMAL_SECTION_Y_HIGH = 8.065;
        public static final double FERRY_ZONE_BOTTOM_SECTION_Y_LOW = 0;
        public static final double FERRY_ZONE_BOTTOM_SECTION_Y_HIGH = 4.029;

        public static final double FERRY_ZONE_TOP_SECTION_Y_LOW = 4.029;
        public static final double FERRY_ZONE_TOP_SECTION_Y_HIGH = 8.05;
        
        public static final double FERRY_ZONE_MID_SECTION_1_X_LOW = FERRY_ZONE_NORMAL_SECTION_X_LOW;
        public static final double FERRY_ZONE_MID_SECTION_1_X_HIGH = 5.98; 
        public static final double FERRY_ZONE_RIGHT_MID_SECTION_1_Y_LOW = 3.653;
        public static final double FERRY_ZONE_RIGHT_MID_SECTION_1_Y_HIGH = 4.145;
         
        public static final double FERRY_ZONE_MID_SECTION_2_X_LOW = FERRY_ZONE_MID_SECTION_1_X_HIGH;
        public static final double FERRY_ZONE_MID_SECTION_2_X_HIGH = 7.433; // TODO: Change to threshold value
        public static final double FERRY_ZONE_RIGHT_MID_SECTION_2_Y_LOW = FERRY_ZONE_RIGHT_MID_SECTION_1_Y_LOW;
        public static final double FERRY_ZONE_RIGHT_MID_SECTION_2_Y_HIGH = 5.2;

        public static final double FERRY_ZONE_PUSH_SECTION_X_LOW = FERRY_ZONE_NORMAL_SECTION_X_LOW;
        public static final double FERRY_ZONE_PUSH_SECTION_X_HIGH = FERRY_ZONE_MID_SECTION_1_X_HIGH;
        public static final double FERRY_ZONE_RIGHT_PUSH_SECTION_Y_LOW = FERRY_ZONE_RIGHT_MID_SECTION_1_Y_HIGH;
        public static final double FERRY_ZONE_RIGHT_PUSH_SECTION_Y_HIGH = 5.2;

        public static final double FERRY_ZONE_LEFT_SECTION_X_LOW = FERRY_ZONE_NORMAL_SECTION_X_LOW;
        public static final double FERRY_ZONE_LEFT_SECTION_X_HIGH = 7.433; // Untested change check it later
        public static final double FERRY_ZONE_RIGHT_LEFT_SECTION_Y_LOW = FERRY_ZONE_RIGHT_PUSH_SECTION_Y_HIGH;
        public static final double FERRY_ZONE_RIGHT_LEFT_SECTION_Y_HIGH = 6.8;
        
        // LEFT SIDE POINTS
        public static final double FERRY_ZONE_LEFT_NORMAL_SECTION_Y_LOW = 0;
        public static final double FERRY_ZONE_LEFT_NORMAL_SECTION_Y_HIGH = 8.065;
        
        public static final double FERRY_ZONE_LEFT_MID_SECTION_1_Y_LOW = 8.078 - FERRY_ZONE_RIGHT_MID_SECTION_1_Y_HIGH;
        public static final double FERRY_ZONE_LEFT_MID_SECTION_1_Y_HIGH = 8.078 - FERRY_ZONE_RIGHT_MID_SECTION_1_Y_LOW;
        
        public static final double FERRY_ZONE_LEFT_MID_SECTION_2_Y_HIGH = 8.078 - FERRY_ZONE_RIGHT_MID_SECTION_1_Y_LOW;
        public static final double FERRY_ZONE_LEFT_MID_SECTION_2_Y_LOW = 8.078 - FERRY_ZONE_RIGHT_MID_SECTION_2_Y_HIGH;

        public static final double FERRY_ZONE_LEFT_PUSH_SECTION_Y_HIGH = 8.078 - FERRY_ZONE_RIGHT_PUSH_SECTION_Y_LOW;
        public static final double FERRY_ZONE_LEFT_PUSH_SECTION_Y_LOW = 8.078 - FERRY_ZONE_RIGHT_PUSH_SECTION_Y_HIGH;

        public static final double FERRY_ZONE_LEFT_LEFT_SECTION_Y_HIGH = 8.078 - FERRY_ZONE_RIGHT_LEFT_SECTION_Y_LOW;
        public static final double FERRY_ZONE_LEFT_LEFT_SECTION_Y_LOW = 8.078 - FERRY_ZONE_RIGHT_LEFT_SECTION_Y_HIGH;

        public static final double FERRY_ZONE_PUSH_V2_X_LOW = 4.582;
        public static final double FERRY_ZONE_PUSH_V2_X_HIGH = 6.045;
        public static final double FERRY_ZONE_V2_Y_LOW = 3.511;
        public static final double FERRY_ZONE_V2_Y_HIGH = 4.54;
        
        public static final double FERRY_ZONE_SHOOT_OVER_V2_X_LOW = FERRY_ZONE_PUSH_V2_X_HIGH;
        public static final double FERRY_ZONE_SHOOT_OVER_V2_X_HIGH = 8.166;
        public static final double HARD_TRENCH_12_DEADZONE_X_LOW = 4.549394 - .762; // used to be -.762 4.535424
        public static final double HARD_TRENCH_12_DEADZONE_X_HIGH = 4.701794 + .762; // 4.687824
        public static final double SOFT_TRENCH_12_DEADZONE_X_LOW = 4.549394 - 1.1; // 4.535424
        public static final double SOFT_TRENCH_12_DEADZONE_X_HIGH = 4.701794 + 1.1; // 4.687824
        public static final double TRENCH_1_DEADZONE_Y_LOW = 6.37203;
        public static final double TRENCH_1_DEADZONE_Y_HIGH = 8.069326;

        public static final double TRENCH_2_DEADZONE_Y_LOW = 0;
        public static final double TRENCH_2_DEADZONE_Y_HIGH = 1.6970375;

        public static final double HARD_TRENCH_34_DEADZONE_X_LOW = 11.839194 - .762;
        public static final double HARD_TRENCH_34_DEADZONE_X_HIGH = 11.99 + .762;
        public static final double SOFT_TRENCH_34_DEADZONE_X_LOW = 11.839194 - 1.1; //1.524
        public static final double SOFT_TRENCH_34_DEADZONE_X_HIGH = 11.99 + 1.1;
        public static final double TRENCH_3_DEADZONE_Y_LOW = TRENCH_1_DEADZONE_Y_LOW;
        public static final double TRENCH_3_DEADZONE_Y_HIGH = TRENCH_1_DEADZONE_Y_HIGH;

        public static final double TRENCH_4_DEADZONE_Y_LOW = 0;
        public static final double TRENCH_4_DEADZONE_Y_HIGH = TRENCH_2_DEADZONE_Y_HIGH;

        public static final double OUR_CLIMB_DEADZONE_X_LOW = 0;
        public static final double OUR_CLIMB_DEADZONE_X_HIGH = .662;
        public static final double CLIMB_DEADZONE_Y_LOW = 2.838;
        public static final double CLIMB_DEADZONE_Y_HIGH = 4.533;

        public static final double THEIR_CLIMB_DEADZONE_X_LOW = 15.684;
        public static final double THEIR_CLIMB_DEADZONE_X_HIGH = 16.400528;

      }
      public static final class ZoneTargets {
        public static final Translation2d SHOOTING_TARGET = ImportantFieldPoses.BLUE_HUB_CENTER;
        public static final Translation2d FERRY_TOP_TARGET = ImportantFieldPoses.FERRY_TOP_TARGET;
        public static final Translation2d FERRY_BOTTOM_TARGET = ImportantFieldPoses.FERRY_BOTTOM_TARGET;
        public static final Translation2d NEUTRAL_TOP_TARGET = ImportantFieldPoses.NEUTRAL_TARGET_TOP;
        public static final Translation2d NEUTRAL_BOTTOM_TARGET = ImportantFieldPoses.NEUTRAL_TARGET_BOTTOM;
        public static final Translation2d FERRY_MID_RIGHT_TARGET = ImportantFieldPoses.FERRY_MID_RIGHT_TARGET;
        public static final Translation2d FERRY_MID_LEFT_TARGET = ImportantFieldPoses.FERRY_MID_LEFT_TARGET;
        public static final Translation2d FERRY_MID_TARGET = ImportantFieldPoses.FERRY_MID_TARGET;
      }
    }
    }
}
