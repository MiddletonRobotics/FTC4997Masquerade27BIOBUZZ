package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class colorSensor extends SubsystemBase {
    private static final double LIGHT_OFF = 0.0;
    private static final double COLOR_RED = 0.28;
    private static final double COLOR_YELLOW = 0.40;
    private static final double COLOR_BLUE = 0.65;
    private static final double COLOR_PURPLE = 0.70;
    private final Telemetry telemetry;

    private final ColorSensor colorSensor;
    private final DistanceSensor distanceSensor;
    private final Servo indicatorLight;

    private ElementType lastValidType = ElementType.NONE;
    private int flickCount = 0;

    // Read once per loop in periodic(); everything else uses these cached values
    private int red, green, blue;
    private BallColor ballColor = BallColor.UNKNOWN;
    private ElementType detectedType = ElementType.NONE;
    private double lightPosition = Double.NaN;

    public enum ElementType {
        NECTAR('n'),
        POLLON('p'),
        NONE(' ');

        private final char code;

        ElementType(char code) {
            this.code = code;
        }

    }

    public enum BallColor {
        UNKNOWN,
        POLLEN,
        RED_NECTAR,
        BLUE_NECTAR
    }

    public colorSensor(final HardwareMap hardwareMap, final String name, Telemetry telemetry) {
        this.telemetry = telemetry;
        colorSensor = hardwareMap.get(ColorSensor.class, "colorSensor");
        distanceSensor = hardwareMap.get(DistanceSensor.class, "colorSensor");
        indicatorLight = hardwareMap.get(Servo.class, "indicatorLight");
    }

    /** Runs once per loop, before commands: the only place the sensor is read. */
    @Override
    public void periodic() {
        red = colorSensor.red();
        green = colorSensor.green();
        blue = colorSensor.blue();
        ballColor = classify(red, green, blue);
        detectedType = filterDetectedType(ballColor);
    }

    /** This loop's ball color (cached, no sensor read). */
    public BallColor getBallColor() {
        return ballColor;
    }

    /** This loop's element after the flicker filter (cached, no sensor read). */
    public ElementType getDetectedType() {
        return detectedType;
    }

    private static BallColor classify(int red, int green, int blue) {
        if (red < 100 && green < 100 && blue < 100) {
            return BallColor.UNKNOWN;
        } else if ((red > 575 && green > 1175 && blue > 475) || (red > 400 && green > 1500 && blue > 800)) {
            if (red > 1850) {
                if (green > 2500) {
                    return BallColor.POLLEN;
                } else {
                    return BallColor.RED_NECTAR;
                }
            } else if (blue > 1850) {
                if (green > 2500) {
                    return BallColor.POLLEN;
                } else {
                    return BallColor.BLUE_NECTAR;
                }
            } else {
                return BallColor.POLLEN;
            }
        } else if ((red > 100 && green > 1600 && blue > 2500) || (red > 150 && green > 300 && blue > 800)) {
            return BallColor.BLUE_NECTAR;
        } else if ((red > 2500 && green > 1600 && blue > 100) || (red > 800 && green > 300 && blue > 150)) {
            return BallColor.RED_NECTAR;
        } else {
            return BallColor.UNKNOWN;
        }
    }

    /** Called once per loop from periodic(), so the flicker count is in loops. */
    private ElementType filterDetectedType(BallColor ballColor) {
        ElementType detected;

        switch (ballColor) {
            case RED_NECTAR:
                setLight(COLOR_RED);
                detected = ElementType.NECTAR;
                break;
            case BLUE_NECTAR:
                setLight(COLOR_BLUE);
                detected = ElementType.NECTAR;
                break;
            case POLLEN:
                setLight(COLOR_YELLOW);
                detected = ElementType.POLLON;
                break;
            case UNKNOWN:
            default:
                setLight(LIGHT_OFF);
                detected = ElementType.NONE;
                break;
        }

        if (lastValidType == ElementType.NECTAR && detected == ElementType.POLLON) {
            flickCount++;
            if (flickCount < 3) {
                return ElementType.NECTAR;
            }
        } else if (lastValidType == ElementType.POLLON && detected == ElementType.NECTAR) {
            flickCount++;
            if (flickCount < 3) {
                return ElementType.POLLON;
            }
        } else {
            flickCount = 0;
        }

        lastValidType = detected;
        return detected;
    }

    /** Only writes the light when the color changes, so the servo isn't written every loop. */
    private void setLight(double position) {
        if (position != lightPosition) {
            indicatorLight.setPosition(position);
            lightPosition = position;
        }
    }

    /** Telemetry only: uses this loop's cached reading instead of reading the sensor again. */
    public void detectColor() {
        double distanceCm = distanceSensor.getDistance(DistanceUnit.CM);

        telemetry.addData("Detected Ball Color", ballColor.name());
        telemetry.addData("Detected Element", detectedType.name());
        telemetry.addData("Distance (cm)", "%.1f", distanceCm);
        telemetry.addData("Raw RGB", "R:%d  G:%d  B:%d", red, green, blue);
    }
}
