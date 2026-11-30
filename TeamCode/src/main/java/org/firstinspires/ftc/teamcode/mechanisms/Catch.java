package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Catch {

    // Nomes no Hardware Map
    private static final String SERVO_1_NAME = "Catch1";
    private static final String SERVO_2_NAME = "Catch2";

    // Posições calibradas dos servos
    private static final double UP_POSITION = 0.35;
    private static final double DOWN_POSITION = 0.60;

    // O curso nominal entre UP_POSITION e DOWN_POSITION representa 90 graus.
    private static final double NOMINAL_TRAVEL_DEGREES = 90.0;

    private Servo catch1;
    private Servo catch2;

    private boolean initialized = false;

    /**
     * Inicializa os dois servos.
     * O segundo servo tem direção invertida porque está montado espelhado.
     */
    public void init(HardwareMap hardwareMap) {
        catch1 = hardwareMap.get(Servo.class, SERVO_1_NAME);
        catch2 = hardwareMap.get(Servo.class, SERVO_2_NAME);

        catch1.setDirection(Servo.Direction.FORWARD);
        catch2.setDirection(Servo.Direction.REVERSE);

        initialized = true;
        goUp();
    }

    /**
     * Desce os dois servos pelo curso nominal de 90 graus.
     */
    public void goDown() {
        goDownDegrees(NOMINAL_TRAVEL_DEGREES);
    }

    /**
     * Desce os servos pelo ângulo solicitado, limitado ao curso nominal
     * de 0 a 90 graus.
     *
     * A conversão é uma interpolação entre as posições calibradas.
     * O ângulo físico exato deve ser confirmado na montagem.
     */
    public void goDownDegrees(double degrees) {
        checkInitialization();

        double limitedDegrees = Math.max(
                0.0,
                Math.min(NOMINAL_TRAVEL_DEGREES, degrees)
        );

        double fraction = limitedDegrees / NOMINAL_TRAVEL_DEGREES;
        double position = UP_POSITION
                + (DOWN_POSITION - UP_POSITION) * fraction;

        catch1.setPosition(position);
        catch2.setPosition(position);
    }

    /**
     * Retorna os dois servos à posição levantada.
     */
    public void goUp() {
        checkInitialization();

        catch1.setPosition(UP_POSITION);
        catch2.setPosition(UP_POSITION);
    }

    private void checkInitialization() {
        if (!initialized) {
            throw new IllegalStateException(
                    "Catch não foi inicializado!"
            );
        }
    }
}
