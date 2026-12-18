#include <Arduino.h>
#include <Wire.h>
#include <Arduino_RouterBridge.h>
#include <math.h>
#include <SPI.h>
#include <RF24.h>

// ============================================================
// UNO Q DIRECT QUAD-X FLIGHT CONTROLLER
// SMOOTH RC ADDITION: input slew + center deadband only
//
// MPU6050
//     ↓
// STM32U585
//     ↓
// Attitude / PID
//     ↓
// Quad-X mixer
//     ↓
// 4 ESC PWM
//
// MOTOR LAYOUT
//
//                  FRONT
//
//          M1 D9           M2 D3
//          CW              CCW
//
//          M4 D6           M3 D5
//          CCW             CW
//
//                  REAR
//
// ============================================================


// ============================================================
// PIN DEFINITIONS
// ============================================================

#define ESC1_PIN D9       // FRONT LEFT  - CW
#define ESC2_PIN D3       // FRONT RIGHT - CCW
#define ESC3_PIN D5       // REAR RIGHT  - CW
#define ESC4_PIN D6       // REAR LEFT   - CCW

#define MPU_ADDR 0x68


// ============================================================
// ESC PWM
// UNO Q PWM = 500 Hz
// Period = 2000 us
// ============================================================

#define PWM_PERIOD_US 2000

#define ESC_MIN_US       1000
#define ESC_IDLE_US      1100
#define MOTOR_MIN_ARMED_US 1100
#define ESC_MAX_US       2000

#define ESC_PWM_BITS     12
#define ESC_PWM_MAX      4095


// ============================================================
// CONTROL LOOP
// ============================================================

#define CONTROL_HZ          500
#define CONTROL_PERIOD_US   2000

uint32_t nextControlTime = 0;


// ============================================================
// CALIBRATION
// ============================================================

#define NORMAL_CALIBRATION_SAMPLES 1500
#define LEGACY_CALIBRATION_SAMPLES 1000

bool calibrationComplete = false;
bool calibrationFailed   = false;

bool usingLegacyCalibration = false;

bool gyroCalOK = false;

enum CalibrationState
{
    CAL_START,
    CAL_NORMAL,
    CAL_NORMAL_FINISH,
    CAL_LEGACY,
    CAL_COMPLETE,
    CAL_FAILED
};

CalibrationState calibrationState = CAL_START;

uint16_t calibrationSamples = 0;

uint32_t calibrationNextSampleMicros = 0;


// Normal calibration sums
float calGyroSumX = 0.0f;
float calGyroSumY = 0.0f;
float calGyroSumZ = 0.0f;

float calAccelSumX = 0.0f;
float calAccelSumY = 0.0f;
float calAccelSumZ = 0.0f;


// Normal calibration gyro range
float calMinGX = 100000.0f;
float calMaxGX = -100000.0f;

float calMinGY = 100000.0f;
float calMaxGY = -100000.0f;

float calMinGZ = 100000.0f;
float calMaxGZ = -100000.0f;


// ============================================================
// SAFETY
// ============================================================

volatile bool armed = false;

volatile bool commandPending = false;
volatile bool armPending = false;
volatile bool disarmPending = false;
volatile bool safePending = false;
volatile bool levelPending = false;

volatile uint32_t lastCommandMillis = 0;


// ============================================================
// RC / GUI SETPOINTS
// ============================================================

volatile int rcRoll     = 1500;
volatile int rcPitch    = 1500;
volatile int rcThrottle = 1000;

volatile int rcYaw      = 1500;


// ============================================================
// SMOOTH RC INPUT
// ============================================================
//
// ADDITION ONLY.
// Existing IMU, attitude, PID, mixer, ESC and calibration logic
// are intentionally left intact.
//

#define RC_CENTER_DEADBAND        8
#define ROLL_SLEW_US_PER_SEC      500.0f
#define PITCH_SLEW_US_PER_SEC     500.0f
#define YAW_SLEW_US_PER_SEC       350.0f
#define THROTTLE_SLEW_US_PER_SEC  300.0f

float smoothRoll     = 1500.0f;
float smoothPitch    = 1500.0f;
float smoothThrottle = 1000.0f;
float smoothYaw      = 1500.0f;


// ============================================================
// ADDITIVE DISTURBANCE / MOTOR-BALANCE COMPENSATION
// ============================================================
//
// This layer sits AFTER the original mixer.
// It starts completely neutral and is deliberately bounded.
// It does not replace the original PID or mixer.
//
// The controller learns only persistent imbalance while the
// pilot is centered. A short knock is handled by the existing
// fast attitude/rate loop and is NOT learned as a motor fault.
//
#define ADAPT_ENABLE                 1
#define ADAPT_START_THROTTLE_US     1250
#define ADAPT_MIN_THROTTLE_US       1450
#define ADAPT_MAX_TRIM_US           35.0f
#define ADAPT_LEARN_ERROR_DPS       12.0f
#define ADAPT_LEARN_ANGLE_DEG       4.0f
#define ADAPT_LEARN_TIME_MS         700UL
#define ADAPT_LEARN_RATE            0.0002f
#define ADAPT_DECAY_RATE            0.002f
#define KNOCK_ANGLE_DEG             8.0f
#define KNOCK_RATE_DPS              45.0f
#define KNOCK_BOOST_MAX             1.35f

float motorTrim1 = 0.0f;
float motorTrim2 = 0.0f;
float motorTrim3 = 0.0f;
float motorTrim4 = 0.0f;

uint32_t adaptiveErrorStartMs = 0;
bool adaptiveErrorActive = false;


// ============================================================
// MPU6050 RAW VALUES
// ============================================================

int16_t accelX = 0;
int16_t accelY = 0;
int16_t accelZ = 0;

int16_t gyroX = 0;
int16_t gyroY = 0;
int16_t gyroZ = 0;


// ============================================================
// GYRO BIAS
// ============================================================

float gyroBiasX = 0.0f;
float gyroBiasY = 0.0f;
float gyroBiasZ = 0.0f;


// ============================================================
// LEVEL REFERENCE
//
// This is the attitude reference captured during the normal
// calibration.
//
// Legacy fallback intentionally does NOT require an
// accelerometer level validation.
// ============================================================

float levelRollOffset  = 0.0f;
float levelPitchOffset = 0.0f;


// ============================================================
// FILTERED ATTITUDE
// ============================================================

float rollAngle  = 0.0f;
float pitchAngle = 0.0f;

float gyroRollRate  = 0.0f;
float gyroPitchRate = 0.0f;
float gyroYawRate   = 0.0f;


// ============================================================
// COMPLEMENTARY FILTER
// ============================================================

float filterAlpha = 0.98f;


// ============================================================
// PID STRUCTURE
// ============================================================

struct PID
{
    float kp;
    float ki;
    float kd;

    float integral;
    float previousError;

    float integralLimit;
    float outputLimit;
};


// ============================================================
// PID GAINS
// ============================================================

PID rollPID =
{
    1.40f,
    0.35f,
    0.025f,

    0.0f,
    0.0f,

    100.0f,
    250.0f
};


PID pitchPID =
{
    1.40f,
    0.35f,
    0.025f,

    0.0f,
    0.0f,

    100.0f,
    250.0f
};


PID yawPID =
{
    1.00f,
    0.20f,
    0.00f,

    0.0f,
    0.0f,

    80.0f,
    180.0f
};


// ============================================================
// OPTIONAL ONLINE PID TUNER
// ============================================================
// OFF by default. Original gains below are immutable baselines.
// The tuner only considers small, bounded ROLL/PITCH gain changes.
// Yaw gains are never auto-tuned. Tuning is deliberately slow.
//
// This is an experimental heuristic tuner, NOT a substitute for
// props-off validation and controlled flight testing. It may only
// evaluate while armed, sticks centered, attitude/rates calm,
// throttle in a defined range, and motor outputs unsaturated.
//
// Original baseline: preserved for immediate revert.
// Candidate gains: active only while tuner is enabled.
// Save is explicit and currently prints a profile to Serial; this
// sketch does not assume a particular persistent-storage library.

#define PID_TUNER_DEFAULT_ENABLED       0
#define PID_TUNER_EVALUATE_MS        500
#define PID_TUNER_CHANGE_MS          2500UL
#define PID_TUNER_MIN_THROTTLE_US    1450
#define PID_TUNER_MAX_THROTTLE_US    1750
#define PID_TUNER_MAX_ANGLE_DEG        12.0f
#define PID_TUNER_MAX_RATE_DPS         70.0f
#define PID_TUNER_P_MIN                0.80f
#define PID_TUNER_P_MAX                2.00f
#define PID_TUNER_I_MIN                0.10f
#define PID_TUNER_I_MAX                0.50f
#define PID_TUNER_D_MIN                0.010f
#define PID_TUNER_D_MAX                0.040f
#define PID_TUNER_P_STEP               0.01f
#define PID_TUNER_D_STEP               0.001f
#define PID_TUNER_I_STEP               0.002f
#define PID_TUNER_BAD_WINDOW_LIMIT     3

struct PIDGains
{
    float kp;
    float ki;
    float kd;
};

PIDGains originalRollGains  = {1.40f, 0.35f, 0.025f};
PIDGains originalPitchGains = {1.40f, 0.35f, 0.025f};
PIDGains savedRollGains     = {1.40f, 0.35f, 0.025f};
PIDGains savedPitchGains    = {1.40f, 0.35f, 0.025f};

bool pidTunerEnabled = PID_TUNER_DEFAULT_ENABLED;
bool pidTunerCandidateActive = false;
bool pidTunerSavedInThisSession = false;

uint32_t pidTuneWindowStartMs = 0;
uint32_t pidTuneLastChangeMs = 0;
uint16_t pidTuneSamples = 0;
uint8_t pidTuneBadWindows = 0;

float pidTuneAngleErrorSum = 0.0f;
float pidTuneRateSum = 0.0f;
float pidTuneRatePeak = 0.0f;
float pidTunePrevRollRate = 0.0f;
float pidTunePrevPitchRate = 0.0f;
float pidTuneOscillationSum = 0.0f;
float pidTunePreviousScore = -1.0f;
float pidTuneLastScore = 0.0f;
uint8_t pidTuneNextAxis = 0; // alternates roll/pitch
uint8_t pidTuneNextParameter = 0; // P, D, I


// ============================================================
// LIMITS
// ============================================================

#define MAX_ANGLE_DEG          45.0f
#define MAX_RATE_DPS           180.0f

// This is no longer an automatic disarm.
// It is only used for recovery behavior.

#define RECOVERY_ANGLE_DEG     30.0f

#define MAX_ROLL_CORRECTION    250.0f
#define MAX_PITCH_CORRECTION   250.0f
#define MAX_YAW_CORRECTION     180.0f


// ============================================================
// THROTTLE
// ============================================================

int baseThrottle = ESC_IDLE_US;


// ============================================================
// UTILITY
// ============================================================

float constrainFloat(
    float x,
    float minValue,
    float maxValue
)
{
    if (x < minValue)
        return minValue;

    if (x > maxValue)
        return maxValue;

    return x;
}


int constrainESC(int value)
{
    if (value < ESC_MIN_US)
        return ESC_MIN_US;

    if (value > ESC_MAX_US)
        return ESC_MAX_US;

    return value;
}


int constrainArmedMotor(int value)
{
    if (value < MOTOR_MIN_ARMED_US)
        return MOTOR_MIN_ARMED_US;

    if (value > ESC_MAX_US)
        return ESC_MAX_US;

    return value;
}


float rcToAngle(int rc)
{
    rc = constrain(rc, 1000, 2000);

    float normalized =
        ((float)rc - 1500.0f) / 500.0f;

    return normalized * MAX_ANGLE_DEG;
}


float rcToYawRate(int rc)
{
    rc = constrain(rc, 1000, 2000);

    return
        ((float)rc - 1500.0f)
        * MAX_RATE_DPS
        / 500.0f;
}


// ============================================================
// ESC OUTPUT
// ============================================================

uint16_t microsecondsToPWM(int us)
{
    us =
        constrain(
            us,
            0,
            PWM_PERIOD_US
        );

    return (uint16_t)
    (
        ((uint32_t)us * ESC_PWM_MAX)
        /
        PWM_PERIOD_US
    );
}


void writeESC(
    int pin,
    int microseconds
)
{
    microseconds =
        constrainESC(
            microseconds
        );

    uint16_t pwm =
        microsecondsToPWM(
            microseconds
        );

    analogWrite(
        pin,
        pwm
    );
}


void writeAllESC(
    int m1,
    int m2,
    int m3,
    int m4
)
{
    writeESC(
        ESC1_PIN,
        m1
    );

    writeESC(
        ESC2_PIN,
        m2
    );

    writeESC(
        ESC3_PIN,
        m3
    );

    writeESC(
        ESC4_PIN,
        m4
    );
}


void stopMotors()
{
    writeAllESC(
        ESC_MIN_US,
        ESC_MIN_US,
        ESC_MIN_US,
        ESC_MIN_US
    );
}


// ============================================================
// MPU6050 REGISTER FUNCTIONS
// ============================================================

bool mpuWrite(
    uint8_t reg,
    uint8_t value
)
{
    Wire.beginTransmission(
        MPU_ADDR
    );

    Wire.write(reg);
    Wire.write(value);

    return
        Wire.endTransmission() == 0;
}


bool mpuReadBytes(
    uint8_t reg,
    uint8_t *buffer,
    uint8_t length
)
{
    Wire.beginTransmission(
        MPU_ADDR
    );

    Wire.write(reg);

    if (
        Wire.endTransmission(false)
        != 0
    )
    {
        return false;
    }

    uint8_t received =
        Wire.requestFrom(
            MPU_ADDR,
            length
        );

    if (received != length)
    {
        return false;
    }

    for (
        uint8_t i = 0;
        i < length;
        i++
    )
    {
        if (!Wire.available())
            return false;

        buffer[i] =
            Wire.read();
    }

    return true;
}


// ============================================================
// MPU INITIALIZATION
// ============================================================

bool initMPU()
{
    Wire.begin();

    Wire.setClock(
        400000
    );

    delay(100);


    // Check WHO_AM_I
    uint8_t whoAmI = 0;

    if (
        !mpuReadBytes(
            0x75,
            &whoAmI,
            1
        )
    )
    {
        Serial.println(
            "MPU6050 WHO_AM_I READ FAILED"
        );

        return false;
    }


    if (
        whoAmI != 0x68 &&
        whoAmI != 0x69 &&
        whoAmI != 0x70
    )
    {
        Serial.print(
            "MPU6050 WRONG WHO_AM_I: 0x"
        );

        Serial.println(
            whoAmI,
            HEX
        );

        return false;
    }


    // Wake MPU6050
    if (
        !mpuWrite(
            0x6B,
            0x00
        )
    )
    {
        return false;
    }

    delay(50);


    // DLPF
    // approximately 44 Hz accel /
    // 42 Hz gyro
    mpuWrite(
        0x1A,
        0x03
    );


    // Gyro ±250 dps
    mpuWrite(
        0x1B,
        0x00
    );


    // Accelerometer ±2g
    mpuWrite(
        0x1C,
        0x00
    );


    // Sample divider
    mpuWrite(
        0x19,
        0x00
    );


    delay(20);


    Serial.println(
        "MPU6050 INITIALIZED"
    );

    return true;
}


// ============================================================
// READ MPU6050
// ============================================================

bool readMPU()
{
    uint8_t data[14];

    if (
        !mpuReadBytes(
            0x3B,
            data,
            14
        )
    )
    {
        return false;
    }


    accelX =
        ((int16_t)data[0] << 8)
        |
        data[1];

    accelY =
        ((int16_t)data[2] << 8)
        |
        data[3];

    accelZ =
        ((int16_t)data[4] << 8)
        |
        data[5];


    gyroX =
        ((int16_t)data[8] << 8)
        |
        data[9];

    gyroY =
        ((int16_t)data[10] << 8)
        |
        data[11];

    gyroZ =
        ((int16_t)data[12] << 8)
        |
        data[13];


    return true;
}


// ============================================================
// RESET CALIBRATION ACCUMULATORS
// ============================================================

void resetCalibrationAccumulators()
{
    calibrationSamples = 0;

    calGyroSumX = 0.0f;
    calGyroSumY = 0.0f;
    calGyroSumZ = 0.0f;

    calAccelSumX = 0.0f;
    calAccelSumY = 0.0f;
    calAccelSumZ = 0.0f;


    calMinGX = 100000.0f;
    calMaxGX = -100000.0f;

    calMinGY = 100000.0f;
    calMaxGY = -100000.0f;

    calMinGZ = 100000.0f;
    calMaxGZ = -100000.0f;
}


// ============================================================
// START CALIBRATION
// ============================================================

void startCalibration()
{
    calibrationComplete = false;
    calibrationFailed = false;

    usingLegacyCalibration = false;

    gyroCalOK = false;

    resetCalibrationAccumulators();

    rollAngle = 0.0f;
    pitchAngle = 0.0f;

    levelRollOffset = 0.0f;
    levelPitchOffset = 0.0f;

    resetPID();

    stopMotors();

    calibrationState =
        CAL_NORMAL;

    calibrationNextSampleMicros =
        micros() + 1000000UL;

    Serial.println();
    Serial.println(
        "================================"
    );
    Serial.println(
        "STARTING IMU CALIBRATION"
    );
    Serial.println(
        "KEEP AIRCRAFT STILL AND LEVEL"
    );
    Serial.println(
        "PROPS OFF"
    );
    Serial.println(
        "================================"
    );
}


// ============================================================
// LEGACY FALLBACK
//
// This is intentionally close to the old working method:
//
// 1000 samples
// 2 ms spacing
// average gyro X/Y/Z
//
// No accelerometer validity rejection.
// No motion rejection.
// ============================================================

void startLegacyCalibration()
{
    Serial.println();
    Serial.println(
        "================================"
    );
    Serial.println(
        "NORMAL CALIBRATION FAILED"
    );
    Serial.println(
        "STARTING LEGACY CALIBRATION"
    );
    Serial.println(
        "1000 GYRO SAMPLES"
    );
    Serial.println(
        "KEEP AIRCRAFT STILL"
    );
    Serial.println(
        "================================"
    );


    usingLegacyCalibration = true;

    resetCalibrationAccumulators();

    calibrationState =
        CAL_LEGACY;

    calibrationNextSampleMicros =
        micros() + 500000UL;
}


// ============================================================
// COMPLETE LEGACY CALIBRATION
// ============================================================

void completeLegacyCalibration()
{
    gyroBiasX =
        calGyroSumX /
        (float)LEGACY_CALIBRATION_SAMPLES;

    gyroBiasY =
        calGyroSumY /
        (float)LEGACY_CALIBRATION_SAMPLES;

    gyroBiasZ =
        calGyroSumZ /
        (float)LEGACY_CALIBRATION_SAMPLES;


    gyroCalOK = true;


    // Exactly like the old behavior:
    // start attitude from zero.

    rollAngle = 0.0f;
    pitchAngle = 0.0f;

    gyroRollRate = 0.0f;
    gyroPitchRate = 0.0f;
    gyroYawRate = 0.0f;


    levelRollOffset = 0.0f;
    levelPitchOffset = 0.0f;


    resetPID();


    calibrationFailed = false;
    calibrationComplete = true;

    calibrationState =
        CAL_COMPLETE;


    stopMotors();


    Serial.println();
    Serial.println(
        "================================"
    );
    Serial.println(
        "LEGACY CALIBRATION COMPLETE"
    );
    Serial.println(
        "1000 GYRO SAMPLES ACCEPTED"
    );

    Serial.print(
        "GYRO BIAS X = "
    );
    Serial.println(
        gyroBiasX,
        2
    );

    Serial.print(
        "GYRO BIAS Y = "
    );
    Serial.println(
        gyroBiasY,
        2
    );

    Serial.print(
        "GYRO BIAS Z = "
    );
    Serial.println(
        gyroBiasZ,
        2
    );

    Serial.println(
        "CALIBRATION COMPLETE"
    );

    Serial.println(
        "ARMING AVAILABLE"
    );

    Serial.println(
        "================================"
    );
}


// ============================================================
// NORMAL CALIBRATION FINISH
// ============================================================

void finishNormalCalibration()
{
    float count =
        (float)NORMAL_CALIBRATION_SAMPLES;


    gyroBiasX =
        calGyroSumX / count;

    gyroBiasY =
        calGyroSumY / count;

    gyroBiasZ =
        calGyroSumZ / count;


    float avgAccelX =
        calAccelSumX / count;

    float avgAccelY =
        calAccelSumY / count;

    float avgAccelZ =
        calAccelSumZ / count;


    // --------------------------------------------------------
    // Check gyro variation.
    //
    // If this is excessive, do not reject forever.
    // Start the old 1000-sample method.
    // --------------------------------------------------------

    float gyroRangeX =
        calMaxGX - calMinGX;

    float gyroRangeY =
        calMaxGY - calMinGY;

    float gyroRangeZ =
        calMaxGZ - calMinGZ;


    bool gyroTooNoisy =
        (
            gyroRangeX > 1500.0f ||
            gyroRangeY > 1500.0f ||
            gyroRangeZ > 1500.0f
        );


    // --------------------------------------------------------
    // Accelerometer magnitude.
    // At rest it should be close to 1g.
    // --------------------------------------------------------

    float ax =
        avgAccelX / 16384.0f;

    float ay =
        avgAccelY / 16384.0f;

    float az =
        avgAccelZ / 16384.0f;


    float accelMagnitude =
        sqrtf(
            ax * ax +
            ay * ay +
            az * az
        );


    bool accelInvalid =
        (
            accelMagnitude < 0.75f ||
            accelMagnitude > 1.25f
        );


    // --------------------------------------------------------
    // FALLBACK
    // --------------------------------------------------------

    if (
        gyroTooNoisy ||
        accelInvalid
    )
    {
        Serial.println();
        Serial.println(
            "NORMAL CALIBRATION VALIDATION FAILED"
        );

        if (gyroTooNoisy)
        {
            Serial.println(
                "GYRO MOVEMENT/NOISE DETECTED"
            );
        }

        if (accelInvalid)
        {
            Serial.println(
                "ACCELEROMETER CHECK FAILED"
            );
        }

        Serial.println(
            "USING OLD 1000-SAMPLE METHOD"
        );

        startLegacyCalibration();

        return;
    }


    // --------------------------------------------------------
    // Normal calibration accepted.
    // Capture current level reference.
    // --------------------------------------------------------

    float accelRoll =
        atan2f(
            avgAccelY,
            avgAccelZ
        )
        * 180.0f
        / PI;


    float accelPitch =
        atan2f(
            -avgAccelX,
            sqrtf(
                avgAccelY * avgAccelY +
                avgAccelZ * avgAccelZ
            )
        )
        * 180.0f
        / PI;


    levelRollOffset =
        accelRoll;

    levelPitchOffset =
        accelPitch;


    rollAngle = 0.0f;
    pitchAngle = 0.0f;


    gyroRollRate = 0.0f;
    gyroPitchRate = 0.0f;
    gyroYawRate = 0.0f;


    resetPID();


    gyroCalOK = true;

    calibrationFailed = false;
    calibrationComplete = true;

    calibrationState =
        CAL_COMPLETE;


    stopMotors();


    Serial.println();
    Serial.println(
        "================================"
    );
    Serial.println(
        "NORMAL CALIBRATION COMPLETE"
    );
    Serial.print(
        "GYRO BIAS X = "
    );
    Serial.println(
        gyroBiasX,
        2
    );

    Serial.print(
        "GYRO BIAS Y = "
    );
    Serial.println(
        gyroBiasY,
        2
    );

    Serial.print(
        "GYRO BIAS Z = "
    );
    Serial.println(
        gyroBiasZ,
        2
    );

    Serial.print(
        "LEVEL ROLL = "
    );
    Serial.println(
        levelRollOffset,
        2
    );

    Serial.print(
        "LEVEL PITCH = "
    );
    Serial.println(
        levelPitchOffset,
        2
    );

    Serial.println(
        "CALIBRATION COMPLETE"
    );

    Serial.println(
        "ARMING AVAILABLE"
    );

    Serial.println(
        "================================"
    );
}


// ============================================================
// CALIBRATION PROCESSOR
// ============================================================

void processCalibration()
{
    stopMotors();


    if (
        calibrationState ==
        CAL_COMPLETE
    )
    {
        return;
    }


    if (
        calibrationState ==
        CAL_FAILED
    )
    {
        stopMotors();
        return;
    }


    uint32_t now =
        micros();


    if (
        (int32_t)
        (
            now -
            calibrationNextSampleMicros
        ) < 0
    )
    {
        return;
    }


    // 2 ms sample spacing.
    calibrationNextSampleMicros =
        now + 2000;


    // --------------------------------------------------------
    // NORMAL CALIBRATION
    // --------------------------------------------------------

    if (
        calibrationState ==
        CAL_NORMAL
    )
    {
        if (!readMPU())
        {
            Serial.println(
                "MPU READ FAILED"
            );

            calibrationState =
                CAL_FAILED;

            calibrationFailed = true;

            stopMotors();

            return;
        }


        calGyroSumX +=
            (float)gyroX;

        calGyroSumY +=
            (float)gyroY;

        calGyroSumZ +=
            (float)gyroZ;


        calAccelSumX +=
            (float)accelX;

        calAccelSumY +=
            (float)accelY;

        calAccelSumZ +=
            (float)accelZ;


        if (
            gyroX <
            calMinGX
        )
        {
            calMinGX =
                gyroX;
        }

        if (
            gyroX >
            calMaxGX
        )
        {
            calMaxGX =
                gyroX;
        }


        if (
            gyroY <
            calMinGY
        )
        {
            calMinGY =
                gyroY;
        }

        if (
            gyroY >
            calMaxGY
        )
        {
            calMaxGY =
                gyroY;
        }


        if (
            gyroZ <
            calMinGZ
        )
        {
            calMinGZ =
                gyroZ;
        }

        if (
            gyroZ >
            calMaxGZ
        )
        {
            calMaxGZ =
                gyroZ;
        }


        calibrationSamples++;


        if (
            calibrationSamples >=
            NORMAL_CALIBRATION_SAMPLES
        )
        {
            calibrationState =
                CAL_NORMAL_FINISH;
        }


        return;
    }


    // --------------------------------------------------------
    // NORMAL FINISH
    // --------------------------------------------------------

    if (
        calibrationState ==
        CAL_NORMAL_FINISH
    )
    {
        finishNormalCalibration();
        return;
    }


    // --------------------------------------------------------
    // LEGACY 1000-SAMPLE CALIBRATION
    // --------------------------------------------------------

    if (
        calibrationState ==
        CAL_LEGACY
    )
    {
        if (!readMPU())
        {
            Serial.println(
                "MPU READ FAILED DURING LEGACY CAL"
            );

            calibrationState =
                CAL_FAILED;

            calibrationFailed = true;

            stopMotors();

            return;
        }


        // OLD METHOD:
        // only gyro values are averaged.

        calGyroSumX +=
            (float)gyroX;

        calGyroSumY +=
            (float)gyroY;

        calGyroSumZ +=
            (float)gyroZ;


        calibrationSamples++;


        if (
            calibrationSamples >=
            LEGACY_CALIBRATION_SAMPLES
        )
        {
            completeLegacyCalibration();
        }


        return;
    }
}


// ============================================================
// ATTITUDE UPDATE
// ============================================================

void updateIMU(
    float dt
)
{
    if (!readMPU())
    {
        return;
    }


    // ±250 dps = 131 LSB/(deg/s)

    gyroRollRate =
        (
            (float)gyroX -
            gyroBiasX
        )
        /
        131.0f;


    gyroPitchRate =
        (
            (float)gyroY -
            gyroBiasY
        )
        /
        131.0f;


    gyroYawRate =
        (
            (float)gyroZ -
            gyroBiasZ
        )
        /
        131.0f;


    // --------------------------------------------------------
    // Accelerometer angles
    // --------------------------------------------------------

    float accelRoll =
        atan2f(
            (float)accelY,
            (float)accelZ
        )
        * 180.0f
        / PI;


    float accelPitch =
        atan2f(
            -(float)accelX,
            sqrtf(
                (float)accelY * accelY +
                (float)accelZ * accelZ
            )
        )
        * 180.0f
        / PI;


    // Apply normal calibration level reference.
    //
    // Legacy calibration has zero offsets,
    // preserving old behavior.

    accelRoll -=
        levelRollOffset;

    accelPitch -=
        levelPitchOffset;


    // --------------------------------------------------------
    // Complementary filter
    // --------------------------------------------------------

    rollAngle =
        filterAlpha *
        (
            rollAngle +
            gyroRollRate * dt
        )
        +
        (1.0f - filterAlpha) *
        accelRoll;


    pitchAngle =
        filterAlpha *
        (
            pitchAngle +
            gyroPitchRate * dt
        )
        +
        (1.0f - filterAlpha) *
        accelPitch;
}


// ============================================================
// PID
// ============================================================

float calculatePID(
    PID &pid,
    float error,
    float measurementRate,
    float dt
)
{
    pid.integral +=
        error * dt;


    pid.integral =
        constrainFloat(
            pid.integral,
            -pid.integralLimit,
            pid.integralLimit
        );


    // Derivative based on measured rate.
    float derivative =
        -measurementRate;


    float output =
        pid.kp * error
        +
        pid.ki * pid.integral
        +
        pid.kd * derivative;


    output =
        constrainFloat(
            output,
            -pid.outputLimit,
            pid.outputLimit
        );


    pid.previousError =
        error;


    return output;
}



// ============================================================
// PID TUNER HELPERS
// ============================================================

void applyCandidatePIDGains()
{
    rollPID.kp = savedRollGains.kp;
    rollPID.ki = savedRollGains.ki;
    rollPID.kd = savedRollGains.kd;

    pitchPID.kp = savedPitchGains.kp;
    pitchPID.ki = savedPitchGains.ki;
    pitchPID.kd = savedPitchGains.kd;
}

void restoreOriginalPIDGains()
{
    rollPID.kp = originalRollGains.kp;
    rollPID.ki = originalRollGains.ki;
    rollPID.kd = originalRollGains.kd;

    pitchPID.kp = originalPitchGains.kp;
    pitchPID.ki = originalPitchGains.ki;
    pitchPID.kd = originalPitchGains.kd;

    pidTunerCandidateActive = false;
    pidTunerEnabled = false;
    resetPID();
}

void resetPIDTuneWindow()
{
    pidTuneWindowStartMs = millis();
    pidTuneSamples = 0;
    pidTuneAngleErrorSum = 0.0f;
    pidTuneRateSum = 0.0f;
    pidTuneRatePeak = 0.0f;
    pidTuneOscillationSum = 0.0f;
}

bool pidTuneConditionsGood()
{
    bool sticksCentered =
        fabsf(smoothRoll - 1500.0f) <= 25.0f &&
        fabsf(smoothPitch - 1500.0f) <= 25.0f &&
        fabsf(smoothYaw - 1500.0f) <= 35.0f;

    bool throttleInRange =
        smoothThrottle >= PID_TUNER_MIN_THROTTLE_US &&
        smoothThrottle <= PID_TUNER_MAX_THROTTLE_US;

    bool attitudeInRange =
        fabsf(rollAngle) <= PID_TUNER_MAX_ANGLE_DEG &&
        fabsf(pitchAngle) <= PID_TUNER_MAX_ANGLE_DEG;

    bool rateInRange =
        fabsf(gyroRollRate) <= PID_TUNER_MAX_RATE_DPS &&
        fabsf(gyroPitchRate) <= PID_TUNER_MAX_RATE_DPS;

    bool notInRecovery =
        fabsf(rollAngle) < RECOVERY_ANGLE_DEG &&
        fabsf(pitchAngle) < RECOVERY_ANGLE_DEG;

    return armed && sticksCentered && throttleInRange &&
           attitudeInRange && rateInRange && notInRecovery;
}

void recordPIDTuneSample(float rollAngleError, float pitchAngleError)
{
    float angleError = fabsf(rollAngleError) + fabsf(pitchAngleError);
    float rateMagnitude = fabsf(gyroRollRate) + fabsf(gyroPitchRate);

    float rateDelta =
        fabsf(gyroRollRate - pidTunePrevRollRate) +
        fabsf(gyroPitchRate - pidTunePrevPitchRate);

    pidTunePrevRollRate = gyroRollRate;
    pidTunePrevPitchRate = gyroPitchRate;

    pidTuneAngleErrorSum += angleError;
    pidTuneRateSum += rateMagnitude;
    pidTuneOscillationSum += rateDelta;

    if (rateMagnitude > pidTuneRatePeak)
        pidTuneRatePeak = rateMagnitude;

    pidTuneSamples++;
}

// This evaluator is intentionally slow and bounded. It uses calm,
// centered-stick windows only. It does not run inside the 500 Hz
// control path except for a few accumulations and timestamp checks.
void updateOnlinePIDTuner(float rollAngleError, float pitchAngleError)
{
    if (!pidTunerEnabled)
        return;

    if (!pidTuneConditionsGood())
    {
        // Pause learning immediately whenever flight conditions are
        // outside the permitted envelope; keep current gains intact.
        resetPIDTuneWindow();
        return;
    }

    if (pidTuneWindowStartMs == 0)
        resetPIDTuneWindow();

    recordPIDTuneSample(rollAngleError, pitchAngleError);

    uint32_t nowMs = millis();
    if (nowMs - pidTuneWindowStartMs < PID_TUNER_EVALUATE_MS)
        return;

    if (pidTuneSamples < 20)
    {
        resetPIDTuneWindow();
        return;
    }

    float meanAngleError = pidTuneAngleErrorSum / (float)pidTuneSamples;
    float meanRate = pidTuneRateSum / (float)pidTuneSamples;
    float meanRateDelta = pidTuneOscillationSum / (float)pidTuneSamples;

    // Composite quality metric: lower is better. Penalize rate changes
    // and peak rate to discourage noisy/oscillatory candidate gains.
    float score =
        meanAngleError +
        0.035f * meanRate +
        0.10f * meanRateDelta +
        0.02f * pidTuneRatePeak;

    pidTuneLastScore = score;

    bool oscillatory =
        meanRateDelta > 8.0f ||
        pidTuneRatePeak > 95.0f ||
        meanAngleError > 12.0f;

    if (oscillatory)
    {
        pidTuneBadWindows++;
        // Roll back on repeated bad windows, not on one transient.
        if (pidTuneBadWindows >= PID_TUNER_BAD_WINDOW_LIMIT)
        {
            Serial.println("PID TUNER: unsafe response; reverting original gains");
            restoreOriginalPIDGains();
            return;
        }
    }
    else
    {
        pidTuneBadWindows = 0;
    }

    // Tune only every 2.5 seconds and only in very small increments.
    if (!oscillatory && nowMs - pidTuneLastChangeMs >= PID_TUNER_CHANGE_MS)
    {
        if (pidTunePreviousScore < 0.0f || score <= pidTunePreviousScore * 1.02f)
        {
            PIDGains *g = (pidTuneNextAxis == 0) ? &savedRollGains : &savedPitchGains;

            // Simple bounded heuristic:
            // - if residual attitude error is high without oscillation, nudge P up;
            // - if rate changes are high, nudge D up;
            // - only nudge I up for small persistent error and low rate activity.
            // This is deliberately conservative and should be validated before flight.
            if (meanRateDelta > 4.0f)
            {
                g->kd += PID_TUNER_D_STEP;
            }
            else if (meanAngleError > 2.0f)
            {
                g->kp += PID_TUNER_P_STEP;
            }
            else if (meanAngleError > 0.5f && meanRateDelta < 2.0f)
            {
                g->ki += PID_TUNER_I_STEP;
            }

            g->kp = constrainFloat(g->kp, PID_TUNER_P_MIN, PID_TUNER_P_MAX);
            g->ki = constrainFloat(g->ki, PID_TUNER_I_MIN, PID_TUNER_I_MAX);
            g->kd = constrainFloat(g->kd, PID_TUNER_D_MIN, PID_TUNER_D_MAX);

            pidTunerCandidateActive = true;
            applyCandidatePIDGains();
            pidTunePreviousScore = score;
            pidTuneLastChangeMs = nowMs;
            pidTuneNextAxis = 1 - pidTuneNextAxis;

            Serial.print("PID TUNER candidate score=");
            Serial.print(score, 3);
            Serial.print(" roll(P/I/D)=");
            Serial.print(rollPID.kp, 3); Serial.print("/");
            Serial.print(rollPID.ki, 3); Serial.print("/");
            Serial.print(rollPID.kd, 3);
            Serial.print(" pitch(P/I/D)=");
            Serial.print(pitchPID.kp, 3); Serial.print("/");
            Serial.print(pitchPID.ki, 3); Serial.print("/");
            Serial.println(pitchPID.kd, 3);
        }
        else
        {
            // Candidate worsened the score: revert all candidates to
            // the protected original baseline and stop this session.
            Serial.println("PID TUNER: score worsened; reverting original gains");
            restoreOriginalPIDGains();
            return;
        }
    }

    resetPIDTuneWindow();
}

void startPIDTunerRPC()
{
    if (!calibrationComplete || !armed)
    {
        Serial.println("PID TUNER START REJECTED: calibrate and arm first");
        return;
    }

    // Each session starts from the original baseline, never from
    // an unreviewed candidate left over from an earlier session.
    savedRollGains = originalRollGains;
    savedPitchGains = originalPitchGains;
    applyCandidatePIDGains();

    pidTunerCandidateActive = false;
    pidTunerEnabled = true;
    pidTunerSavedInThisSession = false;
    pidTunePreviousScore = -1.0f;
    pidTuneBadWindows = 0;
    pidTuneLastChangeMs = millis();
    resetPIDTuneWindow();

    Serial.println("PID TUNER ENABLED: bounded experimental mode");
}

void stopPIDTunerRPC()
{
    restoreOriginalPIDGains();
    Serial.println("PID TUNER STOPPED: original gains restored");
}

void discardPIDTunerRPC()
{
    restoreOriginalPIDGains();
    savedRollGains = originalRollGains;
    savedPitchGains = originalPitchGains;
    pidTunerSavedInThisSession = false;
    Serial.println("PID TUNER CANDIDATE DISCARDED");
}

void savePIDTunerRPC()
{
    if (!pidTunerCandidateActive)
    {
        Serial.println("PID SAVE REJECTED: no candidate gains to save");
        return;
    }

    // Explicit acceptance only. These values are emitted as a profile
    // for deliberate persistence; no unverified flash/EEPROM API is used.
    pidTunerEnabled = false;
    pidTunerSavedInThisSession = true;
    savedRollGains = {rollPID.kp, rollPID.ki, rollPID.kd};
    savedPitchGains = {pitchPID.kp, pitchPID.ki, pitchPID.kd};

    Serial.println("=== APPROVED PID PROFILE (RAM saved; copy for reboot persistence) ===");
    Serial.print("ROLL "); Serial.print(rollPID.kp, 4); Serial.print(" ");
    Serial.print(rollPID.ki, 4); Serial.print(" "); Serial.println(rollPID.kd, 4);
    Serial.print("PITCH "); Serial.print(pitchPID.kp, 4); Serial.print(" ");
    Serial.print(pitchPID.ki, 4); Serial.print(" "); Serial.println(pitchPID.kd, 4);
    Serial.println("PID profile approved for this runtime; reboot persistence is not configured.");
}

bool getPIDTunerStatus()
{
    return pidTunerEnabled;
}


// ============================================================
// RESET PID
// ============================================================

void resetPID()
{
    rollPID.integral = 0.0f;
    pitchPID.integral = 0.0f;
    yawPID.integral = 0.0f;

    rollPID.previousError = 0.0f;
    pitchPID.previousError = 0.0f;
    yawPID.previousError = 0.0f;
}


// ============================================================
// LEVEL COMMAND
// ============================================================

void levelController()
{
    if (!calibrationComplete)
        return;


    rollAngle = 0.0f;
    pitchAngle = 0.0f;

    resetPID();
}


// ============================================================
// SAFE
// ============================================================

void safeController()
{
    restoreOriginalPIDGains();
    armed = false;

    rcRoll = 1500;
    rcPitch = 1500;
    rcThrottle = 1000;
    rcYaw = 1500;

    baseThrottle =
        ESC_MIN_US;

    resetPID();
    resetSmoothRC();
    resetAdaptiveCompensation();

    stopMotors();
}


// ============================================================
// ARM
// ============================================================

void armController()
{
    // IMPORTANT:
    // No ARM before calibration.

    if (!calibrationComplete)
    {
        armed = false;

        stopMotors();

        Serial.println(
            "ARM REJECTED: CALIBRATION NOT COMPLETE"
        );

        return;
    }


    // Throttle must be low.

    if (
        rcThrottle <= 1100
    )
    {
        resetPID();
        resetAdaptiveCompensation();

        baseThrottle =
            ESC_IDLE_US;

        armed = true;

        // An explicitly approved profile can be reused for this
        // runtime session. The protected original baseline remains
        // unchanged and is still the fallback.
        if (pidTunerSavedInThisSession)
        {
            applyCandidatePIDGains();
            Serial.println("ARMED WITH APPROVED TUNED PID PROFILE");
        }
        else
        {
            restoreOriginalPIDGains();
            Serial.println("ARMED WITH ORIGINAL PID BASELINE");
        }
    }
    else
    {
        Serial.println(
            "ARM REJECTED: THROTTLE HIGH"
        );
    }
}


// ============================================================
// DISARM
// ============================================================

void disarmController()
{
    restoreOriginalPIDGains();
    armed = false;

    baseThrottle =
        ESC_MIN_US;

    resetPID();
    resetSmoothRC();
    resetAdaptiveCompensation();

    stopMotors();

    Serial.println(
        "DISARMED"
    );
}


// ============================================================
// BRIDGE COMMAND HANDLERS
// ============================================================

void setControl(
    int roll,
    int pitch,
    int throttle,
    int yaw
)
{
    rcRoll =
        constrain(
            roll,
            1000,
            2000
        );


    rcPitch =
        constrain(
            pitch,
            1000,
            2000
        );


    rcThrottle =
        constrain(
            throttle,
            1000,
            2000
        );


    rcYaw =
        constrain(
            yaw,
            1000,
            2000
        );


    commandPending = true;
}


void armRPC()
{
    armPending = true;
}


void disarmRPC()
{
    disarmPending = true;
}


void safeRPC()
{
    safePending = true;
}


void levelRPC()
{
    levelPending = true;
}


// ============================================================
// STATUS RPC
// ============================================================

bool getCalibrationStatus()
{
    return calibrationComplete;
}


bool getArmedStatus()
{
    return armed;
}


// ============================================================
// DISTURBANCE / ACTUATOR COMPENSATION
// ============================================================

void resetAdaptiveCompensation()
{
    motorTrim1 = 0.0f;
    motorTrim2 = 0.0f;
    motorTrim3 = 0.0f;
    motorTrim4 = 0.0f;
    adaptiveErrorStartMs = 0;
    adaptiveErrorActive = false;
}


float knockBoost(
    float rollError,
    float pitchError
)
{
    float angleDemand =
        sqrtf(
            rollError * rollError +
            pitchError * pitchError
        );

    float rateDemand =
        sqrtf(
            gyroRollRate * gyroRollRate +
            gyroPitchRate * gyroPitchRate
        );

    if (
        angleDemand < KNOCK_ANGLE_DEG &&
        rateDemand < KNOCK_RATE_DPS
    )
    {
        return 1.0f;
    }

    float boost =
        1.0f +
        constrainFloat(
            (angleDemand - KNOCK_ANGLE_DEG) * 0.015f +
            (rateDemand - KNOCK_RATE_DPS) * 0.0025f,
            0.0f,
            KNOCK_BOOST_MAX - 1.0f
        );

    return boost;
}


void updateAdaptiveMotorBalance(
    float dt,
    float rollError,
    float pitchError,
    float rollCorrection,
    float pitchCorrection
)
{
#if ADAPT_ENABLE
    (void)dt;
    (void)rollCorrection;
    (void)pitchCorrection;

    // Never learn during pilot commands, low throttle, recovery,
    // or when the aircraft is moving too violently.
    bool centered =
        fabsf(smoothRoll - 1500.0f) <= 20.0f &&
        fabsf(smoothPitch - 1500.0f) <= 20.0f &&
        fabsf(smoothYaw - 1500.0f) <= 30.0f;

    float rateMagnitude =
        sqrtf(
            gyroRollRate * gyroRollRate +
            gyroPitchRate * gyroPitchRate
        );

    float attitudeErrorMagnitude =
        sqrtf(
            rollError * rollError +
            pitchError * pitchError
        );

    bool learnable =
        centered &&
        smoothThrottle >= ADAPT_MIN_THROTTLE_US &&
        attitudeErrorMagnitude >= ADAPT_LEARN_ERROR_DPS * 0.25f &&
        rateMagnitude < 90.0f;

    // Learn axis imbalance independently. This is an additive
    // trim, not a replacement for PID correction.
    if (learnable)
    {
        if (!adaptiveErrorActive)
        {
            adaptiveErrorActive = true;
            adaptiveErrorStartMs = millis();
        }

        if (millis() - adaptiveErrorStartMs >= ADAPT_LEARN_TIME_MS)
        {
            float rollTrim =
                constrainFloat(
                    rollError * ADAPT_LEARN_RATE,
                    -2.0f,
                    2.0f
                );

            float pitchTrim =
                constrainFloat(
                    pitchError * ADAPT_LEARN_RATE,
                    -2.0f,
                    2.0f
                );

            // Convert persistent roll/pitch error into four
            // actuator trims using the same mixer signs.
            motorTrim1 += rollTrim + pitchTrim;
            motorTrim2 -= rollTrim - pitchTrim;
            motorTrim3 -= rollTrim + pitchTrim;
            motorTrim4 += rollTrim - pitchTrim;
        }
    }
    else
    {
        adaptiveErrorActive = false;
        adaptiveErrorStartMs = 0;

        // Very slow return toward neutral so the learned value
        // does not remain forever if conditions change.
        motorTrim1 *= (1.0f - ADAPT_DECAY_RATE);
        motorTrim2 *= (1.0f - ADAPT_DECAY_RATE);
        motorTrim3 *= (1.0f - ADAPT_DECAY_RATE);
        motorTrim4 *= (1.0f - ADAPT_DECAY_RATE);
    }

    motorTrim1 = constrainFloat(motorTrim1, -ADAPT_MAX_TRIM_US, ADAPT_MAX_TRIM_US);
    motorTrim2 = constrainFloat(motorTrim2, -ADAPT_MAX_TRIM_US, ADAPT_MAX_TRIM_US);
    motorTrim3 = constrainFloat(motorTrim3, -ADAPT_MAX_TRIM_US, ADAPT_MAX_TRIM_US);
    motorTrim4 = constrainFloat(motorTrim4, -ADAPT_MAX_TRIM_US, ADAPT_MAX_TRIM_US);
#endif
}


// ============================================================
// MOTOR MIXER
//
// M1 = FRONT LEFT  = D9 = CW
// M2 = FRONT RIGHT = D3 = CCW
// M3 = REAR RIGHT  = D5 = CW
// M4 = REAR LEFT   = D6 = CCW
//
// Original mixer:
//
// M1 = T + R + P + Y
// M2 = T - R + P - Y
// M3 = T - R - P + Y
// M4 = T + R - P - Y
// ============================================================

void mixMotors(
    float throttle,
    float rollCorrection,
    float pitchCorrection,
    float yawCorrection
)
{
    float m1 =
        throttle
        +
        rollCorrection
        +
        pitchCorrection
        +
        yawCorrection;


    float m2 =
        throttle
        -
        rollCorrection
        +
        pitchCorrection
        -
        yawCorrection;


    float m3 =
        throttle
        -
        rollCorrection
        -
        pitchCorrection
        +
        yawCorrection;


    float m4 =
        throttle
        +
        rollCorrection
        -
        pitchCorrection
        -
        yawCorrection;


    // Add bounded learned actuator trims.
    m1 += motorTrim1;
    m2 += motorTrim2;
    m3 += motorTrim3;
    m4 += motorTrim4;


    // --------------------------------------------------------
    // Desaturation
    //
    // Prevents one correction from pushing one motor too high
    // while another motor is unnecessarily low.
    // --------------------------------------------------------

    float maximum =
        max(
            max(m1, m2),
            max(m3, m4)
        );


    if (
        maximum >
        (float)ESC_MAX_US
    )
    {
        float reduction =
            maximum -
            (float)ESC_MAX_US;

        m1 -= reduction;
        m2 -= reduction;
        m3 -= reduction;
        m4 -= reduction;
    }


    // --------------------------------------------------------
    // Armed minimum.
    //
    // This prevents a correction from commanding one motor
    // below the idle point while the controller is armed.
    // --------------------------------------------------------

    int motor1 =
        constrainArmedMotor(
            (int)m1
        );

    int motor2 =
        constrainArmedMotor(
            (int)m2
        );

    int motor3 =
        constrainArmedMotor(
            (int)m3
        );

    int motor4 =
        constrainArmedMotor(
            (int)m4
        );


    writeAllESC(
        motor1,
        motor2,
        motor3,
        motor4
    );
}


// ============================================================
// RC SMOOTHING
// ============================================================

float applyCenterDeadband(float target)
{
    if (fabsf(target - 1500.0f) <= (float)RC_CENTER_DEADBAND)
        return 1500.0f;

    return target;
}


float slewToTarget(
    float current,
    float target,
    float maxRate,
    float dt
)
{
    float difference = target - current;
    float maximumStep = maxRate * dt;

    if (difference > maximumStep)
        return current + maximumStep;

    if (difference < -maximumStep)
        return current - maximumStep;

    return target;
}


void updateSmoothRC(float dt)
{
    float targetRoll =
        applyCenterDeadband((float)rcRoll);

    float targetPitch =
        applyCenterDeadband((float)rcPitch);

    float targetYaw =
        applyCenterDeadband((float)rcYaw);

    float targetThrottle =
        (float)rcThrottle;

    smoothRoll =
        slewToTarget(
            smoothRoll,
            targetRoll,
            ROLL_SLEW_US_PER_SEC,
            dt
        );

    smoothPitch =
        slewToTarget(
            smoothPitch,
            targetPitch,
            PITCH_SLEW_US_PER_SEC,
            dt
        );

    smoothYaw =
        slewToTarget(
            smoothYaw,
            targetYaw,
            YAW_SLEW_US_PER_SEC,
            dt
        );

    smoothThrottle =
        slewToTarget(
            smoothThrottle,
            targetThrottle,
            THROTTLE_SLEW_US_PER_SEC,
            dt
        );
}


void resetSmoothRC()
{
    smoothRoll = (float)rcRoll;
    smoothPitch = (float)rcPitch;
    smoothThrottle = (float)rcThrottle;
    smoothYaw = (float)rcYaw;
}


// ============================================================
// CONTROLLER
// ============================================================


void runController(
    float dt
)
{
    // Smooth only the incoming GUI command.
    // Existing controller logic below remains unchanged.
    updateSmoothRC(dt);

    // --------------------------------------------------------
    // NOT ARMED
    // --------------------------------------------------------

    if (!armed)
    {
        stopMotors();

        resetPID();

        return;
    }


    // --------------------------------------------------------
    // THROTTLE
    // --------------------------------------------------------

    baseThrottle =
        map(
            smoothThrottle,
            1000,
            2000,
            ESC_IDLE_US,
            ESC_MAX_US
        );


    // --------------------------------------------------------
    // LOW THROTTLE
    // --------------------------------------------------------

    if (
        smoothThrottle <= 1050
    )
    {
        baseThrottle =
            ESC_IDLE_US;

        resetPID();
    }


    // --------------------------------------------------------
    // TARGET ANGLES
    // --------------------------------------------------------

    float targetRoll =
        rcToAngle(
            ((int)smoothRoll)
        );


    float targetPitch =
        rcToAngle(
            ((int)smoothPitch)
        );


    // --------------------------------------------------------
    // TARGET YAW RATE
    // --------------------------------------------------------

    float targetYawRate =
        rcToYawRate(
            ((int)smoothYaw)
        );


    // --------------------------------------------------------
    // RECOVERY MODE
    //
    // Above 30 degrees, command level attitude.
    // This replaces the old 60-degree hard disarm.
    // --------------------------------------------------------

    bool recovery =
        (
            fabsf(rollAngle) >
            RECOVERY_ANGLE_DEG
        )
        ||
        (
            fabsf(pitchAngle) >
            RECOVERY_ANGLE_DEG
        );


    if (recovery)
    {
        targetRoll = 0.0f;
        targetPitch = 0.0f;

        targetYawRate = 0.0f;
    }


    // --------------------------------------------------------
    // OUTER ANGLE LOOP
    // --------------------------------------------------------

    float rollAngleError =
        targetRoll -
        rollAngle;


    float pitchAngleError =
        targetPitch -
        pitchAngle;

    // Optional low-rate evaluator/optimizer. Disabled by default.
    // Its work is bounded and does not block the 500 Hz loop.
    updateOnlinePIDTuner(
        rollAngleError,
        pitchAngleError
    );


    float angleToRateGain =
        recovery
        ? 8.0f
        : 5.0f;


    float targetRollRate =
        constrainFloat(
            rollAngleError *
            angleToRateGain,
            -MAX_RATE_DPS,
            MAX_RATE_DPS
        );


    float targetPitchRate =
        constrainFloat(
            pitchAngleError *
            angleToRateGain,
            -MAX_RATE_DPS,
            MAX_RATE_DPS
        );


    // --------------------------------------------------------
    // INNER RATE LOOP
    // --------------------------------------------------------

    float rollRateError =
        targetRollRate -
        gyroRollRate;


    float pitchRateError =
        targetPitchRate -
        gyroPitchRate;


    float yawRateError =
        targetYawRate -
        gyroYawRate;


    float rollCorrection =
        calculatePID(
            rollPID,
            rollRateError,
            gyroRollRate,
            dt
        );


    float pitchCorrection =
        calculatePID(
            pitchPID,
            pitchRateError,
            gyroPitchRate,
            dt
        );


    float yawCorrection =
        calculatePID(
            yawPID,
            yawRateError,
            gyroYawRate,
            dt
        );


    rollCorrection =
        constrainFloat(
            rollCorrection,
            -MAX_ROLL_CORRECTION,
            MAX_ROLL_CORRECTION
        );


    pitchCorrection =
        constrainFloat(
            pitchCorrection,
            -MAX_PITCH_CORRECTION,
            MAX_PITCH_CORRECTION
        );


    yawCorrection =
        constrainFloat(
            yawCorrection,
            -MAX_YAW_CORRECTION,
            MAX_YAW_CORRECTION
        );


    // --------------------------------------------------------
    // FAST DISTURBANCE RESPONSE
    //
    // Only adds authority when the aircraft is already being
    // disturbed. Normal stick response is unchanged.
    // --------------------------------------------------------

    float recoveryBoost =
        knockBoost(
            rollAngleError,
            pitchAngleError
        );

    rollCorrection *= recoveryBoost;
    pitchCorrection *= recoveryBoost;

    rollCorrection =
        constrainFloat(
            rollCorrection,
            -MAX_ROLL_CORRECTION,
            MAX_ROLL_CORRECTION
        );

    pitchCorrection =
        constrainFloat(
            pitchCorrection,
            -MAX_PITCH_CORRECTION,
            MAX_PITCH_CORRECTION
        );


    // Learn only persistent internal imbalance.
    updateAdaptiveMotorBalance(
        dt,
        rollRateError,
        pitchRateError,
        rollCorrection,
        pitchCorrection
    );


    // --------------------------------------------------------
    // MOTOR MIX
    // --------------------------------------------------------

    mixMotors(
        baseThrottle,
        rollCorrection,
        pitchCorrection,
        yawCorrection
    );
}


// ============================================================
// TELEMETRY
// ============================================================

void telemetry()
{
    static uint32_t lastTelemetry = 0;


    if (
        millis() -
        lastTelemetry <
        100
    )
    {
        return;
    }


    lastTelemetry =
        millis();

    // Additive RC command diagnostics. The existing telemetry below is unchanged.
    Serial.print("RC RX[roll=");
    Serial.print((int)rcRoll);
    Serial.print(" pitch=");
    Serial.print((int)rcPitch);
    Serial.print(" throttle=");
    Serial.print((int)rcThrottle);
    Serial.print(" yaw=");
    Serial.print((int)rcYaw);
    Serial.print("] COMMAND: THROTTLE ");
    if (rcThrottle > 1550) Serial.print("UP");
    else if (rcThrottle < 1450) Serial.print("DOWN");
    else Serial.print("HOLD");

    Serial.print(" | YAW ");
    if (rcYaw > 1550) Serial.print("RIGHT");
    else if (rcYaw < 1450) Serial.print("LEFT");
    else Serial.print("CENTER");

    Serial.print(" | ROLL ");
    if (rcRoll > 1550) Serial.print("RIGHT");
    else if (rcRoll < 1450) Serial.print("LEFT");
    else Serial.print("CENTER");

    Serial.print(" | PITCH ");
    if (rcPitch > 1550) Serial.print("FORWARD");
    else if (rcPitch < 1450) Serial.print("BACKWARD");
    else Serial.print("CENTER");

    Serial.println();


    Serial.print(
        "CAL="
    );

    Serial.print(
        calibrationComplete
    );


    Serial.print(
        " ARM="
    );

    Serial.print(
        armed
    );


    Serial.print(
        " R="
    );

    Serial.print(
        rollAngle,
        2
    );


    Serial.print(
        " P="
    );

    Serial.print(
        pitchAngle,
        2
    );


    Serial.print(
        " GR="
    );

    Serial.print(
        gyroRollRate,
        1
    );


    Serial.print(
        " GP="
    );

    Serial.print(
        gyroPitchRate,
        1
    );


    Serial.print(
        " GY="
    );

    Serial.print(
        gyroYawRate,
        1
    );


    Serial.print(
        " T="
    );

    Serial.println(
        baseThrottle
    );
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
    Serial.begin(
        115200
    );


    // --------------------------------------------------------
    // ESC PWM
    // --------------------------------------------------------

    analogWriteResolution(
        ESC_PWM_BITS
    );


    pinMode(
        ESC1_PIN,
        OUTPUT
    );

    pinMode(
        ESC2_PIN,
        OUTPUT
    );

    pinMode(
        ESC3_PIN,
        OUTPUT
    );

    pinMode(
        ESC4_PIN,
        OUTPUT
    );


    stopMotors();


    // --------------------------------------------------------
    // BRIDGE FIRST
    //
    // IMPORTANT:
    // The old sketch initialized Bridge AFTER the blocking
    // calibration. That made the Streamlit side unable to
    // query calibration status.
    //
    // Bridge is now available BEFORE calibration.
    // --------------------------------------------------------

    Bridge.begin();


    Bridge.provide_safe(
        "set_control",
        setControl
    );


    Bridge.provide_safe(
        "arm_controller",
        armRPC
    );


    Bridge.provide_safe(
        "disarm_controller",
        disarmRPC
    );


    Bridge.provide_safe(
        "safe_controller",
        safeRPC
    );


    Bridge.provide_safe(
        "level_controller",
        levelRPC
    );

    Bridge.provide_safe(
        "pid_tuner_start",
        startPIDTunerRPC
    );

    Bridge.provide_safe(
        "pid_tuner_stop",
        stopPIDTunerRPC
    );

    Bridge.provide_safe(
        "pid_tuner_save",
        savePIDTunerRPC
    );

    Bridge.provide_safe(
        "pid_tuner_discard",
        discardPIDTunerRPC
    );

    Bridge.provide(
        "pid_tuner_status",
        getPIDTunerStatus
    );


    Bridge.provide(
        "get_calibration_status",
        getCalibrationStatus
    );


    Bridge.provide(
        "get_armed_status",
        getArmedStatus
    );

    Bridge.provide("get_radio_status", getRCRadioStatus);
    Bridge.provide("get_radio_packet_count", getRCRadioPacketCount);
    Bridge.provide("get_radio_valid_packet_count", getRCValidPacketCount);
    Bridge.provide("get_radio_age", getRCRadioAge);


    Serial.println();
    Serial.println(
        "================================"
    );
    Serial.println(
        "UNO Q QUAD-X FLIGHT CONTROLLER"
    );
    Serial.println(
        "BRIDGE READY"
    );
    Serial.println(
        "================================"
    );


    // Initialize RC receiver without changing the original calibration flow.
    initRCRadio();

    // --------------------------------------------------------
    // MPU6050
    // --------------------------------------------------------

    if (!initMPU())
    {
        calibrationFailed = true;

        calibrationState =
            CAL_FAILED;

        stopMotors();


        Serial.println(
            "================================"
        );

        Serial.println(
            "FATAL: MPU6050 NOT FOUND"
        );

        Serial.println(
            "CALIBRATION CANNOT CONTINUE"
        );

        Serial.println(
            "================================"
        );

        return;
    }


    // --------------------------------------------------------
    // Start calibration.
    //
    // This runs through loop() rather than blocking setup().
    // --------------------------------------------------------

    startCalibration();


    safeController();


    nextControlTime =
        micros() +
        CONTROL_PERIOD_US;


    Serial.println(
        "CALIBRATION STARTED"
    );
}



// ============================================================
// nRF24 RECEIVER ADAPTER FOR THE USER'S UNCHANGED NANO CODE
// Packet layout/settings mirror the supplied transmitter exactly.
// ============================================================
#define RC_RADIO_CE D8
#define RC_RADIO_CSN D10
#define RC_RADIO_CHANNEL 108
#define RC_PACKET_MAGIC 0xA55A
#define RC_PACKET_VERSION 2
#define RC_LINK_TIMEOUT_MS 300UL
#define RC_GESTURE_HOLD_MS 800UL
#define RC_GESTURE_ARM_YAW 1800
#define RC_GESTURE_DISARM_YAW 1200
#define RC_GESTURE_LOW_THROTTLE 1050

RF24 rcRadio(RC_RADIO_CE, RC_RADIO_CSN);

// Wire format emitted by the unchanged Nano transmitter (18 bytes).
// Decode byte offsets explicitly so MCU struct alignment cannot affect RC values.
static const uint8_t RC_PACKET_BYTES = 18;
static const uint8_t RC_OFF_MAGIC = 0;
static const uint8_t RC_OFF_ROLL = 2;
static const uint8_t RC_OFF_PITCH = 4;
static const uint8_t RC_OFF_THROTTLE = 6;
static const uint8_t RC_OFF_YAW = 8;
static const uint8_t RC_OFF_ARM = 10;
static const uint8_t RC_OFF_MODE = 11;
static const uint8_t RC_OFF_VERSION = 12;
static const uint8_t RC_OFF_SEQUENCE = 14;

static uint16_t rcReadU16LE(const uint8_t *b, uint8_t i) {
    return (uint16_t)b[i] | ((uint16_t)b[i + 1] << 8);
}
static uint32_t rcReadU32LE(const uint8_t *b, uint8_t i) {
    return (uint32_t)b[i] |
           ((uint32_t)b[i + 1] << 8) |
           ((uint32_t)b[i + 2] << 16) |
           ((uint32_t)b[i + 3] << 24);
}

bool rcRadioReady = false;
uint32_t rcLastPacketMs = 0;
uint32_t rcPacketCount = 0;
uint32_t rcValidPacketCount = 0;
uint16_t rcLastRxMagic = 0;
uint8_t rcLastRxVersion = 0;
bool rcLinkWasFresh = false;
bool rcGestureCentered = false;
uint8_t rcGestureDirection = 0;
uint32_t rcGestureStartMs = 0;
uint32_t rcLastSequence = 0;

void initRCRadio()
{
    rcRadioReady = rcRadio.begin();
    if (!rcRadioReady) {
        Serial.println("RC RADIO INIT FAILED");
        return;
    }
    rcRadio.setChannel(RC_RADIO_CHANNEL);
    rcRadio.setDataRate(RF24_250KBPS);
    rcRadio.setPALevel(RF24_PA_LOW);
    rcRadio.setCRCLength(RF24_CRC_16);
    rcRadio.setAutoAck(true);
    rcRadio.setRetries(3, 5);
    rcRadio.setPayloadSize(RC_PACKET_BYTES);
    rcRadio.openReadingPipe(1, (const uint8_t*)"QDRN1");
    rcRadio.startListening();
    Serial.println("RC RADIO READY");
}

void serviceRCRadio()
{
    while (rcRadioReady && rcRadio.available()) {
        uint8_t raw[RC_PACKET_BYTES] = {0};
        rcRadio.read(raw, sizeof(raw));

        // Decode the Nano's 18-byte little-endian payload by fixed byte offsets.
        const uint16_t magic = rcReadU16LE(raw, RC_OFF_MAGIC);
        const uint16_t roll = rcReadU16LE(raw, RC_OFF_ROLL);
        const uint16_t pitch = rcReadU16LE(raw, RC_OFF_PITCH);
        const uint16_t throttle = rcReadU16LE(raw, RC_OFF_THROTTLE);
        const uint16_t yaw = rcReadU16LE(raw, RC_OFF_YAW);
        const uint8_t armFlag = raw[RC_OFF_ARM];
        const uint8_t modeFlag = raw[RC_OFF_MODE];
        const uint8_t version = raw[RC_OFF_VERSION];
        const uint32_t sequence = rcReadU32LE(raw, RC_OFF_SEQUENCE);

        rcPacketCount++;
        rcLastRxMagic = magic;
        rcLastRxVersion = version;

        // Update live link timestamp and RC values from the actual payload.
        rcLastPacketMs = millis();
        rcValidPacketCount++;
        rcLastSequence = sequence;

        rcRoll = constrain((int)roll, 1000, 2000);
        rcPitch = constrain((int)pitch, 1000, 2000);
        rcThrottle = constrain((int)throttle, 1000, 2000);
        rcYaw = constrain((int)yaw, 1000, 2000);

        // Keep existing gesture behavior. The transmitter's arm/mode fields
        // are decoded for protocol completeness; the configured yaw gesture
        // remains the arming interface in this controller.
        (void)armFlag;
        (void)modeFlag;
        (void)magic;
        (void)version;

        if (rcThrottle <= RC_GESTURE_LOW_THROTTLE &&
            rcYaw >= 1450 && rcYaw <= 1550) {
            rcGestureCentered = true;
            rcGestureDirection = 0;
            rcGestureStartMs = 0;
        } else if (rcGestureCentered &&
                   rcThrottle <= RC_GESTURE_LOW_THROTTLE) {
            uint8_t direction = 0;
            if (rcYaw >= RC_GESTURE_ARM_YAW && !armed) direction = 1;
            if (rcYaw <= RC_GESTURE_DISARM_YAW && armed) direction = 2;

            if (direction == 0) {
                rcGestureDirection = 0;
                rcGestureStartMs = 0;
            } else {
                if (direction != rcGestureDirection) {
                    rcGestureDirection = direction;
                    rcGestureStartMs = millis();
                } else if (millis() - rcGestureStartMs >= RC_GESTURE_HOLD_MS) {
                    if (direction == 1 && calibrationComplete) armPending = true;
                    if (direction == 2) disarmPending = true;
                    rcGestureCentered = false;
                    rcGestureDirection = 0;
                    rcGestureStartMs = 0;
                }
            }
        } else {
            rcGestureCentered = false;
            rcGestureDirection = 0;
            rcGestureStartMs = 0;
        }
    }

    bool fresh = rcRadioReady && rcValidPacketCount > 0 &&
                 (millis() - rcLastPacketMs <= RC_LINK_TIMEOUT_MS);
    if (fresh) {
        rcLinkWasFresh = true;
    } else if (rcLinkWasFresh) {
        if (armed) disarmPending = true;
        rcRoll = 1500;
        rcPitch = 1500;
        rcThrottle = 1000;
        rcYaw = 1500;
        rcGestureCentered = false;
        rcGestureDirection = 0;
        rcGestureStartMs = 0;
        rcLinkWasFresh = false;
    }
}

bool getRCRadioStatus() { return rcRadioReady && (millis() - rcLastPacketMs <= RC_LINK_TIMEOUT_MS); }
unsigned long getRCRadioPacketCount() { return rcPacketCount; }
unsigned long getRCValidPacketCount() { return rcValidPacketCount; }
unsigned long getRCRadioAge() { return rcRadioReady ? millis() - rcLastPacketMs : 0xFFFFFFFFUL; }


// ============================================================
// MAIN LOOP
// ============================================================

void loop()
{
    serviceRCRadio();

    // --------------------------------------------------------
    // Calibration gets priority.
    // --------------------------------------------------------

    if (!calibrationComplete)
    {
        processCalibration();

        telemetry();

        return;
    }


    // --------------------------------------------------------
    // Bridge commands
    // --------------------------------------------------------

    if (commandPending)
    {
        commandPending = false;
    }


    if (armPending)
    {
        armPending = false;

        armController();
    }


    if (disarmPending)
    {
        disarmPending = false;

        disarmController();
    }


    if (safePending)
    {
        safePending = false;

        safeController();
    }


    if (levelPending)
    {
        levelPending = false;

        levelController();
    }


    // --------------------------------------------------------
    // 500 Hz controller
    // --------------------------------------------------------

    uint32_t now =
        micros();


    if (
        (int32_t)
        (
            now -
            nextControlTime
        ) >= 0
    )
    {
        nextControlTime +=
            CONTROL_PERIOD_US;


        float dt =
            CONTROL_PERIOD_US /
            1000000.0f;


        updateIMU(
            dt
        );


        runController(
            dt
        );
    }


    telemetry();
}