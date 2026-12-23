//
// imu_orientation.ino: main file. Globals shared by all tabs, setup() and loop().
// setup(): bus check -> reset -> config -> gyro bias calibration -> filter init. Any failure stops here with a message.
// loop(): one filter step, then one line over serial at ~90 Hz, angles in degrees:
//         roll,pitch,yaw,gyroRoll,gyroPitch,accRoll,accPitch,flag
// All globals live here because Arduino joins the tabs with the main file first.
//


//---imports---
#include <Wire.h>

// --- Hardware ---
// constexpr - Guaranteed to be initialized at compile time.
constexpr uint8_t add = 0x68;  // mpu6500 i2c address (AD0 to GND)
constexpr uint8_t sda = 4;     // GPIO4
constexpr uint8_t scl = 5;     // GPIO5


// --- Scale factors and unit conversion ---
constexpr float ACC_LSB_PER_G = 16384.0f;   // ±2 g range
constexpr float GYRO_LSB_PER_DPS = 131.0f;  // ±250 °/s range
constexpr float DEG2RAD = PI / 180.0f;
constexpr float RAD2DEG = 180.0f / PI;


// --- Array indices ---
// 6-value arrays: raw, sample, out, avg
enum AxisIdx { IDX_AX,
               IDX_AY,
               IDX_AZ,
               IDX_GX,
               IDX_GY,
               IDX_GZ };
// 3-value gyro arrays: bias, diff, mean
enum Axis3 { AXIS_X,
             AXIS_Y,
             AXIS_Z };
// Time array: times
enum TimeIdx { TIME_PREV,
               TIME_CURRENT,
               TIME_DELTA };
// Angle and angle rate arrays: est, eulerRates. gyroEst and accEst only have ROLL and PITCH, never index them with YAW.
enum Angles { ROLL,
              PITCH,
              YAW };


// --- Register config ---
struct configReg {
    uint8_t reg;
    uint8_t val;
    uint8_t status;  // endTransmission code of the write, 0xFF = not written yet
    bool valCheck;   // true if the readback matched val
};

configReg configRegisters[5] = {
    { 0x1B, 0x00, 0xFF, false },  // GYRO_CONFIG: ±250 °/s, DLPF enabled
    { 0x1C, 0x00, 0xFF, false },  // ACCEL_CONFIG: ±2 g
    { 0x1A, 0x03, 0xFF, false },  // CONFIG: gyro DLPF 41 Hz, 1 kHz internal rate
    { 0x1D, 0x03, 0xFF, false },  // ACCEL_CONFIG2: accel DLPF 41 Hz
    { 0x19, 0x09, 0xFF, false },  // SMPLRT_DIV: 1 kHz / (1 + 9) = 100 Hz ODR
};
constexpr uint8_t NUM_CONFIGS = sizeof(configRegisters) / sizeof(configRegisters[0]);


// --- Sample statistics (before/after config comparison, also used for the bias calc) ---
struct AxisStats {
    int16_t min = INT16_MAX;  // start at the opposite extreme so the first sample always replaces it
    int16_t max = INT16_MIN;
    int32_t sum = 0;
    int count = 0;
};
AxisStats before[6], after[6];


// --- Gyro bias calibration ---
enum BiasResult : int8_t { BIAS_OK,            // Everything is good
                           BIAS_MOVED,         // Board was not stationary during the calc
                           BIAS_BUS_FAILED };  // Too many failed reads, bus may be dead

float gyroBias[3];                              // Bias for each gyro axis, °/s
float diff[3];                                  // Difference of the two half-means for each axis, °/s
constexpr float BIAS_MOVED_THRESH_HOLD = 0.1f;  // Max allowed diff in °/s, above it the board counts as moved


// --- Complementary filter ---
constexpr float ACC_WEIGHT = 0.04f;  // Share of the accel angle in each blend step
constexpr float DT_MAX = 0.1f;       // Max time gap in s allowed between 2 successful reads

float estAngles[3] = { 0.0, 0.0, 0.0 };  // Fused estimate, rad
float gyroEst[2] = { 0, 0 };             // Gyro-only estimate, rad
float accEst[2] = { 0, 0 };              // Raw accel angles, rad

uint32_t times[3] = { 0 /*prevTime*/, 0 /*currentTime*/, 0 /*dt*/ };  // µs
int failedAttempts = 0;                                               // Total failed reads since boot
int failFlag;                                                         // 1 = no good read for > 100 ms, angles are stale. Keeps its value between loop() calls


// --- Serial output, degrees ---
float roll, pitch, yaw, rollGyroOnly, pitchGyroOnly, rollAccelOnly, pitchAccelOnly;


void setup() {
    //Start serial; baud rate = 115,200
    Serial.begin(115200);
    Serial.println("boot");
    //Start I2C communication with clock speed = 100000 (100kHz)
    Wire.begin(sda, scl);
    Wire.setClock(100000);  //100kHz
    //--------------------------------------------------------------------------------------------------------------------------------------
    // ---Bus Check ---
    i2cScan();
    //i2cHealthCheck(add, 0x75, 0x70);  // never returns, WHO_AM_I = 0x70
    //Read WHO_AM_I register. (Has to be 0x70)
    uint8_t id;
    bool check = readReg(add, 0x75, &id);
    if (check) {
        if (id != 0x70) {
            Serial.printf("WHO AM I Check failed, MPU WHO_AM_I = 0x%02X\n", id);
            while (true) delay(1000);
        } else {
            Serial.printf("MPU WHO_AM_I = 0x%02X\n", id);
        }
    } else {
        Serial.printf("Bus dead or no response at 0x68!\n");
        while (true) delay(1000);
    }
    //--------------------------------------------------------------------------------------------------------------------------------------
    // --- Reset and clock select ---
    uint8_t resetStatus = writeRegByte(add, 0x6B, 0x80);  // PWR_MGMT_1: DEVICE_RESET, all registers back to default
    if (resetStatus != 0) {
        Serial.printf("Device not reset, Transmission error type = %u\n", resetStatus);  //print what transmission error took place
        while (true) delay(1000);
    }
    delay(100);                                         // Wait for the reset to finish
    uint8_t clkStatus = writeRegByte(add, 0x6B, 0x01);  //Write 1 to CLKSEL in PWR_MGMT_1, selects the auto-select PLL source, else 20MHz RC clock.
    if (clkStatus != 0) {
        Serial.printf("Clock not chosen, Transmission error type = %u\n", clkStatus);  //same as reset
        while (true) delay(1000);
    }
    delay(100);

    //--------------------------------------------------------------------------------------------------------------------------------------
    //---Register config and Sample Run for seeing how config registers affect the values---
    //200 samples Before
    bool beforeCheck = collectStats(add, before, 200);
    printAxisStats("Before", before);
    if (!beforeCheck) {
        Serial.printf("Before run incomplete: %d/200 samples, I2C unreliable\n", before[0].count);
        while (true) delay(1000);
    }

    //config registers: write and verify
    config(add, configRegisters, NUM_CONFIGS);
    bool configCheck = verifyConfig(add, configRegisters, NUM_CONFIGS);
    printConfigRegisters(configRegisters, NUM_CONFIGS);
    if (!configCheck) {
        Serial.println("The config registers were not written properly !!");
        while (true) delay(1000);
    }

    //200 samples After
    bool afterCheck = collectStats(add, after, 200);
    printAxisStats("After", after);
    if (!afterCheck) {
        Serial.printf("After run incomplete: %d/200 samples, I2C unreliable\n", after[0].count);
        while (true) delay(1000);
    }

    //--------------------------------------------------------------------------------------------------------------------------------------
    // --- Gyro bias calibration, board must be still ---
    BiasResult flagBias = checkBias(add, gyroBias, diff, 100);  // compute and check bias over 2 x 100 samples
    uint8_t attempts = 0;
    while (flagBias == BIAS_MOVED && attempts < 5) {

        Serial.println("The board must be kept still for the biases to be computed!!");
        printGyro("Diff", diff);
        delay(1500);
        flagBias = checkBias(add, gyroBias, diff, 100);
        attempts++;
    }
    if (flagBias == BIAS_MOVED) {
        Serial.println("Gyro noise still not stable!!");
        while (true) delay(1000);
    } else if (flagBias == BIAS_BUS_FAILED) {
        Serial.print("Count mismatch, bus may be ded!!\n");
        while (true) delay(1000);
    } else if (flagBias == BIAS_OK) {
        printGyro("Bias", gyroBias);
    }

    //--------------------------------------------------------------------------------------------------------------------------------------
    //---Avg sample run after removing Bias, gyro avg at rest should be ~0---
    float avg[6] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    bool biasSample = avgSample(add, gyroBias, avg, 100);  //compute avg without bias over 100 runs
    if (!biasSample) {
        Serial.printf("Sample run incomplete : attempts exceeded 2*n!!\n");
        while (true) delay(1000);
    }
    for (int i = IDX_GX; i <= IDX_GZ; i++) avg[i] *= RAD2DEG;  // rad/s -> °/s
    printGyro("Corrected", avg + IDX_GX);                      //avg +IDX_GX is pointer to avg[3](pointer decay)

    //--------------------------------------------------------------------------------------------------------------------------------------
    // --- Filter init: start angles from the accel, up to 10 retries ---
        uint8_t attemptsInit = 0;
        bool filterInitCheck = complementaryInit(add, estAngles, gyroEst, gyroBias);
        while (attemptsInit <= 10) {
            if (!filterInitCheck && attemptsInit < 10) {
                Serial.printf("Filter Init not yet done trying again\n");
                filterInitCheck = complementaryInit(add, estAngles, gyroEst, gyroBias);
                attemptsInit++;
            } else if (!filterInitCheck && attemptsInit >= 10) {
                Serial.printf("Init not done estimated accel angles cannot be computed, i2c unstable.\n");
                while (true) delay(1000);
            } else {
                Serial.printf("Filter Init done.\n");
                break;
            }
        }
    //--------------------------------------------------------------------------------------------------------------------------------------

    times[TIME_PREV] = micros();
}

void loop() {
    complementaryFilter(add, estAngles, gyroEst, accEst, gyroBias, times, &failedAttempts, &failFlag, ACC_WEIGHT);
    delay(10);  // Matches the 100 Hz ODR, read and print time bring the loop to ~90 Hz
    // rad to degrees, only for the output
    roll = estAngles[ROLL] * RAD2DEG;
    pitch = estAngles[PITCH] * RAD2DEG;
    yaw = estAngles[YAW] * RAD2DEG;

    rollGyroOnly = gyroEst[ROLL] * RAD2DEG;
    pitchGyroOnly = gyroEst[PITCH] * RAD2DEG;

    rollAccelOnly = accEst[ROLL] * RAD2DEG;
    pitchAccelOnly = accEst[PITCH] * RAD2DEG;


    Serial.printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d\n", roll, pitch, yaw, rollGyroOnly, pitchGyroOnly, rollAccelOnly, pitchAccelOnly, failFlag);
    //Serial.printf("fails: %d\n", failedAttempts); //for debugging
}