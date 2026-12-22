//
// complementary_filter.ino: roll/pitch/yaw estimation from bias-corrected IMU samples.
// All angles are in radians. Conversion to degrees happens only at the serial print.
// Fused path: gyro prediction blended with accel angles (weight=accWeight).
// Comparison paths for the renderer: gyro-only integration and raw accel angles.
// Yaw has no absolute reference, so it drifts.
//


// Function to calculate angles using accel only values from the gravity direction alone. Valid only when the board is not accelerating.
void accelAngles(const float *s, float *roll, float *pitch) {
    *roll = atan2f(s[IDX_AY], s[IDX_AZ]);
    *pitch = atan2f(-s[IDX_AX], sqrtf(s[IDX_AY] * s[IDX_AY] + s[IDX_AZ] * s[IDX_AZ]));
}
// Function to wrap angles over the +/- PI rad boundary(ensures the angles lie in the range : -180 to 180)
// one correction is enough since one step always < 2*Pi
float angleWrap(float angle) {
    if (angle > PI) return angle - 2.0f * PI;
    if (angle < -PI) return angle + 2.0f * PI;
    return angle;
}
// Function to clamp the pitch(rad) at a chosen boundary(deg) near +/- 90 deg. Each call mentions reason.
float gimbalLockClamp(float angle, float rangeEnd) {
    float threshold;
    threshold = angle > 0 ? rangeEnd * DEG2RAD : -rangeEnd * DEG2RAD;
    if (fabsf(angle) > fabsf(threshold)) angle = threshold;
    return angle;
}
// Function to calculate just the unblended gyro and accel values. Used to show the comparison in the visualiser.
// each Step : Advances the gyro-only estimate by one step and stores the raw Accel values.
void calcUnblendedAngles(const float *sample, float *gyroEst, float *accEst, float rAcc, float pAcc, float dt) {
    // body rates, rad/s
    float p = sample[IDX_GX];
    float q = sample[IDX_GY];
    float r = sample[IDX_GZ];

    float sinR = sinf(gyroEst[ROLL]);
    float cosR = cosf(gyroEst[ROLL]);
    float tanP = tanf(gimbalLockClamp(gyroEst[PITCH], 85.0f)); // 85°: keeps tan(pitch) finite

    float rollRate = p + sinR * tanP * q + cosR * tanP * r;
    float pitchRate = cosR * q - sinR * r;

    gyroEst[ROLL] = angleWrap(gyroEst[ROLL] + rollRate * dt);
    gyroEst[PITCH] = gimbalLockClamp(gyroEst[PITCH] + pitchRate * dt, 90.0f); // 90°: pitch range limit
    accEst[ROLL] = rAcc;
    accEst[PITCH] = pAcc;
}
// Function to init the Complementary filter: calcs the starting accel angles over 100 samples and passes them to all gyro est arrays
// Returns false if the bus failed during averaging.
bool complementaryInit(uint8_t address, float *est, float *gyroEst, float *bias) {
    float sample[6];
    float rollAccel, pitchAccel;

    if (avgSample(address, bias, sample, 100)) {
        //Accel angle calc
        accelAngles(sample, &rollAccel, &pitchAccel);
        //
        //Setting the accel angles as the roll and pitch estimates to start the filter with
        est[ROLL] = rollAccel;
        est[PITCH] = pitchAccel;
        //
        //Similar for gyro only path, starts at the same point
        gyroEst[ROLL] = rollAccel;
        gyroEst[PITCH] = pitchAccel;
        //
        return true;
    }
    return false;
}
// The complementary filter
// One filter step: read a sample, convert body rates to Euler rates, predict with the gyro, pulls roll/pitch toward the accel angles
// by accWeight, integrates yaw.
// On a failed read or a gap >= 100 ms the estimates retain the prev value and the fail flag changes
void complementaryFilter(uint8_t address, float *est, float *gyroEst, float *accEst, float *bias, uint32_t *times, int *fails, int *failFlag, float accWeight) {
    float sample[6];
    float eulerRates[3];
    float rollAccel, pitchAccel;
    // dt is measured, never assumed. TIME_PREV only advances after a good read, so dt keeps growing during an outage and the gap check can catch it.
    times[TIME_CURRENT] = micros();
    times[TIME_DELTA] = times[TIME_CURRENT] - times[TIME_PREV];
    float deltaT = times[TIME_DELTA] / 1000000.0f; // microSec to Sec conversion

    if (readCorrected(address, sample, bias)) {
        // Accel angle
        accelAngles(sample, &rollAccel, &pitchAccel);
        
        // Body rates
        float p = sample[IDX_GX];
        float q = sample[IDX_GY];
        float r = sample[IDX_GZ];  

        // Body rates to Euler rates(ZYX) conversion, using the current est's roll and pitch
        float gimbalPitch = gimbalLockClamp(est[PITCH], 85.0f);

        float sinR = sinf(est[ROLL]);
        float cosR = cosf(est[ROLL]);
        float tanP = tanf(gimbalPitch);
        float cosP = cosf(gimbalPitch);

        eulerRates[ROLL] = p + sinR * tanP * q + cosR * tanP * r;
        eulerRates[PITCH] = cosR * q - sinR * r;
        eulerRates[YAW] = (sinR * q + cosR * r) / cosP;

        // Filter step : Predict and blend 
        // Gap check: integrate only if dt < DT_MAX(100 ms), otherwise the rates are stale
        if (deltaT < DT_MAX) {
            //Unblended values for the visualisation
            calcUnblendedAngles(sample, gyroEst, accEst, rollAccel, pitchAccel, deltaT);

            //Prediction for estimate angles
            float rollGyro = est[ROLL] + eulerRates[ROLL] * deltaT;
            float pitchGyro = est[PITCH] + eulerRates[PITCH] * deltaT;

            //Blend towards the accel angles.
            //roll difference and roll itself is wrapped so that it takes the short way around +/-PI rad boundary
            float rollDiff = angleWrap(rollAccel - rollGyro);
            est[ROLL] = angleWrap(rollGyro + accWeight * rollDiff); 
            est[PITCH] = gimbalLockClamp(pitchGyro + accWeight * (pitchAccel - pitchGyro), 90.0f); // 90°: pitch range limit
            est[YAW] = angleWrap(est[YAW] + eulerRates[YAW] * deltaT); // no accel correction possible for yaw
            //
            *failFlag = 0;
        }
        times[TIME_PREV] = times[TIME_CURRENT];

    } else {
        if (deltaT > DT_MAX) *failFlag = 1; // out for > DT_MAX(100 ms): angles are stale and flag change(handled in the vis layer)
        (*fails)++;
    }
}