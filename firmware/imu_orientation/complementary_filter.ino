void accelAngles(const float *s, float *roll, float *pitch) {
    *roll = atan2f(s[1], s[2]);
    *pitch = atan2f(-s[0], sqrtf(s[1] * s[1] + s[2] * s[2]));
}
float angleWrap(float angle) {
    if (angle > PI) return angle - 2.0f * PI;
    if (angle < -PI) return angle + 2.0f * PI;
    return angle;
}

float gimbalLock(float angle, float rangeEnd) {
    float threshold;
    threshold = angle > 0 ? rangeEnd * (PI / 180) : -rangeEnd * (PI / 180);
    if (fabsf(angle) > fabsf(threshold)) angle = threshold;
    return angle;
}

void calcUncorrectedAngles(const float *sample, float *gyroEst, float *accEst, float rAcc, float pAcc, float dt) {
    float gimbalPitch = gimbalLock(gyroEst[1], 85.0f);
    float rollRate = sample[3] + (sinf(gyroEst[0]) * tanf(gimbalPitch) * sample[4]) + (cosf(gyroEst[0]) * tanf(gimbalPitch) * sample[5]);
    float pitchRate = (cosf(gyroEst[0]) * sample[4]) - (sinf(gyroEst[0]) * sample[5]);

    gyroEst[0] = angleWrap(gyroEst[0] + rollRate * dt);
    gyroEst[1] = gimbalLock(gyroEst[1] + pitchRate * dt, 90.0f);

    accEst[0] = rAcc;
    accEst[1] = pAcc;

}

bool complementaryInit(uint8_t address, float *est, float *gyroEst, float *bias) {
    float sample[6];
    float rollAccel, pitchAccel;

    if (avgSample(address, bias, sample, 100)) {
        //Accel angle calc
        accelAngles(sample, &rollAccel, &pitchAccel);
        //
        //Setting the accel angles as the roll and pitch estimates to start with
        est[0] = rollAccel;
        est[1] = pitchAccel;
        //
        //Same for gyro only path
        gyroEst[0] = rollAccel;
        gyroEst[1] = pitchAccel;
        //
        return true;
    }
    return false;
}

void complementaryFilter(uint8_t address, float *est,  float *gyroEst, float *accEst,float *bias, uint32_t *times, int *fails, int *failFlag, float accWeight) {
    float sample[6];
    float eulerRates[3];
    float rollAccel, pitchAccel;
    times[1] = micros();
    times[2] = (times[1] - times[0]);
    float delta = times[2] / 1000000.0f;
    if (readCorrected(address, sample, bias)) {
        // Accel angle
        accelAngles(sample, &rollAccel, &pitchAccel);
        //
        // rate conversion using the sample and the estimates from filter Init.
        float gimbalPitch = gimbalLock(est[1], 85.0f);
        eulerRates[0] = sample[3] + (sinf(est[0]) * tanf(gimbalPitch) * sample[4]) + (cosf(est[0]) * tanf(gimbalPitch) * sample[5]);
        eulerRates[1] = (cosf(est[0]) * sample[4]) - (sinf(est[0]) * sample[5]);
        eulerRates[2] = ((sinf(est[0]) * sample[4]) + (cosf(est[0]) * sample[5])) / cosf(gimbalPitch);
        //
        if (delta < 0.1f) {
            //Uncorrected values for the visualisation
            calcUncorrectedAngles(sample, gyroEst, accEst, rollAccel, pitchAccel,delta);

            //Prediction for estimate angles
            float rollGyro = est[0] + eulerRates[0] * delta;
            float pitchGyro = est[1] + eulerRates[1] * delta;
            //
            //Blend
            float rollDiff = angleWrap(rollAccel - rollGyro);
            est[0] = angleWrap(rollGyro + accWeight * rollDiff);
            est[1] = gimbalLock(pitchGyro + accWeight * (pitchAccel - pitchGyro), 90.0f);
            est[2] = angleWrap(est[2] + eulerRates[2] * delta);
            //

            *failFlag = 0;
        }
        times[0] = times[1];

    } else {
        if (delta > 0.1f) *failFlag = 1;
        (*fails)++;
    }
}