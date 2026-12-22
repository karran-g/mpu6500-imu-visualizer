//
// mpu6500.ino: everything that talks to the MPU-6500 itself.
// Config: writes the register table and verifies it by reading back.
// Sensor reads: one 14-byte burst from ACCEL_XOUT_H, scaled to g and to rad/s with and without bias(2 versions).
// Bias calibration: two half-means at rest, so if they differ by > 0.1 °/s the board moved, so retry.
// also some relevant averaging functions.
//


// Function to collect and store the min, max and sum(to compute avg) stats from a raw list for each axis over n iterations.
bool collectStats(uint8_t address, AxisStats *sample, uint16_t n) {
    int16_t raw[6];
    uint16_t i = 0;
    int attempts = 0;  // For failure case when I2C does not respond within 2n attempts
    while (i < n) {
        if (readMotion(address, raw)) {
            for (int j = 0; j < 6; j++) {
                if (raw[j] < sample[j].min) sample[j].min = raw[j];
                if (raw[j] > sample[j].max) sample[j].max = raw[j];
                sample[j].sum += raw[j];
                sample[j].count += 1;
            }
            i++;
        }
        attempts++;
        if (attempts > n * 2) break;  // Dead I2c Failsafe.
        delay(10);                    // Sampling faster than ODR = 100hz can cause the samples to distort the stats .
    }
    return (i == n);  // Checks if (the number of samples collected = the number of samples needed), within 2n attemtps.
}
// Function to fill a raw list from the Burst read buffer.
// Burst layout : 0-5 -> Accel; 6-7 -> Temp(skipped); 8-14 -> Gyro
bool readMotion(uint8_t address, int16_t *raw) {
    uint8_t buffer[14];
    if (!readRegBurst(address, 0x3B, buffer, sizeof(buffer))) return false;  // ACCEL_XOUT_H, start of the 14-byte burst
    raw[IDX_AX] = ((int16_t)buffer[0] << 8 | buffer[1]);
    raw[IDX_AY] = ((int16_t)buffer[2] << 8 | buffer[3]);
    raw[IDX_AZ] = ((int16_t)buffer[4] << 8 | buffer[5]);
    raw[IDX_GX] = ((int16_t)buffer[8] << 8 | buffer[9]);
    raw[IDX_GY] = ((int16_t)buffer[10] << 8 | buffer[11]);
    raw[IDX_GZ] = ((int16_t)buffer[12] << 8 | buffer[13]);
    return true;
}
// Function to write the config values to their registers and store the endTransmission status for each reg
void config(uint8_t address, configReg *r, uint8_t num) {
    for (int i = 0; i < num; i++) {
        r[i].status = writeRegByte(address, r[i].reg, r[i].val);
    }
}
// Function to chekc if config values were written properly and updating their valCheck
bool verifyConfig(uint8_t address, configReg *r, uint8_t num) {
    for (int i = 0; i < num; i++) {
        r[i].valCheck = false;  // already initliased in configRegisters in global but I kept it incase I have to call this function later on.
        if (r[i].status == 0) {
            uint8_t v;
            bool checkVal = readReg(address, r[i].reg, &v);
            if (checkVal) r[i].valCheck = v == r[i].val;
        }
    }
    // Reason for doing it in second loop so that the entire configRegisters table is updated and can be printed to see where the issues lie.
    for (int i = 0; i < num; i++) {
        if (r[i].valCheck == false) return false;
    }
    return true;
}
// Computes 2 lists containing mean values for gx,gy and gz of n samples and converts the values to deg/s, used for gyro bias calc.
bool computeMeans(uint8_t address, float *out1, float *out2, uint16_t n) {
    AxisStats sample1[6], sample2[6];
    bool sample1Check = collectStats(address, sample1, n);
    bool sample2Check = collectStats(address, sample2, n);
    if (sample1Check && sample2Check) {
        for (int i = IDX_GX; i <= IDX_GZ; i++) {
            out1[i - IDX_GX] = sample1[i].sum / (float)sample1[i].count / GYRO_LSB_PER_DPS;  // from 3 to 5 in sample and 0 to 2 in out.
            out2[i - IDX_GX] = sample2[i].sum / (float)sample2[i].count / GYRO_LSB_PER_DPS;
        }
        return true;
    }
    return false;
}
// Function to compute the bias and diff and return a flag for whether the bias list gets computed properly
// Noise is zero-mean, so averaging shrinks it to σ/√n; subtracting the two half-means cancels the bias exactly and leaves only ~σ_D of noise.
// Motion is not zero-mean, so it survives both the averaging and the subtraction.
// 0.1 °/s sits far above σ_D but below any real nudge.
BiasResult checkBias(uint8_t address, float *bias, float *diff, uint16_t n) {
    float mean1[3], mean2[3];
    bool biasCheck = computeMeans(address, mean1, mean2, n);
    if (biasCheck) {
        for (int i = AXIS_X; i <= AXIS_Z; i++) {
            diff[i] = fabsf(mean1[i] - mean2[i]);  // difference of 2 means
        }
        for (int i = AXIS_X; i <= AXIS_Z; i++) {
            if (!(diff[i] < BIAS_MOVED_THRESH_HOLD)) return BIAS_MOVED;  // This means the board is not statitonary during bias calc.
        }
        for (int i = AXIS_X; i <= AXIS_Z; i++) {
            bias[i] = (mean1[i] + mean2[i]) / 2.0f;
        }
        return BIAS_OK;  // no issues
    }
    return BIAS_BUS_FAILED;  // bias calc failed because bus may be dead
}
// Corrected raw values with their actual units after scaling and converting to rad/s
bool readCorrected(uint8_t address, float *out, const float *bias) {
    int16_t raw[6];
    bool motion = readMotion(address, raw);
    if (motion) {
        out[IDX_AX] = raw[IDX_AX] / ACC_LSB_PER_G;
        out[IDX_AY] = raw[IDX_AY] / ACC_LSB_PER_G;
        out[IDX_AZ] = raw[IDX_AZ] / ACC_LSB_PER_G;
        out[IDX_GX] = (raw[IDX_GX] / GYRO_LSB_PER_DPS - bias[AXIS_X]) * DEG2RAD;  // Bias in deg/s, converted to rad/s
        out[IDX_GY] = (raw[IDX_GY] / GYRO_LSB_PER_DPS - bias[AXIS_Y]) * DEG2RAD;
        out[IDX_GZ] = (raw[IDX_GZ] / GYRO_LSB_PER_DPS - bias[AXIS_Z]) * DEG2RAD;
        return true;
    }
    return false;
}
// Avg values after removing the bias
bool avgSample(uint8_t address, const float *bias, float *avg, uint16_t n) {
    for (int j = 0; j < 6; j++) avg[j] = 0.0f; // To zero the avg list
    float out[6];
    uint16_t i = 0;
    int attempts = 0;
    while (i < n) {
        if (readCorrected(address, out, bias)) {
            for (int j = 0; j < 6; j++) {
                avg[j] += (out[j] - avg[j]) / (i + 1);  //formula for running avg with just one variable
            }
            i++;
        }
        attempts++;
        if (attempts > n * 2) break;  // Dead I2c Failsafe.
        delay(10);                    // Sampling faster than ODR = 100hz can cause the samples to distort the stats .
    }

    return (i == n);  // Checks if (the number of samples collected = the number of samples needed), within 2n attemtps.
}
