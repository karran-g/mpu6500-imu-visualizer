//
// debug_print.ino: boot-time data printed over serial during setup().
// Not part of the angle stream, the renderer skips these lines because they are not numeric.
//


// Function to print the min, max and avg per axis from an AxisStats array (used for both 'before' and 'after').
// Raw counts are scaled here: accel in g, gyro in deg/s (bias not removed).
void printAxisStats(const char* listName, AxisStats stats[]) {
    Serial.print("=== AxisStats: ");
    Serial.print(listName);
    Serial.println(" ===");

    // Accel, g
    for (int i = IDX_AX; i <= IDX_AZ; i++) {
        if (stats[i].count > 0) {  // no samples collected: skip, avg would divide by 0
            Serial.print("Index [");
            Serial.print(i);
            Serial.print("] ");
            Serial.print("Min: ");
            Serial.print(stats[i].min / ACC_LSB_PER_G);
            Serial.print(" | Max: ");
            Serial.print(stats[i].max / ACC_LSB_PER_G);
            Serial.print(" | Avg: ");
            Serial.print(stats[i].sum / (float)stats[i].count / ACC_LSB_PER_G);
            Serial.println();
        }
    }
    Serial.println();

    // Gyro, deg/s
    for (int i = IDX_GX; i <= IDX_GZ; i++) {
        if (stats[i].count > 0) {
            Serial.print("Index [");
            Serial.print(i);
            Serial.print("] ");
            Serial.print("Min: ");
            Serial.print(stats[i].min / GYRO_LSB_PER_DPS);
            Serial.print(" | Max: ");
            Serial.print(stats[i].max / GYRO_LSB_PER_DPS);
            Serial.print(" | Avg: ");
            Serial.print(stats[i].sum / (float)stats[i].count / GYRO_LSB_PER_DPS);
            Serial.println();
        }
    }
    Serial.println();
}

// Function to print the config table: register, value, write status and readback result for each entry.
// Status is the endTransmission code (0 = success, 0xFF/255 = never written).
void printConfigRegisters(configReg configs[], int size) {
    Serial.println("=== Config Registers ===");

    for (int i = 0; i < size; i++) {
        Serial.print("Index [");
        Serial.print(i);
        Serial.print("] ");

        // HEX to match the register map (e.g. 0x1B)
        Serial.print("Reg: 0x");
        Serial.print(configs[i].reg, HEX);
        Serial.print(" | Val: 0x");
        Serial.print(configs[i].val, HEX);

        Serial.print(" | Status: ");
        Serial.print(configs[i].status);
        Serial.print(" | valCheck: ");
        Serial.println(configs[i].valCheck ? "true" : "false");
    }
    Serial.println();
}

// Function to print a 3-value gyro list (bias, diff or the corrected average).
// Expects °/s, so rad/s values have to be converted before the call.
void printGyro(const char* listName, float* bias) {
    Serial.print("=== Gyro List: ");
    Serial.print(listName);
    Serial.println(" ===");
    Serial.print("gx  :");
    Serial.print(bias[AXIS_X]);
    Serial.println();
    Serial.print("gy  :");
    Serial.print(bias[AXIS_Y]);
    Serial.println();
    Serial.print("gz  :");
    Serial.print(bias[AXIS_Z]);
    Serial.println();
}
// Will work on it if needed
void printCorrected(const char* listName, float *list){

}