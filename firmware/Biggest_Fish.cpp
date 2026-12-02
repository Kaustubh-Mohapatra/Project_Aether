#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_QMC5883P.h>

#define SD_CS 5
#define BMP_CS 4

Adafruit_MPU6050 mpu;
Adafruit_BMP280 bmp(BMP_CS);
Adafruit_QMC5883P mag;
File logFile;

// Shared snapshot: Core 1 publishes flight data, Core 0 logs it.
#pragma pack(push,1)

struct LogHeader
{
    char signature[8];
    uint32_t version;
    uint32_t startTime;
};

struct FlightData
{
    uint32_t timestamp;

    float ax;
    float ay;
    float az;

    float gx;
    float gy;
    float gz;

    float mx;
    float my;
    float mz;

    float q0;
    float q1;
    float q2;
    float q3;

    float roll;
    float pitch;
    float yaw;

    float pitchRate;
    float rollRate;
    float yawRate;

    float pressure;
    float relativeChange;
};

#pragma pack(pop)

FlightData flightData = {};
portMUX_TYPE flightDataMux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE imuMux = portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t sdTaskHandle = NULL;

#define MPU_INT_PIN 27      // drdy bit
volatile bool imuDataReady = false;
void IRAM_ATTR mpuISR()
{
    portENTER_CRITICAL_ISR(&imuMux);
    imuDataReady = true;
    portEXIT_CRITICAL_ISR(&imuMux);
}

bool ReadMPU();
bool ReadMag();
void calibrateMag();
void calibrateGyro();

// Vars

// Quaternion representing orientation
float q0 = 1.0f;
float q1 = 0.0f;
float q2 = 0.0f;
float q3 = 0.0f;


// Filter tuning [Haven't fine tuned it yet, will tune it later]
float fKp = 15.0f;
float fKi = 0.05f;

// Integral error
float integralFBx = 0.0f;
float integralFBy = 0.0f;
float integralFBz = 0.0f;

// TIMING
unsigned long lastTime = 0;

// IMU
float ax, ay, az;
float gx, gy, gz;
float mx, my, mz;
float currentAltitude, relativeChange, baselineAltitude = 0.0;
float pressure;
uint32_t lastBMP = 0;

// IMU Bias correction
float gyroBiasX = 0.0f;
float gyroBiasY = 0.0f;
float gyroBiasZ = 0.0f;

// Mag Calibration
// Hard iron offsets
float magBiasX = 0.0f;
float magBiasY = 0.0f;
float magBiasZ = 0.0f;

// Soft iron scales
float magScaleX = 1.0f;
float magScaleY = 1.0f;
float magScaleZ = 1.0f;

void calibrateGyro()
{
    const int samples = 2000;

    float sumX = 0.0f;
    float sumY = 0.0f;
    float sumZ = 0.0f;

    Serial.println("Calibrating gyro...");
    Serial.println("Be still for a couble secs");

    delay(2000);

    imuDataReady = false;
    int collected = 0;

    while (collected < samples) {
        if (imuDataReady) {
            imuDataReady = false;

            if (ReadMPU()) {
                sumX += gx;
                sumY += gy;
                sumZ += gz;
                collected++;
            }
        }

        vTaskDelay(1);
    }

    gyroBiasX = sumX / samples;
    gyroBiasY = sumY / samples;
    gyroBiasZ = sumZ / samples;

    Serial.println("Calibration complete");

    Serial.print("GX bias: ");
    Serial.println(gyroBiasX, 6);

    Serial.print("GY bias: ");
    Serial.println(gyroBiasY, 6);

    Serial.print("GZ bias: ");
    Serial.println(gyroBiasZ, 6);
}

void calibrateMag()
{
    int16_t minX = INT16_MAX;
    int16_t minY = INT16_MAX;
    int16_t minZ = INT16_MAX;

    int16_t maxX = INT16_MIN;
    int16_t maxY = INT16_MIN;
    int16_t maxZ = INT16_MIN;

    Serial.println("Magnetometer calibration...");
    Serial.println("Rotate sensor through all orientations.");

    delay(2000);

    unsigned long startTime = millis();
    int samples = 0;

    while (millis() - startTime < 15000)
    {
        int16_t x, y, z;

        if (mag.getRawMagnetic(&x, &y, &z))
        {
            minX = min(minX, x);
            minY = min(minY, y);
            minZ = min(minZ, z);

            maxX = max(maxX, x);
            maxY = max(maxY, y);
            maxZ = max(maxZ, z);

            samples++;
        }
    }

    delay(10);
    if (samples == 0)
    {
        Serial.println("MAG CALIBRATION FAILED: NO DATA");
        return;
    }

    magBiasX = (maxX + minX) * 0.5f;
    magBiasY = (maxY + minY) * 0.5f;
    magBiasZ = (maxZ + minZ) * 0.5f;

    // Half-range of each axis
    float radiusX = (maxX - minX) * 0.5f;
    float radiusY = (maxY - minY) * 0.5f;
    float radiusZ = (maxZ - minZ) * 0.5f;

    // Protect against invalid calibration data
    if (radiusX <= 0 || radiusY <= 0 || radiusZ <= 0)
    {
        Serial.println("Mag calibration failed: invalid axis range");
        magScaleX = 1.0f;
        magScaleY = 1.0f;
        magScaleZ = 1.0f;
        return;
    }

    // Desired common radius
    float averageRadius = (radiusX + radiusY + radiusZ) / 3.0f;

    // Soft-iron scale correction
    magScaleX = averageRadius / radiusX;
    magScaleY = averageRadius / radiusY;
    magScaleZ = averageRadius / radiusZ;

    Serial.println("Mag calibration complete");

    Serial.print("Mag X bias: ");
    Serial.println(magBiasX);

    Serial.print("Mag Y bias: ");
    Serial.println(magBiasY);

    Serial.print("Mag Z bias: ");
    Serial.println(magBiasZ);

    Serial.print("Mag X scale: ");
    Serial.println(magScaleX, 6);

    Serial.print("Mag Y scale: ");
    Serial.println(magScaleY, 6);

    Serial.print("Mag Z scale: ");
    Serial.println(magScaleZ, 6);

    vTaskDelay(100);
}


void calibrateBMP()
{
    Serial.println("Calibrating bmp...");
    Serial.println("Be still for a couble secs");

    delay(2000);

    // Take a baseline average of 10 readings
    float sum = 0;
    for(int i=0; i<10; i++) {
        sum += bmp.readAltitude(1013.25); // Value inside doesn't matter for relative math
        delay(100);
    }
    baselineAltitude = sum / 10.0;
    Serial.print("Baseline Altitude set to: "); Serial.println(baselineAltitude);
}

// MAHONY FILTER

// INV SQRT
float invSqrt(float x)
{
    return 1.0f / sqrtf(x);
}

// MAHONY UPDATE
void MahonyUpdate(
    float gx,
    float gy,
    float gz,
    float ax,
    float ay,
    float az,
    float mx,
    float my,
    float mz,
    float dt
    )
{
    float vx, vy, vz;
    float ex, ey, ez;
    float hx, hy;
    float bx, bz;
    float wx, wy, wz;

    // Normalize accelerometer (fast invSqrt with zero protection)
    float aNormSq = ax * ax + ay * ay + az * az;
    if (aNormSq <= 0.0f)    return;
    float accelMag = sqrtf(aNormSq);
    if (accelMag < 7.0f || accelMag > 13.0f) return;
    float recipNormA = invSqrt(aNormSq);
    ax *= recipNormA;
    ay *= recipNormA;
    az *= recipNormA;

    // Normalize magnetometer (fast invSqrt with zero protection)
    float mNormSq = mx * mx + my * my + mz * mz;
    if (mNormSq <= 0.0f)    return;
    float recipNormM = invSqrt(mNormSq);
    mx *= recipNormM;
    my *= recipNormM;
    mz *= recipNormM;

    // Precalculate repeated quaternion products
    float q0q0 = q0 * q0;
    float q0q1 = q0 * q1;
    float q0q2 = q0 * q2;
    float q0q3 = q0 * q3;
    float q1q1 = q1 * q1;
    float q1q2 = q1 * q2;
    float q1q3 = q1 * q3;
    float q2q2 = q2 * q2;
    float q2q3 = q2 * q3;
    float q3q3 = q3 * q3;

    // Estimated gravity direction from quaternion
    vx = 2.0f * (q1q3 - q0q2);
    vy = 2.0f * (q0q1 + q2q3);
    vz = q0q0 - q1q1 - q2q2 + q3q3;

    // Estimated magnetic field direction
    hx = 2.0f * mx * (0.5f - q2q2 - q3q3)
        + 2.0f * my * (q1q2 - q0q3)
        + 2.0f * mz * (q1q3 + q0q2);

    hy = 2.0f * mx * (q1q2 + q0q3)
        + 2.0f * my * (0.5f - q1q1 - q3q3)
        + 2.0f * mz * (q2q3 - q0q1);

    bx = sqrtf(hx * hx + hy * hy);

    bz = 2.0f * mx * (q1q3 - q0q2)
        + 2.0f * my * (q2q3 + q0q1)
        + 2.0f * mz * (0.5f - q1q1 - q2q2);

    // Estimated magnetic field from quaternion
    wx = 2.0f * bx * (0.5f - q2q2 - q3q3)
        + 2.0f * bz * (q1q3 - q0q2);

    wy = 2.0f * bx * (q1q2 - q0q3)
        + 2.0f * bz * (q0q1 + q2q3);

    wz = 2.0f * bx * (q0q2 + q1q3)
        + 2.0f * bz * (0.5f - q1q1 - q2q2);

    // Net error
    ex = (ay * vz - az * vy)
        + (my * wz - mz * wy);

    ey = (az * vx - ax * vz)
        + (mz * wx - mx * wz);

    ez = (ax * vy - ay * vx)
        + (mx * wy - my * wx);

    // Integral feedback [In an if so I can turn it off if fKi or fKp = 0]
    if (fKi <= 0.0f)
    {
        integralFBx = 0.0f;
        integralFBy = 0.0f;
        integralFBz = 0.0f;
    }
    else
    {
        integralFBx += fKi * ex * dt;
        integralFBy += fKi * ey * dt;
        integralFBz += fKi * ez * dt;

        const float iLimit = 0.5f;   // rad/s
        integralFBx = constrain(integralFBx, -iLimit, iLimit);
        integralFBy = constrain(integralFBy, -iLimit, iLimit);
        integralFBz = constrain(integralFBz, -iLimit, iLimit);

        gx += integralFBx;
        gy += integralFBy;
        gz += integralFBz;
    }

    // Proportional feedback
    if (fKp > 0.0f)
    {
        gx += fKp * ex;
        gy += fKp * ey;
        gz += fKp * ez;
    }

    // Quaternion derivative
    gx *= 0.5f * dt;
    gy *= 0.5f * dt;
    gz *= 0.5f * dt;

    float qa = q0;
    float qb = q1;
    float qc = q2;
    float qd = q3;

    q0 += (-qb * gx - qc * gy - qd * gz);
    q1 += ( qa * gx + qc * gz - qd * gy);
    q2 += ( qa * gy - qb * gz + qd * gx);
    q3 += ( qa * gz + qb * gy - qc * gx);

    // Normalize quaternion
    float qNormSq = q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3;
    if (qNormSq > 1e-12f && isfinite(qNormSq))
    {
        float recipQ = invSqrt(qNormSq);
        q0 *= recipQ;
        q1 *= recipQ;
        q2 *= recipQ;
        q3 *= recipQ;
    }
}

void MahonyUpdateIMU(
    float gx,
    float gy,
    float gz,
    float ax,
    float ay,
    float az,
    float dt
    )
{
    float vx, vy, vz;
    float ex, ey, ez;

    // Normalize accelerometer (fast invSqrt with zero protection)
    float aNormSq = ax * ax + ay * ay + az * az;
    if (aNormSq <= 0.0f)    return;
    float accelMag = sqrtf(aNormSq);
    if (accelMag < 7.0f || accelMag > 13.0f) return;
    float recipNormA = invSqrt(aNormSq);
    ax *= recipNormA;
    ay *= recipNormA;
    az *= recipNormA;

    // Precalculate repeated quaternion products
    float q0q0 = q0 * q0;
    float q0q1 = q0 * q1;
    float q0q2 = q0 * q2;
    float q0q3 = q0 * q3;
    float q1q1 = q1 * q1;
    float q1q2 = q1 * q2;
    float q1q3 = q1 * q3;
    float q2q2 = q2 * q2;
    float q2q3 = q2 * q3;
    float q3q3 = q3 * q3;

    // Estimated gravity direction from quaternion
    vx = 2.0f * (q1q3 - q0q2);
    vy = 2.0f * (q0q1 + q2q3);
    vz = q0q0 - q1q1 - q2q2 + q3q3;

    // Net error
    ex = (ay * vz - az * vy);
    ey = (az * vx - ax * vz);
    ez = (ax * vy - ay * vx);

    // Integral feedback [In an if so I can turn it off if fKi or fKp = 0]
    if (fKi <= 0.0f)
    {
        integralFBx = 0.0f;
        integralFBy = 0.0f;
        integralFBz = 0.0f;
    }
    else
    {
        integralFBx += fKi * ex * dt;
        integralFBy += fKi * ey * dt;
        integralFBz += fKi * ez * dt;

        const float iLimit = 0.5f;   // rad/s
        integralFBx = constrain(integralFBx, -iLimit, iLimit);
        integralFBy = constrain(integralFBy, -iLimit, iLimit);
        integralFBz = constrain(integralFBz, -iLimit, iLimit);

        gx += integralFBx;
        gy += integralFBy;
        gz += integralFBz;
    }

    // Proportional feedback
    if (fKp > 0.0f)
    {
        gx += fKp * ex;
        gy += fKp * ey;
        gz += fKp * ez;
    }

    // Quaternion derivative
    gx *= 0.5f * dt;
    gy *= 0.5f * dt;
    gz *= 0.5f * dt;

    float qa = q0;
    float qb = q1;
    float qc = q2;
    float qd = q3;

    q0 += (-qb * gx - qc * gy - qd * gz);
    q1 += ( qa * gx + qc * gz - qd * gy);
    q2 += ( qa * gy - qb * gz + qd * gx);
    q3 += ( qa * gz + qb * gy - qc * gx);

    // Normalize quaternion
    float qNormSq = q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3;
    if (qNormSq > 1e-12f && isfinite(qNormSq))
    {
        float recipQ = invSqrt(qNormSq);
        q0 *= recipQ;
        q1 *= recipQ;
        q2 *= recipQ;
        q3 *= recipQ;
    }
}

// QUATERNION -> EULER ANGLES
void QuaternionToEuler(
    float &roll,
    float &pitch,
    float &yaw
    )
{
    // Roll
    roll = atan2f(
        2.0f * (q0 * q1 + q2 * q3),
        1.0f - 2.0f * (q1 * q1 + q2 * q2)
    );

    // Pitch
    float sinp = 2.0f * (q0 * q2 - q3 * q1);

    // Prevent asin numerical errors
    if (fabsf(sinp) >= 1.0f)    pitch = copysignf(PI / 2.0f, sinp);
    else    pitch = asinf(sinp);

    // Yaw
    yaw = atan2f(
        2.0f * (q0 * q3 + q1 * q2),
        1.0f - 2.0f * (q2 * q2 + q3 * q3)
    );

    // Wrap yaw between -PI and +PI
    if (yaw > PI) yaw -= 2.0f * PI;
    else if (yaw < -PI) yaw += 2.0f * PI;

    // Convert radians → degrees
    roll  *= RAD_TO_DEG;
    pitch *= RAD_TO_DEG;
    yaw   *= RAD_TO_DEG;
}

// IMU readings
bool ReadMPU()
{
    sensors_event_t a = {};
    sensors_event_t g = {};
    sensors_event_t temp = {};
    if (!mpu.getEvent(&a, &g, &temp))   return false;

    ax = a.acceleration.x;
    ay = a.acceleration.y;
    az = a.acceleration.z;
    gx = g.gyro.x - gyroBiasX;
    gy = g.gyro.y - gyroBiasY;
    gz = g.gyro.z - gyroBiasZ;

    return true;
}

// Magnetometer readings
bool ReadMag()
{
    int16_t rawX, rawY, rawZ;

    if (!mag.getRawMagnetic(&rawX, &rawY, &rawZ)) return false;

    mx = (rawX - magBiasX) * magScaleX;
    my = (rawY - magBiasY) * magScaleY;
    mz = (rawZ - magBiasZ) * magScaleZ;

    return true;
}

// Barometer readings
bool ReadBMP()
{
    pressure = bmp.readPressure();          // Pa
    currentAltitude = bmp.readAltitude(1013.25);  // metres, approximate
    relativeChange = currentAltitude - baselineAltitude;

    return isfinite(pressure) && pressure > 0.0f && isfinite(relativeChange);
}

// Core 0
void SDTask(void *parameter)
{
    uint32_t lastFlush = millis();

    while (true)
    {
        FlightData snapshot;

        // Snapshot the flight data quickly; never hold the lock during SD I/O.
        portENTER_CRITICAL(&flightDataMux);
        snapshot = flightData;
        portEXIT_CRITICAL(&flightDataMux);

        if (logFile)
        {
            logFile.write(
                (uint8_t*)&snapshot,
                sizeof(snapshot)
            );
        }

        // Flush periodically without blocfKing Core 1.
        if (millis() - lastFlush >= 1000)
        {
            lastFlush = millis();

            if (logFile)
                logFile.flush();
        }

        // 200Hz logging.
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void setup()
{
    Serial.begin(115200);
    Wire.begin(21, 22);
    Wire.setClock(400000);
    Wire.setTimeOut(50);
    pinMode(BMP_CS, OUTPUT);
    digitalWrite(BMP_CS, HIGH);
    SPI.begin(18, 19, 23, SD_CS);

    if (!mag.begin())
    {
        Serial.println("Magnetometer initialization failed");
        while (1) {
            delay(10);
            }
    }
    else    Serial.println("Magnetometer initialization successful");


    if (!mpu.begin(0x68, &Wire))
    {
        Serial.println("IMU initialization check failed");
        while (1){
            delay(10);
        }
    }
    else    Serial.println("IMU initialization successful");

    if (!SD.begin(SD_CS, SPI, 20000000))
    {
        Serial.println("SD initialization failed!");
        while(1){
             delay(10);
        }
    }
    else    Serial.println("SD initialization successful");

    if (!bmp.begin(0x76))
    {
        Serial.println("BMP initialization failed!");
        while (1) {
            delay(10);
        }
    }
    else    Serial.println("BMP initialization successful");

    // Configure BMP
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,     // Operating Mode.
                    Adafruit_BMP280::SAMPLING_X2,     // Temp. oversampling
                    Adafruit_BMP280::SAMPLING_X16,    // Pressure oversampling (Max accuracy)
                    Adafruit_BMP280::FILTER_X16,      // IIR Filter coefficient (Max filtering)
                    Adafruit_BMP280::STANDBY_MS_63);  // Fast 63ms response time for relative movement
    mag.setODR(QMC5883P_ODR_200HZ);
    mag.setRange(QMC5883P_RANGE_8G);
    mag.setSetResetMode(QMC5883P_SETRESET_ON);
    mag.setMode(QMC5883P_MODE_CONTINUOUS);


    // Configure MPU
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);

    // 44Hz gyro lpf, reduces vibration
    Wire.beginTransmission(0x68);
    Wire.write(0x1A);
    Wire.write(0x03);
    Wire.endTransmission();

    // Reading data from MPU with drdy
    // internal sample rate = 1 kHz
    Wire.beginTransmission(0x68);
    Wire.write(0x19);
    Wire.write(4);
    Wire.endTransmission();

    // Enable DATA_RDY interrupt
    Wire.beginTransmission(0x68);
    Wire.write(0x38);      // INT_ENABLE
    Wire.write(0x01);      // DATA_RDY_EN
    Wire.endTransmission();

    // net sample rate = 1khz / (4+1) = 200hz
    // MPU6050 INT
    pinMode(MPU_INT_PIN, INPUT);
    attachInterrupt(
        digitalPinToInterrupt(MPU_INT_PIN),
        mpuISR,
        RISING
    );

    // WE MUST be stationary here
    calibrateGyro();

    // Gotta rotate now
    calibrateMag();

    // Be chilling again
    calibrateBMP();

    delay(1000);

    //Writing onto SD
    char path[24];
    int n = 0;
    do {
        snprintf(path, sizeof(path), "/flight_%04d.bin", n++);
    } while (SD.exists(path) && n < 10000);

    logFile = SD.open(path, FILE_WRITE);
    Serial.print("Logging to "); Serial.println(path);

    if (!logFile)   Serial.println("Failed to open flight.bin!");
    else
    {
        LogHeader header;

        memset(header.signature,0,sizeof(header.signature));
        memcpy(header.signature,"AETHER",6);
        header.version = 1;
        header.startTime = millis();

        logFile.write(
            (uint8_t*)&header,
            sizeof(header)
        );

        logFile.flush();
        Serial.println("Logging started.");
    }

    // Start timing AFTER calibration
    lastTime = micros();
    Serial.println("Mahony Quaternion Filter Started");
    delay(1000);
}

void loop()
{
    // Wait for fresh IMU data from interrupt before running loop
    bool ready;

    portENTER_CRITICAL(&imuMux);
    ready = imuDataReady;
    imuDataReady = false;
    portEXIT_CRITICAL(&imuMux);

    if (!ready)  return;

    // Calculate delta time
    unsigned long currentTime = micros();
    float dt = (currentTime - lastTime) / 1000000.0f;
    lastTime = currentTime;

    if (dt <= 0.0f || dt > 0.1f)    return;     // filter bad dt

    bool imuOK = ReadMPU();
    bool magOK = ReadMag();

    // Run filter
    if (imuOK)
    {
        if (magOK)   MahonyUpdate(gx, gy, gz,ax, ay, az,mx, my, mz,dt);
        // IMU only fallback if mag read fails
        else         MahonyUpdateIMU(gx, gy, gz,ax, ay, az,dt);
    }

    // Get Euler angles
    float roll;
    float pitch;
    float yaw;
    float PitchRate = gy * RAD_TO_DEG;
    float RollRate = gx * RAD_TO_DEG;
    float YawRate = gz * RAD_TO_DEG;

    QuaternionToEuler(roll, pitch, yaw);

    // Publish one consistent snapshot for the Core 0 SD logger.
    portENTER_CRITICAL(&flightDataMux);
    flightData.timestamp = millis();

    flightData.ax = ax;
    flightData.ay = ay;
    flightData.az = az;

    flightData.gx = gx;
    flightData.gy = gy;
    flightData.gz = gz;

    flightData.mx = mx;
    flightData.my = my;
    flightData.mz = mz;

    flightData.pitch = pitch;
    flightData.roll = roll;
    flightData.yaw = yaw;

    flightData.pitchRate = PitchRate;
    flightData.rollRate = RollRate;
    flightData.yawRate = YawRate;

    flightData.relativeChange = relativeChange;
    flightData.pressure = pressure;

    flightData.q0 = q0;
    flightData.q1 = q1;
    flightData.q2 = q2;
    flightData.q3 = q3;

    portEXIT_CRITICAL(&flightDataMux);

    Serial.print("Pitch: ");
    Serial.print(pitch);
    Serial.print(" | Roll: ");
    Serial.print(roll);
    Serial.print(" | Yaw: ");
    Serial.print(yaw);

    Serial.print(" | Pitch Rate: ");
    Serial.print(PitchRate);
    Serial.print(" | Roll Rate: ");
    Serial.print(RollRate);
    Serial.print(" | Yaw Rate: ");
    Serial.print(YawRate);

    Serial.print(" | Relative change: ");
    Serial.println(relativeChange);
}
