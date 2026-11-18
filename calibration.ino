#include <Wire.h>
#include <Adafruit_QMC5883P.h>

Adafruit_QMC5883P qmc;

// ======================================================
// Calibration settings Without Display Test to Obtain Calibration Values from Serial Monitor
// ======================================================
const unsigned long CALIBRATION_TIME = 30000; // 30 seconds

int16_t minX = 32767;
int16_t maxX = -32768;

int16_t minY = 32767;
int16_t maxY = -32768;

int16_t minZ = 32767;
int16_t maxZ = -32768;

unsigned long startTime;


// ======================================================
// Setup
// ======================================================
void setup()
{
  Serial.begin(115200);
  delay(1000);

  // ESP32 WROOM default I2C pins
  //Wire.begin(21, 22);
 Wire.begin(8, 9);
  if (!qmc.begin())
  {
    Serial.println("QMC5883P not found!");
    while (1);
  }

  Serial.println();
  Serial.println("====================================");
  Serial.println("     QMC5883P CALIBRATION");
  Serial.println("====================================");
  Serial.println();
  Serial.println("Rotate the sensor slowly in ALL");
  Serial.println("directions during calibration.");
  Serial.println();
  Serial.println("Starting in 3 seconds...");
  delay(3000);

  qmc.setMode(QMC5883P_MODE_CONTINUOUS);
  qmc.setODR(QMC5883P_ODR_100HZ);
  qmc.setOSR(QMC5883P_OSR_8);
  qmc.setRange(QMC5883P_RANGE_8G);

  delay(100);

  Serial.println();
  Serial.println("CALIBRATION STARTED");
  Serial.println("Rotate the sensor slowly...");
  Serial.println();

  startTime = millis();
}


// ======================================================
// Main loop
// ======================================================
void loop()
{
  int16_t x, y, z;

  if (qmc.getRawMagnetic(&x, &y, &z))
  {
    // Update minimums
    if (x < minX) minX = x;
    if (y < minY) minY = y;
    if (z < minZ) minZ = z;

    // Update maximums
    if (x > maxX) maxX = x;
    if (y > maxY) maxY = y;
    if (z > maxZ) maxZ = z;
  }


  // ====================================================
  // Calibration finished
  // ====================================================
  if (millis() - startTime >= CALIBRATION_TIME)
  {
    float Xoffset = (maxX + minX) / 2.0;
    float Yoffset = (maxY + minY) / 2.0;
    float Zoffset = (maxZ + minZ) / 2.0;

    float Xradius = (maxX - minX) / 2.0;
    float Yradius = (maxY - minY) / 2.0;
    float Zradius = (maxZ - minZ) / 2.0;

    // Average radius
    float averageRadius =
      (Xradius + Yradius + Zradius) / 3.0;

    // Axis scale factors
    float Xscale = averageRadius / Xradius;
    float Yscale = averageRadius / Yradius;
    float Zscale = averageRadius / Zradius;


    // ==================================================
    // Print results
    // ==================================================
    Serial.println();
    Serial.println("====================================");
    Serial.println("       CALIBRATION COMPLETE");
    Serial.println("====================================");

    Serial.println();

    Serial.println("RAW MIN / MAX:");
    
    Serial.print("X: ");
    Serial.print(minX);
    Serial.print(" .. ");
    Serial.println(maxX);

    Serial.print("Y: ");
    Serial.print(minY);
    Serial.print(" .. ");
    Serial.println(maxY);

    Serial.print("Z: ");
    Serial.print(minZ);
    Serial.print(" .. ");
    Serial.println(maxZ);

    Serial.println();

    Serial.println("COPY THESE VALUES:");
    Serial.println();

    Serial.print("float Xoffset = ");
    Serial.print(Xoffset, 1);
    Serial.println(";");

    Serial.print("float Yoffset = ");
    Serial.print(Yoffset, 1);
    Serial.println(";");

    Serial.print("float Zoffset = ");
    Serial.print(Zoffset, 1);
    Serial.println(";");

    Serial.println();

    Serial.print("float Xscale = ");
    Serial.print(Xscale, 3);
    Serial.println(";");

    Serial.print("float Yscale = ");
    Serial.print(Yscale, 3);
    Serial.println(";");

    Serial.print("float Zscale = ");
    Serial.print(Zscale, 3);
    Serial.println(";");

    Serial.println();
    Serial.println("====================================");

    // Stop here
    while (1)
    {
      delay(1000);
    }
  }

  delay(5);
}
