

#include <SD.h>
#include <KellerLD_Wire1.h>
#include <SparkFun_u-blox_GNSS_Arduino_Library.h>
#include <u-blox_config_keys.h>
#include <u-blox_structs.h>
#include <Adafruit_BNO055.h>
#include <Adafruit_EEPROM_I2C.h>
#include <Adafruit_FRAM_I2C.h>
#include <Adafruit_INA219.h>
#include <Wire.h>
#include <SPI.h>
#include "RTClib.h" 


#include <ArduinoJson.h>



#define BAUD_RATE 15700
#define WATER_DENSITY 997 //Freshwater 997, Saltwater 1029

#define SERIAL_RX_PIN 1
#define SERIAL_TX_PIN 0
#define SD_CS_PIN 5
#define MOTCTL_ENABLE_PIN 24
#define MOTCTL_DIR_PIN 25
#define MOTCTL_FREQ_PIN 22
#define I2C_SDA_PIN 6
#define I2C_SCL_PIN 7
#define SPI_RX_PIN 4
#define SPI_TX_PIN 3
#define SPI_SCK_PIN 2
#define LED_PIN_R 17
#define LED_PIN_G 18 
#define LED_PIN_B 19









SFE_UBLOX_GNSS GNSS;
RTC_DS3231 RTC;
File file;
KellerLD_Wire1 depthSensor;
Adafruit_EEPROM_I2C i2ceeprom;
Adafruit_INA219 ina219;




struct Config {
  int deploymentDepth;
  int exposureTime;
  int openingDelay;
  int sampleStartDepth;
  int samplingPeriod;
};

int rotations = 0;
int distance = 2000;
int deploymentState = 1;
int triggerMillis = 0;
int openedMillis = 0;
int m_rot = 0;
int errorCode = 0;

bool triggered = false;

String dataString = "";
String fileName = "_";
String SliderState = "default";

float depthCorrection = 0;

long openingDelayMillis = 0;
long exposureTimeMillis = 0;

Config config;
/*
void fetchGNSSData(){
  String deploymentStartDate = String(String(GNSS.getYear()) + "-" + String(GNSS.getMonth()) + "-" + String(GNSS.getDay()));
  String deploymentStartTime = String(String(GNSS.getHour()) + ":" + String(GNSS.getMinute()) + ":" + String(GNSS.getSecond()));
  String deploymentLocation = String("Lat: " + String(GNSS.getLatitude()) + "Long: " + String(GNSS.getLongitude());  
}
*/

/*
void SetRTC_GNSSAssist(){
  RTC.setYear(GNSS.getYear());
  RTC.setMonth(GNSS.getMonth());
  RTC.setDate(GNSS.getDay());
  RTC.setHour(GNSS.getHour());
  RTC.setMinute(GNSS.getMinute());
  RTC.setSecond(GNSS.getSecond());
}
*/


void closeSlider(){

  
    digitalWrite(MOTCTL_DIR_PIN, LOW);
    delay(20);
    
    while(rotations <= distance){
      digitalWrite(MOTCTL_ENABLE_PIN, HIGH);
    }
    
    digitalWrite(MOTCTL_ENABLE_PIN, LOW);
    delay(20);
 
    m_rot = rotations;
    rotations = 0;
}



void openSlider(){
    digitalWrite(MOTCTL_DIR_PIN, HIGH);
    delay(20);
    
    while(rotations <= distance){
      digitalWrite(MOTCTL_ENABLE_PIN, HIGH);
    }
    digitalWrite(MOTCTL_ENABLE_PIN, LOW);
    delay(20);
    
    m_rot = rotations;
    rotations = 0;
}

/*
String generateFileName{
  DateTime now = RTC.now();
  String fileName = String(String(now.year()) + "-" + String(now.month()) + "-" + String(now.day()) + "T" 
                         + String(now.hour()) + ":" + String(now.minute()) + ":" + String(now.second()) + "_ISCADeployment.csv");
  return fileName;
}
*/


float calibrateDepth(int numOfReadings){
  float sum_surfaceDepth;
  float surfaceDepth;
  for(int i = 0; i <= numOfReadings; i++){
    depthSensor.read();
    surfaceDepth = depthSensor.depth();
    sum_surfaceDepth = sum_surfaceDepth + surfaceDepth;
  }
  float avg_surfaceDepth = sum_surfaceDepth /  (numOfReadings + 1);
  return avg_surfaceDepth;
}

void logSensors(){
 
  DateTime now = RTC.now();
  dataString = String(String(now.day()) + "-" + String(now.month()) + "-" + String(now.year()) + ";");
  dataString = String(dataString + String(now.hour()) + ":" + String(now.minute()) + ":" + String(now.second()) + ";");
  dataString = String(dataString + (depthSensor.depth() - depthCorrection) + ";");
  dataString = String(dataString + (depthSensor.temperature()) + ";");
  dataString = String(dataString + (ina219.getBusVoltage_V()) + ";");
  dataString = String(dataString + SliderState + ";");
  dataString = String(dataString + rotations + ";");
  dataString = String(dataString + millis());
  
  File dataLogA = SD.open(fileName, FILE_WRITE);
  dataLogA.println(dataString);
  Serial1.println(dataString);
  dataLogA.close();

  
  dataString = "";
}

void loadConfiguration(const char *filename, Config &config) {
 
  File file = SD.open(filename);

  StaticJsonDocument<512> doc;

  DeserializationError error = deserializeJson(doc, file);
  if (error){
     File dataLogA = SD.open(fileName, FILE_WRITE);
    dataLogA.println("deserialization error");
    dataLogA.close();
  }

  config.deploymentDepth = doc["deploymentDepth"];
  config.exposureTime = doc["exposureTime"];
  config.openingDelay = doc["openingDelay"];
  config.sampleStartDepth = doc["sampleStartDepth"];
  config.samplingPeriod = doc["samplingPeriod"];

  file.close();
}









void setup() {

  Wire1.setSDA(I2C_SDA_PIN);
  Wire1.setSCL(I2C_SCL_PIN);
  Wire1.begin();


  SPI.setRX(SPI_RX_PIN);
  SPI.setSCK(SPI_SCK_PIN);
  SPI.setTX(SPI_TX_PIN);
  SPI.begin();

  Serial1.setRX(SERIAL_RX_PIN);
  Serial1.setTX(SERIAL_TX_PIN);
  Serial1.begin(9600);

  Serial.begin(960);
  delay(5000);

  if(!(SD.begin(SD_CS_PIN))){
    errorCode = 1;
  }
  GNSS.begin(Wire1);
  RTC.begin(&Wire1);
  i2ceeprom.begin(0x56, &Wire1);
  ina219.begin(&Wire1);
  depthSensor.init();
  depthSensor.setFluidDensity(WATER_DENSITY);

  pinMode(MOTCTL_DIR_PIN, OUTPUT);
  pinMode(MOTCTL_ENABLE_PIN, OUTPUT);
  pinMode(MOTCTL_FREQ_PIN, INPUT);
  pinMode(LED_PIN_R, OUTPUT);
  pinMode(LED_PIN_G, OUTPUT);
  pinMode(LED_PIN_B, OUTPUT);

  digitalWrite(LED_PIN_R, LOW);
  digitalWrite(LED_PIN_G, LOW);
  digitalWrite(LED_PIN_B, LOW);
  
  loadConfiguration("config.txt", config);



  depthCorrection = calibrateDepth(10);
  openingDelayMillis = (60000 * config.openingDelay);
  exposureTimeMillis = (60000 * config.exposureTime);

  DateTime now = RTC.now();
  fileName = String(String(now.year()) + "-" + String(now.month()) + "-" + String(now.day()) + "T" 
                        + String(now.hour()) + "-" + String(now.minute()) + "-" + String(now.second()) + "-ISCADeployment.csv");
  delay(200);
  Serial.print(fileName);
  File dataLogA = SD.open(fileName, FILE_WRITE);
  dataLogA.println("# DeepISCA Deployment LogFile");
  dataLogA.println("# deployment depth: " + String(config.deploymentDepth));
  dataLogA.println("# opening delay: " + String(config.openingDelay));
  dataLogA.println("# opening delay millis: " + String(openingDelayMillis));
  dataLogA.println("# exposure time: " + String(config.exposureTime));
  dataLogA.println("# exposure time millis: " + String(exposureTimeMillis));
  dataLogA.println("#depth Correction: " + String(depthCorrection));
  dataLogA.close();

  
  attachInterrupt(digitalPinToInterrupt(MOTCTL_FREQ_PIN), ISR_rotationCounter, RISING);
  interrupts();



  while (errorCode > 0){
    digitalWrite(LED_PIN_R, LOW);
    digitalWrite(LED_PIN_G, HIGH);
    digitalWrite(LED_PIN_B, HIGH);
    delay(500);
    digitalWrite(LED_PIN_R, HIGH);
    delay(500);
    Serial1.println("SD Card not detected");
    if(!(SD.begin(SD_CS_PIN))){
        errorCode = 1;
      }    
  }

  
  digitalWrite(LED_PIN_R, HIGH);
  digitalWrite(LED_PIN_G, LOW);
  digitalWrite(LED_PIN_B, HIGH);
  
  

}


void loop() {
  delay(500);
  depthSensor.read();
  int currentDepth = depthSensor.depth() - depthCorrection;
  int currentMillis = millis();

  switch (deploymentState){
    case 1:
      if(currentDepth >= config.deploymentDepth && !triggered){
        deploymentState = 2;
        triggered = true;
        SliderState = "triggered";
        triggerMillis = millis();
      }

      logSensors();
    break;

    case 2:
    if(currentMillis >= (triggerMillis + openingDelayMillis)){
      openSlider();
      deploymentState = 3;
      openedMillis = millis();
      SliderState = "open";
      }
    logSensors();

    break;

    case 3:
      if(currentMillis > (openedMillis + exposureTimeMillis)){
        closeSlider();
        SliderState = "closed";
        deploymentState = 4;
      }
      logSensors();
    break;

    case 4:
      logSensors();
    
    

  }
  
}


void ISR_rotationCounter()
{
  rotations = rotations + 1;
}
