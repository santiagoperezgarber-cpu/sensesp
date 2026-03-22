// Signal K application template file.
//
// This application demonstrates core SensESP concepts in a very
// concise manner. You can build and upload the application as is
// and observe the value changes on the serial port monitor.
//
// You can use this source file as a basis for your own projects.
// Remove the parts that are not relevant to you, and add your own code
// for external hardware libraries.


#include <memory>

#include "sensesp.h"
#include "sensesp_onewire/onewire_temperature.h"
#include "sensesp/transforms/linear.h"
#include "sensesp/sensors/analog_input.h"
#include "sensesp/sensors/digital_input.h"
#include "sensesp/sensors/sensor.h"
#include "sensesp/signalk/signalk_output.h"
#include "sensesp/system/lambda_consumer.h"
#include "sensesp_app_builder.h"
#include "sensesp/transforms/curveinterpolator.h"
#include "sensesp/transforms/frequency.h"
#include "sensesp_app_builder.h"
#include "sensesp/transforms/analogvoltage.h"
#include "sensesp/transforms/voltagedivider.h"
#include "sensesp/transforms/lambda_transform.h"
#include <Adafruit_BME280.h>
#include <Wire.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Adafruit_ADS1X15.h>

using namespace reactesp;
using namespace sensesp;
using namespace sensesp::onewire;

//reactesp::ReactESP app;
//Declaración instancias bme280, ads
Adafruit_BME280 bme280;
Adafruit_ADS1115 adsBats;
Adafruit_ADS1115 adsAc;

//pines
int pinSda = 21;
int pinScl = 22;
int pin1W = 27;
int pinAgua = 34;
int pinGasoil = 35;
int pinRPM = 18;
int pinMQ_dig = 13;
int pinMQ_anag = 14;
int pinAguaGas = 19;
int pinBuzz = 25;

//Se establece pin 27 como One Wire y se declara instancia dallas
/*OneWire cableOneWire(pin1W);
DallasTemperature sensoresTemp(&cableOneWire);*/


//Direcciones I2C
#define BMP_DIR 0x76
#define ADS_BAT_DIR 0x48
#define ADS_AC_DIR 0x4A

//Declaración de constantes
const unsigned int intervaloSensores = 1000;

//presion de aceite
const float VIN = 3.3;
const float R1 = 220;



//Función para leer temp
float leer_temp_ambiente() { return (bme280.readTemperature() + 273.15);}
//Función para leer humedad
float leer_humedad() { return (bme280.readHumidity());}
//Función para leer presión
int leer_presion() { return (bme280.readPressure());}


//Funciones para leer sensores de temperatura
/*float  leer_tempEscape() {
  sensoresTemp.requestTemperatures();
  return(sensoresTemp.getTempC(dirTempEscape) + 273.15);
}
float  leer_tempCil_1() {
  sensoresTemp.requestTemperatures();
  return(sensoresTemp.getTempC(dirTempCil_1) + 273.15);
}
float  leer_tempCil_2() {
  sensoresTemp.requestTemperatures();
  return(sensoresTemp.getTempC(dirTempCil_2) + 273.15);
}
float  leer_tempAc_1() {
  sensoresTemp.requestTemperatures();
  return(sensoresTemp.getTempC(dirTempAc_1) + 273.15);
}
float  leer_tempAc_2() {
  sensoresTemp.requestTemperatures();
  return(sensoresTemp.getTempC(dirTempAc_2) + 273.15);
}*/


//funciones para leer voltaje
float leer_volt_serv(){
  int16_t resultado_serv;
  float multiplicador = 0.1875F;

  resultado_serv = adsBats.readADC_Differential_0_1();
  float voltServ= resultado_serv*multiplicador/1000*6.682*0.91653543307;
  return voltServ;
}
float leer_volt_arr(){
  int16_t resultado_arr;
  float multiplicador = 0.1875F;

  resultado_arr = adsBats.readADC_Differential_2_3();
  float voltArr= resultado_arr*multiplicador/1000*6.682*0.91653543307;
  return voltArr;
}
float leer_volt_ac(){
  int16_t resultado_ac;
  float multiplicador = 0.1875F;

  resultado_ac = adsAc.readADC_Differential_2_3();
  float voltAc= resultado_ac*multiplicador/1000*6.682*0.91653543307;
  return voltAc;
}


//funcion mq
bool leer_mq_dig(){
  bool estado;
  estado = digitalRead(pinMQ_dig);
  return !estado;
}

bool leer_mq_anag(){
  int estado;
  estado = analogRead(pinMQ_anag);
  return estado;
}


// The setup function performs one-time application initialization.
void setup() {
  pinMode(pinMQ_dig,INPUT);
  pinMode(pinMQ_anag,INPUT);
  pinMode(pinBuzz, OUTPUT);
  //pinMode(0,INPUT_PULLUP);

  //inicialzacion sensores
  /*while(!Wire.begin(pinSda,pinScl)){
    //if(!digitalRead(0)){break; delay(1500);}
    delay(200);
  }
  while(!bme280.begin(BMP_DIR)){
    //if(!digitalRead(0)){break; delay(1500);}
    Serial.println("Falló iniciar bme");
    delay(200);
  }
  while(!adsBats.begin(ADS_BAT_DIR)){
    //if(!digitalRead(0)){break; delay(1500);}
    Serial.println("Falló iniciar ads baterias");
    delay(200);
  }
  while(!adsAc.begin(ADS_AC_DIR)){
    //if(!digitalRead(0)){break; delay(1500);}
    Serial.println("Falló iniciar ads aceite");
    delay(200);
  }*/

  Wire.begin(pinSda,pinScl);
  bme280.begin(BMP_DIR);
  adsBats.begin(ADS_BAT_DIR);
  adsAc.begin(ADS_AC_DIR);

  SetupLogging(ESP_LOG_DEBUG);

  // Construct the global SensESPApp() object
  SensESPAppBuilder builder;
  sensesp_app = (&builder)
                    // Set a custom hostname for the app.
                    ->set_hostname("my-sensesp-project")
                    // Optionally, hard-code the WiFi and Signal K server
                    // settings. This is normally not needed.
                    //->set_wifi_client("My WiFi SSID", "my_wifi_password")
                    //->set_wifi_access_point("My AP SSID", "my_ap_password")
                    //->set_sk_server("192.168.10.3", 80)
                    ->get_app();
  
  //Sensores 1w
  auto* dallasSensors = new DallasTemperatureSensors(pin1W);
  auto* celsiusToKelvin = new Linear(1.0, 273.15);

  auto* tempMultiple = new OneWireTemperature(dallasSensors, intervaloSensores, "/temperaturaMultiple/oneWire");
  auto* tempColector = new OneWireTemperature(dallasSensors, intervaloSensores, "/temperaturaColector/oneWire");
  auto* tempCil_1 = new OneWireTemperature(dallasSensors, intervaloSensores, "/temperaturaCilindro1/oneWire");
  auto* tempCil_2 = new OneWireTemperature(dallasSensors, intervaloSensores, "/temperaturaCilindro2/oneWire");
  auto* tempAc = new OneWireTemperature(dallasSensors, intervaloSensores, "/temperaturaAceite/oneWire");
  auto* tempAlt = new OneWireTemperature(dallasSensors, intervaloSensores, "/temperaturaAlteranador/oneWire");

  //Sensor que llama la función temperatura
  auto* temp_ambiente = new RepeatSensor<float>(intervaloSensores, leer_temp_ambiente);

  //Sensor que llama la función humedad
  auto* humedad = new RepeatSensor<float>(intervaloSensores, leer_humedad);

  auto* pres = new RepeatSensor<float>(intervaloSensores, leer_presion);

  //Sensores que llaman funciones para leer temperatura
  /*auto* tempEscape = new RepeatSensor<float>(intervaloSensores, leer_tempEscape);
  auto* tempCil_1 = new RepeatSensor<float>(intervaloSensores, leer_tempCil_1);  
  auto* tempCil_2 = new RepeatSensor<float>(intervaloSensores, leer_tempCil_2);
  auto* tempAc_1 = new RepeatSensor<float>(intervaloSensores, leer_tempAc_1);
  auto* tempAc_2 = new RepeatSensor<float>(intervaloSensores, leer_tempAc_2);*/

  //sensores voltaje
  auto* voltServ = new RepeatSensor<float>(intervaloSensores, leer_volt_serv);
  auto* voltArr = new RepeatSensor<float>(intervaloSensores, leer_volt_arr);
  auto* voltAc = new RepeatSensor<float>(intervaloSensores, leer_volt_ac);

  //sensores de caudal
  auto* sensorCaudAgua = new DigitalInputCounter(pinAgua,INPUT,CHANGE,500);
  auto* sensorCaudGasoil = new DigitalInputCounter(pinGasoil,INPUT,CHANGE,500);

  //RPM
  auto* rpm = new DigitalInputCounter(pinRPM,INPUT_PULLUP,CHANGE,500);

  //MQ 
  auto* humoEnSala = new RepeatSensor<bool>(intervaloSensores, leer_mq_dig);

  humoEnSala->connect_to(new LambdaConsumer<bool>([](bool smokeDetected) {
      digitalWrite(pinBuzz, smokeDetected ? HIGH : LOW);
  })); //buzzer

  auto* nivelGas = new RepeatSensor<int>(intervaloSensores, leer_mq_anag);


  
 
  //Envío de variables al servidor
  temp_ambiente->connect_to(new SKOutputFloat("environment.inside.engineBay.temperature"));

  humedad->connect_to(new SKOutputFloat("environment.inside.engineBay.humidity"));

  pres->connect_to(new SKOutputFloat("environment.inside.engineBay.pressure"));

  tempColector->connect_to(new SKOutputFloat("propulsion.colector.Temperature"));

  tempMultiple->connect_to(new SKOutputFloat("propulsion.multiple.temperature"));

  tempCil_1->connect_to(new SKOutputFloat("propulsion.cilindro1.temperature"));

  tempCil_2->connect_to(new SKOutputFloat("propulsion.cilindro2.temperature"));

  tempAc->connect_to(new SKOutputFloat("propulsion.motor.Oiltemperature"));

  tempAlt->connect_to(new SKOutputFloat("propulsion.alternador.temperature"));

  voltServ->connect_to(new SKOutputFloat("electrical.batteries.servicio.voltage"));

  voltArr->connect_to(new SKOutputFloat("electrical.batteries.arranque.voltage"));

  voltAc->connect_to(new SKOutputFloat("electrical.batteries.aceite.voltage"));

  rpm->connect_to(new Frequency(1,""))->connect_to(new SKOutputFloat("propulsion.motor.revolutions"));

  sensorCaudAgua->connect_to(new Frequency(1/(5.5*1000*60),""))->connect_to(new SKOutputFloat("propulsion.motor.coolantRate"));

  sensorCaudGasoil->connect_to(new Frequency(1/(7.5*1000*60),""))->connect_to(new SKOutputFloat("propulsion.motor.fuel.rate"));

  humoEnSala->connect_to(new SKOutputBool("environment.inside.engineBay.smoke"));

  nivelGas->connect_to(new SKOutputBool("environment.inside.engineBay.nivelGases"));

  
  sensesp_app->start();
  
}



void loop() {
  event_loop()->tick();
  }
