#include <Arduino.h>

#include "DHT.h"
#include <SimpleFilters.h>
#include <InterCom.h>
#include <SimplePID.h>

//#define DHTPIN 5     // Digital pin connected to the DHT sensor
const uint8_t DHTPIN = 15;
const uint8_t termistor_pin = A0;
const uint8_t ssr_pin = 16;
const uint8_t CZ_detector_pin = 5;
// Uncomment whatever type you're using!
//#define DHTTYPE DHT11   // DHT 11
//#define DHTTYPE DHT22   // DHT 22  (AM2302), AM2321
//#define DHTTYPE DHT21   // DHT 21 (AM2301)

// Initialize DHT sensor.
// Note that older versions of this library took an optional third parameter to
// tweak the timings for faster processors.  This parameter is no longer needed
// as the current DHT reading algorithm adjusts itself to work on faster procs.
DHT dht(DHTPIN, DHT11);

bool en_temp_print = false;

const uint8_t adc_res = 12;
const int adc_max_value = pow(2,adc_res) - 1;

const float R_a = (float)9.35E3;
const float R_nom_termistor = (float)100E3;
const float T_nom = 25.0f;
const float B_coef = 3950.0f;
MA_Filter<int,10> adc_termistor_filter;

float termintor_readedTemp, environment_huminty, environment_temp;


bool state = false;

// Variables para SSR
volatile float AC_freq = 120.0f;
volatile unsigned long ac_last_us;
volatile bool control_AC = false;
volatile int semi_cicle_counter = 0;
volatile float semi_cicles_on = 0;
float set_semi_cicles = 0, aux_semi_cicles;
unsigned long last_us , last_us_2, ac_periodo;
const uint8_t AC_semi_cicles_range[2] = {0,20}; // {min,max}
const unsigned long PID_t_us = (unsigned long)(((float)AC_semi_cicles_range[1]/120.0f)*((float)1E6));

SimpleCommand cmd;

SimplePID control;
float temp_setpoint = 25.0f;
bool en_pid_control = false, en_control_prints = false;
unsigned long control_prints_last_us;
                                        //{t,Temp},{s,°C}
const float SMD_solder_temp_curve_points[][2] ={{0.0f,25.0f},{60.0f,150.0f}, {150.0f,150.0f}, {183.5f,217.0f}, {204.0f,240.0f}, {224.0f,240.0f}, {244.0f,217.0f}, {320.0f,30.0f}};
bool isSMDSolderCicleActive = false;
unsigned long soldering_last_us, soldering_init_us;

bool en_test_Q = false;
unsigned long test_last_us, test_init_us;

float map_f(float x, float in_min, float in_max, float out_min, float out_max){
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

void test_Q_prints(){
  char msj[100] = {0};

  float t_s =  ((float)(micros() - test_init_us)/((float)1E6));

  int ac_power = (int)(100.0f*(set_semi_cicles/AC_semi_cicles_range[1]));
  //           > time,  humid,  env.t, termis.t, AC_W;
  sprintf(msj,">%.2f,\t%d,\t%.2f,\t%.2f,\t%d;", t_s , (int)environment_huminty, environment_temp, termintor_readedTemp ,ac_power);
  Serial.println(msj);
}

float getTempOfTempCurve(int curve_time){
  float temperature = 25.0f;
  uint8_t size_list_points = sizeof(SMD_solder_temp_curve_points)/(2*sizeof(float));
  curve_time = constrain(curve_time, (int)SMD_solder_temp_curve_points[0][0], (int)SMD_solder_temp_curve_points[((int)size_list_points-1)][0]);
  for(uint8_t i = 0; i < size_list_points - 1; i++){
    if(curve_time >= SMD_solder_temp_curve_points[i][0] && curve_time < SMD_solder_temp_curve_points[i+1][0]){
      temperature = map_f(curve_time,SMD_solder_temp_curve_points[i][0],SMD_solder_temp_curve_points[i+1][0], SMD_solder_temp_curve_points[i][1], SMD_solder_temp_curve_points[i+1][1]);
      i = size_list_points;
    }
  }
  return temperature;
}

float readTempTermistor(){
  int adc_filtered = adc_termistor_filter.doFilter(analogRead(termistor_pin));
  float aux = (float)adc_max_value / adc_filtered - 1;
  float R_termistor = R_a / aux;

  float steinhart = R_termistor/R_nom_termistor;      // (R/Ro)
  steinhart = log(steinhart);                         // ln(R/Ro)
  steinhart /= B_coef;                          // 1/B * ln(R/Ro)
  steinhart += 1.0 / (T_nom + 273.15);   // + (1/To)
  steinhart = 1.0 / steinhart;                        // Invert
  steinhart -= 273.15;                                // convert absolute temp to C

  return steinhart;
}

void detecting_CrossZero(){        
  noInterrupts();
  unsigned long t_incremente_us = micros() - ac_last_us;
  ac_last_us = micros();
  AC_freq = ((float)1E6)/t_incremente_us;
  interrupts();
}

void SSR_control_ISR(){
  noInterrupts();
  if(control_AC){
    if(semi_cicle_counter < (int)semi_cicles_on){
      digitalWrite(ssr_pin, HIGH);
      semi_cicle_counter++;
    }
    else{
      if(semi_cicle_counter >= AC_semi_cicles_range[1]){
        semi_cicle_counter = AC_semi_cicles_range[0];
      }
      else{
        semi_cicle_counter++;
        digitalWrite(ssr_pin, LOW);
      }
    }
  }
  //CALCULATING AC FREQ
  unsigned long t_incremente_us = micros() - ac_last_us;
  ac_last_us = micros();
  AC_freq = ((float)1E6)/t_incremente_us;
  interrupts();
}

void print_control_status(){
  char msj[100] = {0};

  float t_s =  ((float)(micros() - test_init_us)/((float)1E6));

  int ac_power = (int)(100.0f*(set_semi_cicles/AC_semi_cicles_range[1]));
  //           > time,  temp.set, termis.t, env.t, AC_power;
  sprintf(msj,">%.2f,\t%.2f,\t%.2f,\t%.2f,\t%d;", t_s , temp_setpoint, termintor_readedTemp, environment_temp, ac_power);

  Serial.println(msj);
}

void SMD_MACHINE_CONTROL(){
  en_pid_control = !en_pid_control;

  if(en_pid_control){
    char msj[100] = {0};
    Serial.println("Temperature control ---> ON");
    sprintf(msj,"PID constants -> Kp=%.2f, Ki=%.2f, Kd=%.2f", control.kp, control.ki,control.kd);
    Serial.println(msj);
    test_init_us = micros();
    Serial.println("SSR control --> ON");
    control_AC = true;
    
    Serial.println("State data of the system");
    Serial.println("time,\tSetpoint,\ttermis.Temp,\tenv.Temp,\tAC_Power;");
    Serial.println("[s],\t[°C],\t[°C],\t[°C],\t[%];");
  }
  else{
    Serial.println("SSR control --> OFF");
    Serial.println("Temperature control ---> OFF");
    control_AC = false;
  }
}

void doSMDSolderingCycle(){
  if((micros() - soldering_last_us) >= (((unsigned long)1E6))){
    soldering_last_us = micros();
    int t_s =  (int)((float)(soldering_last_us - soldering_init_us)/((float)1E6));
    temp_setpoint = getTempOfTempCurve(t_s);
  }
}


void config_cmd(Stream *port){
  cmd.enable_echo(true);
  cmd.addCommand("list", [](){ cmd.list();});
  cmd.addCommand("en_ac",[](){
    ac_periodo = (unsigned long)(((float)1E6)/AC_freq);
    control_AC = !control_AC;
    Serial.print("Control AC -> ");
    Serial.println((control_AC)?"ON":"OFF");
    semi_cicle_counter = 0;
    if(!control_AC){
      digitalWrite(ssr_pin,LOW);
    }
    //else{
    //  digitalWrite(ssr_pin,HIGH);
    //}
  });
  cmd.addCommand("en_p_control", [](){
    en_control_prints = !en_control_prints;
    Serial.print("Control systems status prints --> ");
    Serial.println((en_control_prints)?"ON":"OFF");

    if(en_control_prints){
      char msj[100] = {0};
      sprintf(msj,"PID constants -> Kp=%.2f, Ki=%.2f, Kd=%.2f", control.kp, control.ki,control.kd);
      Serial.println(msj);
      Serial.println("State data of the system");
      Serial.println("time,\tSetpoint,\ttermis.Temp,\tenv.Temp,\tAC_Power;");
      Serial.println("[s],\t[°C],\t[°C],\t[°C],\t[%];");
    }

  });
  cmd.addCommand("en_p", [](){ en_temp_print = !en_temp_print;});
  cmd.addCommand("printTcurve",[](){
    Serial.println("---> Printing Current Temp. Curve for SMD soldering.");
    Serial.println(SMD_solder_temp_curve_points[0][0]);
    Serial.println(SMD_solder_temp_curve_points[6][0]);
    Serial.println("time, temp");
    Serial.println("[s], [°C]");
    for(uint8_t i = 0 ; i<241; i++){
      char msj[50] = {0};
      sprintf(msj,"%d, %.1f", (int)i, getTempOfTempCurve((int)i));
      Serial.println(msj);
    }
    Serial.println("---> END of the print.");
  });
  cmd.addCommand("ac_r_f", [](){
    Serial.print("Freq. Dectect: ");
    Serial.print((float)AC_freq);
    Serial.println(F("[Hz] "));
  });
  cmd.addCommand("doTestQ", [](){
    Serial.println("-----> (START) Testing the Heat Capacity <------");
    int power = (int)(100.0f*(set_semi_cicles/((float)AC_semi_cicles_range[1])));
    Serial.print("SSR power control set to: ");
    Serial.print(power);
    Serial.println(" %");
    Serial.println("Inicial values:");
    Serial.println(">time,\thumidity,\tenv.Temp,\ttermis.Temp,\tAC_Power;");
    test_init_us = micros();
    test_Q_prints();
    Serial.println("SSR control --> ON");
    control_AC = true;
    en_test_Q = true;
    Serial.println("Data Collecting....");
    Serial.println(">time,\thumidity,\tenv.Temp,\ttermis.Temp,\tAC_Power;");
  });
  cmd.addCommand("doTestC",[](){
    char msj[150] = {0};
    float error_t =  temp_setpoint - termintor_readedTemp;
    sprintf(msj,"Setpoint.T=%.2f[°C], Termistor.T=%.2f[°C], error.T= %.2f[°C], control.out=%d[%]",temp_setpoint, termintor_readedTemp,error_t, (int)control.calulate_out(error_t));
    Serial.println(msj);
  });
  cmd.addCommand("doSoldering",[](){
    en_pid_control = !en_pid_control;
    isSMDSolderCicleActive = en_pid_control;
    if(en_pid_control){
      Serial.println("-----> START SMD Soldering Cycle <------");
      char msj[100] = {0};
      Serial.println("Temperature control ---> ON");
      sprintf(msj,"PID constants -> Kp=%.2f, Ki=%.2f, Kd=%.2f", control.kp, control.ki,control.kd);
      Serial.println(msj);
      test_init_us = soldering_init_us = micros();
      Serial.println("SSR control --> ON");
      control_AC = true;
      
      Serial.println("State data of the system");
      Serial.println("time,\tSetpoint,\ttermis.Temp,\tenv.Temp,\tAC_Power;");
      Serial.println("[s],\t[°C],\t[°C],\t[°C],\t[%];");
      en_control_prints = true;
    }
    else{
      Serial.println("SSR control --> OFF");
      Serial.println("Temperature control ---> OFF");
      Serial.println("-----> END of SMD Soldering Cycle <------");
      control_AC = false;
      en_control_prints = false;
    }
  });
  cmd.addCommand("endTest",[](){
    control_AC = false;
    set_semi_cicles = AC_semi_cicles_range[0];
    en_test_Q = false;
    digitalWrite(ssr_pin,LOW);
    Serial.println("SSR control --> OFF");
    Serial.println("Finishing data collecting.... Done");
    Serial.println("-----> (END) Testing the Heat Capacity <------");
  });
  cmd.addCommand("en_c", [](){
    en_pid_control = !en_pid_control;
    control.reset(temp_setpoint - termintor_readedTemp);
    if(en_pid_control){
      Serial.println("Temperature control -> ON!!");
      Serial.print("Inicial Temp. Setpoit = ");
      Serial.print(temp_setpoint,1);
      Serial.println(" [°C]");
      test_init_us = micros();
    }
    else{
      Serial.println("Temperature control -> OFF!!");
    }
  });
  
  cmd.addCommand("kp",&control.kp);
  cmd.addCommand("ki",&control.ki);
  cmd.addCommand("kd",&control.kd);
  cmd.addCommand("s", &set_semi_cicles);
  cmd.addCommand("t", &temp_setpoint);
  
  
  cmd.begin(port);
}

void config_PID(){
  control.setOutLimits(AC_semi_cicles_range[0],AC_semi_cicles_range[1]);
  control.setGains(1.2, 0.08, 1.5);

  control.begin(time_scale::MICROSECONDS, PID_t_us);
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("DHTxx test!"));

  pinMode(ssr_pin, OUTPUT); 
  pinMode(CZ_detector_pin, INPUT);
  pinMode(termistor_pin, INPUT);

  analogReadResolution((int)adc_res);


  dht.begin();
  environment_huminty = dht.readHumidity();
  environment_temp = dht.readTemperature();
  if (isnan(environment_huminty) || isnan(environment_temp)){
    Serial.println(F("Failed to read from DHT sensor!"));
    return;
  }
  adc_termistor_filter.reset(analogRead(termistor_pin));
  config_cmd(&Serial);
  config_PID();

  attachInterrupt(digitalPinToInterrupt(CZ_detector_pin), SSR_control_ISR, RISING);

  ac_last_us = last_us = last_us_2 = test_last_us = soldering_last_us = micros();

  aux_semi_cicles = set_semi_cicles;

  interrupts();
}

void loop() {
  cmd.listen(); 

  if(set_semi_cicles != aux_semi_cicles){
    aux_semi_cicles = constrain(set_semi_cicles,(float)AC_semi_cicles_range[0],(float)AC_semi_cicles_range[1]);
    set_semi_cicles = aux_semi_cicles;
    semi_cicles_on = aux_semi_cicles;
  }

  if((micros() - last_us_2) >= PID_t_us){
    termintor_readedTemp = readTempTermistor();
    last_us_2 = micros();
  }

  if((micros() - last_us) >= 1E6){
    // Reading temperature or humidity takes about 250 milliseconds!
    // Sensor readings may also be up to 2 seconds 'old' (its a very slow sensor)
    environment_huminty = dht.readHumidity(); //[%]
    environment_temp = dht.readTemperature(); //[°C]

    // Check if any reads failed and exit early (to try again).
    if (isnan(environment_huminty) || isnan(environment_temp)) {
      Serial.println(F("Failed to read from DHT sensor!"));
      return;
    }

    // Compute heat index in Celsius (isFahreheit = false)
    //float hic = dht.computeHeatIndex(t, h, false);
    

    if(en_temp_print){
      Serial.print(F("Humidity: "));
      Serial.print(environment_huminty);
      Serial.print(F("%  Temperature: "));
      Serial.print(environment_temp);
      Serial.println(F("°C "));
      Serial.print("Temp. Termistor: ");
      Serial.print(readTempTermistor());
      Serial.println(F("°C "));
    }
    last_us = micros();
  }


  if(en_test_Q && ((micros() - test_last_us) >= ((unsigned long)1E6))){
    test_last_us = micros();
    test_Q_prints();
  }

  if(isSMDSolderCicleActive) doSMDSolderingCycle();

  if(en_pid_control){
    float error_temp = temp_setpoint - termintor_readedTemp;
    set_semi_cicles = (int)control.calulate_out(error_temp);

    if(en_control_prints && ((micros() - test_last_us) >= ((unsigned long)1E6))){
      test_last_us = micros();
      print_control_status();
    }
  }

  
}