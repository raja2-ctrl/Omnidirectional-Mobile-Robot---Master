#include "robot_program_mode.h"
#include "robot_motor_encoder.h"
#include "robot_display.h"
#include "robot_gpio.h"
#include "robot_serial.h"
#include <Ps3Controller.h>
#include <EEPROM.h>
#include "esp_bt.h"

float compass;

float dataYaw;
float eepromYaw;
float setPointYaw;
float errorYaw;
float lastErrorYaw;
float P_Yaw;
float I_Yaw; 
float D_Yaw;
float PID_Yaw;

float dataPitch;
float eepromPitch;
float setPointPitch; 
float errorPitch; 
float lastErrorPitch;
float P_Pitch;
float I_Pitch;
float D_Pitch;
float PID_Pitch;

float dataRoll;
float eepromRoll;
float setPointRoll;
float errorRoll;
float lastErrorRoll;
float P_Roll;
float I_Roll;
float D_Roll;
float PID_Roll;

float KP_Yaw;
float KI_Yaw;
float KD_Yaw;

float KP_Pitch;
float KI_Pitch;
float KD_Pitch;

float KP_Roll;
float KI_Roll;
float KD_Roll;

//pick n placw
unsigned long autoPickForkliftTimer = 0;
bool autoPickForkliftRunning = false;
int autoPickAck = 0;

void setPIDGainYaw(float kp, float ki, float kd){
  KP_Yaw = kp;
  KI_Yaw = ki;
  KD_Yaw = kd;
}

void setPIDGainPitch(float kp, float ki, float kd){
  KP_Pitch = kp;
  KI_Pitch = ki;
  KD_Pitch = kd;
}

void setPIDGainRoll(float kp, float ki, float kd){
  KP_Roll = kp;
  KI_Roll = ki;
  KD_Roll = kd;
}

void setPIDGainRPM(float kp, float ki, float kd){
  motor_p = kp;
  motor_i = ki;
  motor_d = kd;
}

void setPIDMinMax(int min, int max){
  motor_pid_min = min;
  motor_pid_max = max;
}

void robotHoldPosition(){
  display.clearDisplay(); display.setTextSize(1); display.setTextColor(SSD1306_WHITE); 
  
  FlagMode = menu; 
   
  BNO055.readEuler();
  dataYaw = BNO055.EulerAngles.x;
  setPointYaw = EEPROM.read(0) + EEPROM.read(1);
  // setPointYaw = EEPROM.get(0, T &t);
  // EEPROM.get(0, setPointYaw);
  errorYaw = dataYaw - setPointYaw;

  display.setCursor(0,0);     display.print("Hold Position Mode");
  
  display.setCursor(0,10);    display.print("Data Yaw");
  display.setCursor(60,10);   display.print(":");
  display.setCursor(70, 10);  display.print(dataYaw);

  display.setCursor(0,20);    display.print("Set Point");
  display.setCursor(60,20);   display.print(":");
  display.setCursor(70,20);   display.print(setPointYaw);

  display.setCursor(0,30);    display.print("Error Yaw");
  display.setCursor(60,30);   display.print(":");
  display.setCursor(70,30);   display.print(errorYaw);

  dataPackage2 = (String) startDataIdentifier + FlagMode + dataSeparator + 
                                               dataYaw + dataSeparator + 
                                               setPointYaw + stopDataIdentifier;
  
  display.setCursor(0,40);    display.print("Package Transmitted");
  display.setCursor(0,50);    display.print(dataPackage2);

  display.display();

  MasterSerial2.println(String(dataPackage2));

  while (PUSH_BUTTON_OK_IS_PRESSED) {
    for (int i=0; i<10; i++){
      int speedStop = 0;
      FlagMode = 1;

      dataPackage2 = (String) startDataIdentifier + FlagMode + dataSeparator +
                                                   speedStop + dataSeparator + 
                                                   speedStop + dataSeparator + 
                                                   speedStop + dataSeparator + 
                                                   speedStop + stopDataIdentifier;

      MasterSerial2.println(String(dataPackage2));
    }    
    
    delay(100);
    menu = 1;
  }
}

void robotJoystickControl(){
  display.clearDisplay(); display.setTextSize(1); display.setTextColor(SSD1306_WHITE);

  display.setCursor(0,0);    display.print("Joystick Control");
  display.setCursor(0,10);   display.print("Status");
  display.setCursor(40,10);  display.print(":");

  if     (Ps3.isConnected())  {display.setCursor(50,10);  display.print("Connected");}
  else if(!Ps3.isConnected()) {display.setCursor(50,10);  display.print("Disonnected");}

  FlagMode = menu;

  BNO055.readEuler();
  dataYaw = BNO055.EulerAngles.x;

  int joystickLX = 0;
  int joystickLY = 0;
  int joystickRX = 0;
  int joystickRY = 0;

  joystickLX = Ps3.data.analog.stick.lx;
  joystickLY = Ps3.data.analog.stick.ly;
  joystickRX = Ps3.data.analog.stick.rx;
  joystickRY = Ps3.data.analog.stick.ry;
  
  display.setCursor(0,20);   display.print("LX");
  display.setCursor(15,20);  display.print(":");
  display.setCursor(25,20);  display.print(joystickLX);

  display.setCursor(0,30);   display.print("LY");
  display.setCursor(15,30);  display.print(":");
  display.setCursor(25,30);  display.print(joystickLY);

  display.setCursor(60,20);  display.print("RX");
  display.setCursor(75,20);  display.print(":");
  display.setCursor(85,20);  display.print(joystickRX);

  display.setCursor(60,30);  display.print("RY");
  display.setCursor(75,30);  display.print(":");
  display.setCursor(85,30);  display.print(joystickRY);

  display.setCursor(0,40);   display.print("H");
  display.setCursor(10,40);  display.print(dataYaw);

  display.setCursor(0,50);   display.print("X");
  display.setCursor(10,50);  display.print(SerialData2[1]);
  
  display.setCursor(50,50);   display.print("Y");
  display.setCursor(60,50);  display.print(SerialData2[2]);
  
  display.display();

  int dataLXtoSend = joystickLX * 0.05;
  int dataLYtoSend = joystickLY * 0.05;
  int dataRXtoSend = joystickRX * 0.25;

  dataPackage2 = (String) startDataIdentifier + FlagMode + dataSeparator +
                                               dataLXtoSend + dataSeparator +
                                               dataLYtoSend + dataSeparator +
                                               dataRXtoSend + dataSeparator +
                                               dataYaw + stopDataIdentifier;
                                               
  MasterSerial2.println(String(dataPackage2));

  while (PUSH_BUTTON_OK_IS_PRESSED) {
    Ps3.end();
    for (int i=0; i<10; i++){
      int speedStop = 0;
      FlagMode = 1;
      dataPackage2 = (String) startDataIdentifier + FlagMode + dataSeparator +
                                                   speedStop + dataSeparator + 
                                                   speedStop + dataSeparator + 
                                                   speedStop + dataSeparator + 
                                                   speedStop + stopDataIdentifier;
      MasterSerial2.println(String(dataPackage2));
    }    
    
    delay(100);
    menu = 1;
  }
}

void robotROS2LineFollowing(){
  int error_pixel = SerialData1[1];
  int linear_speed = SerialData1[2];
  int angular_speed = SerialData1[3];

  display.clearDisplay(); display.setTextSize(1); display.setTextColor(SSD1306_WHITE);

  display.setCursor(0,0);     display.print("Line Following");
  
  display.setCursor(0,10);    display.print("Error Position");
  display.setCursor(90,10);   display.print(":");
  display.setCursor(100, 10); display.print(error_pixel);

  display.setCursor(0, 20); display.print("Linear Speed");
  display.setCursor(90, 20); display.print(":");
  display.setCursor(100, 20); display.print(linear_speed);

  display.setCursor(0, 30); display.print("Angular Speed");
  display.setCursor(90,30);  display.print(":");
  display.setCursor(100, 30); display.print(angular_speed);

  display.display();

  dataPackage2 = (String) startDataIdentifier + menu + dataSeparator + error_pixel + dataSeparator + linear_speed + dataSeparator + angular_speed + stopDataIdentifier;
  MasterSerial2.println(String(dataPackage2));

  while (PUSH_BUTTON_OK_IS_PRESSED) {
    for (int i=0; i<10; i++){
      int speedStop = 0;
      FlagMode = 1;
      dataPackage2 = (String) startDataIdentifier + FlagMode + dataSeparator +
                                                   speedStop + dataSeparator + 
                                                   speedStop + dataSeparator + 
                                                   speedStop + dataSeparator + 
                                                   speedStop + stopDataIdentifier;
      MasterSerial2.println(String(dataPackage2));
    }    
    delay(100);
    menu = 1;
  }
}

void onConnect(){
  display.clearDisplay(); display.setTextSize(1); display.setTextColor(SSD1306_WHITE);
  display.setCursor(0,0);    display.print("Joystick Connected...");
  display.display();
}

void stopArucoMode() {
  autoPickAck = 0;
  autoPickForkliftRunning = false;

  FlagMode = 0;

  dataPackage2 = (String) startDataIdentifier + FlagMode + dataSeparator +
                 0 + dataSeparator +
                 0 + dataSeparator +
                 0 + dataSeparator +
                 0 + stopDataIdentifier;

  MasterSerial2.println(dataPackage2);

  pilih_menu_aruco = 0;
  display.clearDisplay();
}

// ==================== ARUCO MARKER MODE ====================
void robotArUcoMarker() {
  // Data dari Raspberry Pi
  FlagMode = menu;
  Serial.println(FlagMode);
  int aruco_id = (int)SerialData1[0];
  float marker_x = SerialData1[1];
  float marker_y = SerialData1[2];
  float marker_z = SerialData1[3];
  float marker_yaw = SerialData1[4];
  
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  
  // ===== LEVEL 1: MENU PEMILIHAN ARUCO =====
  if (pilih_menu_aruco == 0) {
    display.setCursor(0,0);  display.println(F("ArUco Marker Mode"));
    
    switch(menu_aruco_pilihan) {
      case 0: menu_aruco_pilihan = 1; break;
      
      case 1:  // Auto Mode dipilih
        display.setCursor(0,10); display.println(F(">"));
        display.setCursor(10,10); display.println(F("Auto Mode"));
        display.setCursor(10,20); display.println(F("X Axis Check"));
        display.setCursor(10,30); display.println(F("Z Axis Check"));
        display.setCursor(10,50); display.println(F("Forklift Check"));
        display.setCursor(10,40); display.println(F("Yaw Check"));
        display.display();
        
        if (PUSH_BUTTON_OK_IS_PRESSED) {
          delay(200);
          pilih_menu_aruco = 1;  // Masuk Auto Mode
          display.clearDisplay();
        }
        break;
        
      case 2:  // X Axis Check dipilih
        display.setCursor(0,20); display.println(F(">"));
        display.setCursor(10,10); display.println(F("Auto Mode"));
        display.setCursor(10,20); display.println(F("X Axis Check"));
        display.setCursor(10,30); display.println(F("Z Axis Check"));
        display.setCursor(10,50); display.println(F("Forklift Check"));
        display.setCursor(10,40); display.println(F("Yaw Check"));
        display.display();
        
        if (PUSH_BUTTON_OK_IS_PRESSED) {
          delay(200);
          pilih_menu_aruco = 2;  // Masuk X Axis Check
          display.clearDisplay();
        }
        break;
        
      case 3:  // Z Axis Check dipilih
        display.setCursor(0,30); display.println(F(">"));
        display.setCursor(10,10); display.println(F("Auto Mode"));
        display.setCursor(10,20); display.println(F("X Axis Check"));
        display.setCursor(10,30); display.println(F("Z Axis Check"));
        display.setCursor(10,50); display.println(F("Forklift Check"));
        display.setCursor(10,40); display.println(F("Yaw Check"));
        display.display();
        
        if (PUSH_BUTTON_OK_IS_PRESSED) {
          delay(200);
          pilih_menu_aruco = 3;  // Masuk Z Axis Check
          display.clearDisplay();
        }
        break;
        
      case 4:  // Yaw Check dipilih
        display.setCursor(0,40); display.println(F(">"));
        display.setCursor(10,10); display.println(F("Auto Mode"));
        display.setCursor(10,20); display.println(F("X Axis Check"));
        display.setCursor(10,30); display.println(F("Z Axis Check"));
        display.setCursor(10,40); display.println(F("Yaw Check"));
        display.setCursor(10,50); display.println(F("Forklift Check"));
        display.display();
        
        if (PUSH_BUTTON_OK_IS_PRESSED) {
          delay(200);
          pilih_menu_aruco = 4;  // Masuk Yaw Check
          display.clearDisplay();
        }
        break;
      case 5:  // Forklift Check dipilih
        display.setCursor(0,50); display.println(F(">"));
        display.setCursor(10,10); display.println(F("Auto Mode"));
        display.setCursor(10,20); display.println(F("X Axis Check"));
        display.setCursor(10,30); display.println(F("Z Axis Check"));
        display.setCursor(10,40); display.println(F("Yaw Check"));
        display.setCursor(10,50); display.println(F("Forklift Check"));
        display.display();

        if (PUSH_BUTTON_OK_IS_PRESSED) {
          delay(200);
          pilih_menu_aruco = 5;
          display.clearDisplay();
        }
        break;


      case 6:  // Auto Pick and Place
        display.setCursor(0,10); display.println(F(">"));
        display.setCursor(10,10); display.println(F("Auto PickPlace"));
        display.setCursor(10,50); display.println(F("Back"));
        display.display();

        if (PUSH_BUTTON_OK_IS_PRESSED) {
          delay(200);
          pilih_menu_aruco = 6;
          autoPickAck = 0;
          autoPickForkliftRunning = false;
          display.clearDisplay();
        }
        break;

      case 7:  // Back
        display.setCursor(0,50); display.println(F(">"));
        display.setCursor(10,10); display.println(F("Auto PickPlace"));
        display.setCursor(10,50); display.println(F("Back"));
        display.display();

        if (PUSH_BUTTON_OK_IS_PRESSED) {
          delay(200);
          menu = 1;
          pilih_menu_aruco = 0;
          menu_aruco_pilihan = 1;
          display.clearDisplay();
        }
        break;

      case 8:
        menu_aruco_pilihan = 7;
        break;
    }

    // Navigasi UP/DOWN untuk menu pemilihan
    if (PUSH_BUTTON_DOWN_IS_PRESSED) {
      delay(200);
      display.clearDisplay();
      menu_aruco_pilihan++;
    }
    if (PUSH_BUTTON_UP_IS_PRESSED) {
      delay(200);
      display.clearDisplay();
      menu_aruco_pilihan--;
    }
  }
  
  // ===== LEVEL 2: EKSEKUSI MODE YANG DIPILIH =====
  else {
    switch(pilih_menu_aruco) {
      
      // ===== AUTO MODE =====
      case 1:
        FlagMode = 19;
        
        display.setCursor(0,0);  display.println(F("Auto Mode"));
        display.setCursor(0,10); display.print("ID: "); display.print(aruco_id);
        display.setCursor(0,20); display.print("X: ");  display.print(marker_x, 2);
        display.setCursor(0,30); display.print("Y: ");  display.print(marker_y, 2);
        display.setCursor(0,40); display.print("Z: ");  display.print(marker_z, 2);
        display.setCursor(0,50); display.print("Yaw: "); display.print(marker_yaw, 1);
        display.display();
        
        dataPackage2 = (String) startDataIdentifier + FlagMode + dataSeparator +
                       aruco_id + dataSeparator +
                       marker_x + dataSeparator +
                       marker_y + dataSeparator +
                       marker_z + dataSeparator +
                       marker_yaw + stopDataIdentifier;
        MasterSerial2.println(dataPackage2);
        
        if (PUSH_BUTTON_OK_IS_PRESSED) {
          stopArucoMode();
          delay(200);
        }

        break;
      
      // ===== X AXIS CHECK =====
      case 2:
        FlagMode = 20;
        
        display.setCursor(0,0);  display.println(F("X Axis Check"));
        display.setCursor(0,10); display.print("Data X: "); display.print(marker_x, 2);
        display.setCursor(0,20); display.print("ID: ");    display.print(aruco_id);
        display.display();
        
        dataPackage2 = (String) startDataIdentifier + FlagMode + dataSeparator +
                       aruco_id + dataSeparator +
                       marker_x + dataSeparator +
                       marker_y + dataSeparator +
                       marker_z + dataSeparator +
                       marker_yaw + stopDataIdentifier;
        MasterSerial2.println(dataPackage2);
        
        if (PUSH_BUTTON_OK_IS_PRESSED) {
          stopArucoMode();
          delay(200);
        }
        break;
      // ===== Z AXIS CHECK =====
      case 3:
        FlagMode = 21;
        
        display.setCursor(0,0);  display.println(F("Z Axis Check"));
        display.setCursor(0,10); display.print("Data Z: "); display.print(marker_z, 2);
        display.setCursor(0,20); display.print("ID: ");    display.print(aruco_id);
        display.display();
        
        dataPackage2 = (String) startDataIdentifier + FlagMode + dataSeparator +
                       aruco_id + dataSeparator +
                       marker_x + dataSeparator +
                       marker_y + dataSeparator +
                       marker_z + dataSeparator +
                       marker_yaw + stopDataIdentifier;
        MasterSerial2.println(dataPackage2);
        
        if (PUSH_BUTTON_OK_IS_PRESSED) {
          stopArucoMode();
          delay(200);
        }
        break;
      // ===== YAW CHECK =====
      case 4:
        FlagMode = 22;
        
        display.setCursor(0,0);  display.println(F("Yaw Check"));
        display.setCursor(0,10); display.print("Data Yaw: "); display.print(marker_yaw, 1);
        display.setCursor(0,20); display.print("ID: ");       display.print(aruco_id);
        display.display();
        
        dataPackage2 = (String) startDataIdentifier + FlagMode + dataSeparator +
                       aruco_id + dataSeparator +
                       marker_x + dataSeparator +
                       marker_y + dataSeparator +
                       marker_z + dataSeparator +
                       marker_yaw + stopDataIdentifier;
        MasterSerial2.println(dataPackage2);
        
        if (PUSH_BUTTON_OK_IS_PRESSED) {
          stopArucoMode();
          delay(200);
        }
        break;
      // ===== FORKLIFT CHECK =====
      case 5:
        FlagMode = 23;

        display.setCursor(0,0);  display.println(F("Forklift Check"));
        display.setCursor(0,10); display.println(F("Motor 2 Master"));
        display.setCursor(0,20); display.println(F("UP   : Naik"));
        display.setCursor(0,30); display.println(F("DOWN : Turun"));
        display.setCursor(0,40); display.println(F("OK   : Back"));
        display.display();

        if (PUSH_BUTTON_UP_IS_PRESSED) {
          forkliftMotor(120);
        }
        else if (PUSH_BUTTON_DOWN_IS_PRESSED) {
          forkliftMotor(-120);
        }
        else if (PUSH_BUTTON_OK_IS_PRESSED) {
          forkliftMotor(0);
          delay(200);
          pilih_menu_aruco = 0;
          display.clearDisplay();
        }
        else {
          forkliftMotor(0);
        }

        break;
            // ===== AUTO PICK AND PLACE =====
      case 6:
      {
        FlagMode = 24;

        int slave_request = (int)SerialData2[0];

        display.setCursor(0,0);  display.println(F("Auto PickPlace"));
        display.setCursor(0,10); display.print("ID: "); display.print(aruco_id);
        display.setCursor(0,20); display.print("Req: "); display.print(slave_request);
        display.setCursor(0,30); display.print("Ack: "); display.print(autoPickAck);
        display.display();

        // Request 101 = forklift naik
        if (slave_request == 101) {
          if (!autoPickForkliftRunning) {
            autoPickForkliftRunning = true;
            autoPickForkliftTimer = millis();
            autoPickAck = 0;
          }

          if (millis() - autoPickForkliftTimer < 300) {
            forkliftMotor(120);      // naik
          }
          else {
            forkliftMotor(0);
            autoPickAck = 1;         // naik selesai
            autoPickForkliftRunning = false;
          }
        }

        // Request 102 = forklift turun
        else if (slave_request == 102) {
          if (!autoPickForkliftRunning) {
            autoPickForkliftRunning = true;
            autoPickForkliftTimer = millis();
            autoPickAck = 0;
          }

          if (millis() - autoPickForkliftTimer < 300) {
            forkliftMotor(-120);     // turun
          }
          else {
            forkliftMotor(0);
            autoPickAck = 2;         // turun selesai
            autoPickForkliftRunning = false;
          }
        }

        else {
          forkliftMotor(0);
          autoPickAck = 0;
          autoPickForkliftRunning = false;
        }

        dataPackage2 = (String) startDataIdentifier + FlagMode + dataSeparator +
                      aruco_id + dataSeparator +
                      marker_x + dataSeparator +
                      marker_y + dataSeparator +
                      marker_z + dataSeparator +
                      marker_yaw + dataSeparator +
                      autoPickAck + stopDataIdentifier;

        MasterSerial2.println(dataPackage2);

        if (PUSH_BUTTON_OK_IS_PRESSED) {
          stopArucoMode();
          delay(200);
          break;
        }
      }
      break;

    }
  }
}