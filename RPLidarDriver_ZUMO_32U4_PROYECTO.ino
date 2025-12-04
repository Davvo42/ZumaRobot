#include <Wire.h>
#include <Zumo32U4.h>
Zumo32U4Motors motors;
#include "RPLidar.h"
RPLidar lidar;
#define RPLIDAR_MOTOR 3

// Parametros de muestras y angulos
#define N_MUESTRAS 5
#define AngleFront1 357
#define AngleFront2 3
#define AngleLeft1 357
#define AngleLeft2 359
#define AngleRight1 1
#define AngleRight2 3

// Parametros de velocidad y distancias
#define VELOCIDAD_BAJA 100
#define VELOCIDAD_ALTA 400
#define VELOCIDAD_TURN 150
#define Distancia_turn 300
#define Distancia_seguridad 100

// funciones que tenemos en el ficher RPLIDAR.cpp:
// lidar.FilterErrors(muestras, N_MUESTRAS, distance);
// lidar.GetMedia(muestras, N_MUESTRAS);

bool esperaMediciones = true;  // estamos esperando mediciones?
int Counter = 0;   // el numero de mediciones que tenemos que esperar
int tempo_avvicinamento = 1000;   // el tiempo final que tenemos que usar para ir adelante hacia de la pelota
struct RegistroMovimenti {
    long tempoSinistra = 0;  // Tiempo total izq
    long tempoDestra = 0;    // Tiempo total derecha
    int numeroSvolte = 0;             // Numero total de giros
    int direzioneAttuale = 0;         // -1 = izq, 1 = der, 0 = delante
    unsigned long ultimoCambio = millis();  // Tiempo del ultimo cambio di direcion
    bool tempoAggiornato = false;     // La flag

    // Tenemos que añadir tiempo solo cúando no estamos delante
    void aggiornaTempo() {
        if (direzioneAttuale != 0) {  // Izq o der??? En caso entra aqui
            unsigned long tempoTrascorso = millis() - ultimoCambio; // upload
            if (direzioneAttuale < 0) tempoSinistra += tempoTrascorso; // más tiempo a izq
            else if (direzioneAttuale > 0) tempoDestra += tempoTrascorso;  // más tiempo a der
            tempoAggiornato = true;  // upload de la flag
            ultimoCambio = millis(); // y del tiempo de referencia
        }
        
    }

    // Nueva direcion
    void nuovaSvolta(int nuovaDirezione) {
        numeroSvolte++;  
        direzioneAttuale += nuovaDirezione;  // nueva direción
        ultimoCambio = millis(); // Nuevos tiempos
        tempoAggiornato = false; // y la flag
    }

    // Print del registro (opcional)
    void mostraRegistro() {
        Serial.println("==== REGISTRO MOVIMIENTOS ====");
        Serial.print("Numero de giros: "); Serial.println(numeroSvolte);
        Serial.print("Direcion actual: ");
        if (direzioneAttuale < 0) Serial.println("IZQUIERDA");
        else if (direzioneAttuale > 0) Serial.println("DERECHA");
        else Serial.println("DELANTE");
        Serial.print("Tiempo total IZQ: "); Serial.println(tempoSinistra / 1000.0);
        Serial.print("Tiempo total DER: "); Serial.println(tempoDestra / 1000.0);
        Serial.println("=============================");
    }
};

RegistroMovimenti registro;

unsigned long ultimoLog = 0; // OPCIONAL

void setup() 
{
  // bind the RPLIDAR driver to the arduino hardware serial
  Serial.begin(115200);
  lidar.begin(Serial1);
  
  // set pin modes
  pinMode(RPLIDAR_MOTOR, OUTPUT);
   pinMode(16, OUTPUT);
}


void loop(){

if (IS_OK(lidar.waitPoint())) 
     {

      if (millis() - ultimoLog >= 10000) { // Cada 10 segundos dibujamos el registro
        registro.mostraRegistro();
        ultimoLog = millis();
      }
      
      float distance = lidar.getCurrentPoint().distance; //distance value in mm unit
      float angle    = lidar.getCurrentPoint().angle; //anglue value in degree
      bool  startBit = lidar.getCurrentPoint().startBit; //whether this point is belong to a new scan
      byte  quality  = lidar.getCurrentPoint().quality; //quality of the current measurement 

      // todos los arrays y las medias que iremos a cargar
      float muestras_front [N_MUESTRAS];
      float muestras_izq [N_MUESTRAS];
      float muestras_der [N_MUESTRAS];
      float media_front;
      float media_izq;
      float media_der;

      // Si estamos en el primero estado
      
      if (registro.numeroSvolte < 3){
        
      if (angle > AngleFront1 || angle < AngleFront2){ // solo tomamos angulos en el range

      
      Counter += 1;
      if (Counter > 50)
          esperaMediciones = false;
      
      lidar.FilterErrors(muestras_front, N_MUESTRAS, distance);  // filtrar y upload de las muestras
      media_front =  lidar.GetMedia(muestras_front, N_MUESTRAS);  // hacemos la media
      
         if ((angle > AngleRight1) && (angle < AngleRight2)){  // Hacemos lo mismo si el angulo fuera en este range (de izquierda)
             lidar.FilterErrors(muestras_der, N_MUESTRAS, distance);
             media_der =  lidar.GetMedia(muestras_der, N_MUESTRAS); 
         }


         if ((angle > AngleLeft1) && (angle < AngleLeft2)){ // Hacemos lo mismo si el angulo fuera en este range (de derecha)
             lidar.FilterErrors(muestras_izq, N_MUESTRAS, distance);
             media_izq =  lidar.GetMedia(muestras_izq, N_MUESTRAS); 
         }


         
         if ( (media_front < Distancia_seguridad) && (esperaMediciones == false))  // Si la distancia fuera demasiado pequeña vamos atrás
            {
             //Serial.println("Distance too short: go back");
             lidar.GoBack(VELOCIDAD_ALTA, motors);
            }

            
         else if ( (Distancia_seguridad <= media_front) && (media_front <= Distancia_turn) && (esperaMediciones == false)){  // Giramos donde la distancia sea más alta (izq o der)
                esperaMediciones = true;
                Counter = 0;
                Serial.print("Actual left distance and right distance: ");
                Serial.print(media_izq);
                Serial.print("       ");
                Serial.println(media_der);
                
                if (media_izq > media_der){
                    Serial.print("Turn left!");
                    registro.nuovaSvolta(-1);
                    lidar.TurnLeft(VELOCIDAD_TURN, motors);
                }
                else {
                    Serial.println("Turn right!");
                    registro.nuovaSvolta(1);
                    lidar.TurnRight(VELOCIDAD_TURN, motors);
                }

                motors.setLeftSpeed(0);
                motors.setRightSpeed(0);
             }

            
            else if ((media_front >= Distancia_turn) && (esperaMediciones == false)){   // Si la distancia fuera demasiado alta tenemos que ir delante
                lidar.GoForward(VELOCIDAD_BAJA, motors);
                if (!registro.tempoAggiornato) registro.aggiornaTempo();
            }
          }
        }


      



      else{    // en esto estado tenemos solo que volver en la linea recta de antes

           registro.mostraRegistro();  // OPCIONAL
           float distance_gap = registro.tempoDestra - registro.tempoSinistra; // si el distance gap fuera menor que 0 iremos a derecha, mayor que 0 a la izquierda
           Serial.print("Current distance gap:   ");
           Serial.println(distance_gap);
           if (distance_gap > 0){  // Tenemos que volver a la izq
                  Serial.println("Caso 1: tenemos que volver a la IZQ");
                  if (registro.direzioneAttuale < 0){   // Si estamos iendo a la izq, solo tenemos que ir delante
                      lidar.GoForward(VELOCIDAD_BAJA, motors);
                      delay(abs(distance_gap));
                      Serial.println("We filled up the distrance gap");
                      lidar.GoForward(0, motors);
                  }
                  else { // Si estamos iendo a la der, tenemos que girar dos veces y volver a la izq
                      lidar.TurnLeft(VELOCIDAD_TURN, motors);
                      lidar.TurnLeft(VELOCIDAD_TURN, motors);
                      Serial.println("Turned left twice");
                      lidar.GoForward(VELOCIDAD_BAJA, motors);
                      delay(abs(distance_gap));
                      Serial.println("We filled up the distrance gap");
                      lidar.GoForward(0, motors);
                  }
                  lidar.TurnRight(VELOCIDAD_TURN, motors);   
           }

          else {   // Tenemos que volver a la der
                  Serial.println("Caso 2: tenemos que volver a la DER");
                  if (registro.direzioneAttuale > 0){   // Si estamos iendo a la der, solo tenemos que ir delante
                      lidar.GoForward(VELOCIDAD_BAJA, motors);
                      delay(abs(distance_gap));
                      Serial.println("We filled up the distrance gap");
                      lidar.GoForward(0, motors);
                  }
                  else {// Si estamos iendo a la izq, tenemos que girar dos veces y volver a la der
                      lidar.TurnRight(VELOCIDAD_TURN, motors);
                      lidar.TurnRight(VELOCIDAD_TURN, motors);
                      Serial.println("Turned right twice");
                      lidar.GoForward(VELOCIDAD_BAJA, motors);
                      delay(abs(distance_gap));
                      Serial.println("We filled up the distrance gap");
                      lidar.GoForward(0, motors);
                  }
                  lidar.TurnLeft(VELOCIDAD_TURN, motors);
          }

          // AQUI empieza el tercero estado: tenemos que ir a petear la pelota
          bool secondloop = true;   // flag para salir del loop
          int wait = 0;          // las medidas que tenemos que esperar seran 10
          while (secondloop == true){
             distance = lidar.getCurrentPoint().distance;  //tomamos distancias y angulos
             angle    = lidar.getCurrentPoint().angle; 
             if (angle > AngleFront1 || angle < AngleFront2){  // Si estuvieramos en el range corecto
                 Serial.print("Hoy tomato la medida ");
                 Serial.println(wait);
                 lidar.FilterErrors(muestras_front, N_MUESTRAS, distance);  // hacemos la media de las nuevas medidas
                 media_front =  lidar.GetMedia(muestras_front, N_MUESTRAS);
                 wait ++;
             }
             if ((wait > 10)&&(media_front < 600)){  // Si la pelota fuera en un range corecto, despues de 10 medidas
                 Serial.println("Objeto visto! Inicio de acercarse...");
                 delay(500);
                 lidar.GoForwardHighSpeed(VELOCIDAD_ALTA, motors);  // maxima velocidad y la colpimos
                 delay(tempo_avvicinamento);  // despues de un tiempo fijo
                 lidar.GoForward(0, motors);   // El robot para
                 Serial.println("IMPACTO! Robot fijo.");
                 secondloop = false;   // Y salimos del loop
             }

             
            
          }

      // end of the duty
      delay(10000);
      }



 
}
            
      
 else 
     {
        digitalWrite(RPLIDAR_MOTOR, 0); //stop the rplidar motor
    
        // try to detect RPLIDAR... 
        rplidar_response_device_info_t info;
    
        if (IS_OK(lidar.getDeviceInfo(info, 100))) 
          {
          // detected...
          lidar.startScan();
       
          // start motor rotating at max allowed speed
          digitalWrite(RPLIDAR_MOTOR, 1);
          delay(1000);
          }
      }
}
