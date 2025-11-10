#include <ESP32Servo.h>

Servo meuServo;

// Motor Direito
const int Motor_D_PWM_Pin = 13;     //PWM
const int Motor_D_DIR_Pin = 12;     //DIR
const int Motor_D_ENABLE_Pin = 14;  //Enable

// Motor Esquerdo
const int Motor_E_PWM_Pin = 25;     //PWM
const int Motor_E_DIR_Pin = 26;     //DIR
const int Motor_E_Enable_Pin = 27;  //Enable

// sensor ultrassônico
const int Trig_Pin = 21;
const int Echo_Pin = 22;

//Servo motor
const int Servomotor_Pin = 4;

//Sensor garra
const int Sensor_Garra_Pin = 33;

//Micro chaves
const int Micro_chave_D_Pin = 18;
const int Micro_chave_E_Pin = 19;

const int S1SC_Pin = 34;   // Sensor central
const int S2SD1_Pin = 35;  //Sensor direito 1
const int S3SE1_Pin = 39;  //Sensor esquerdo 1
const int S4SD2_Pin = 32;  //Sensor direito 2
const int S5SE2_Pin = 36;  //Sensor esquerdo 2

const int LED = 23;

const int frequencia = 10000;
const int resolucao = 8;

const int valor_AD_S1_BV = 2750;
const int valor_AD_S2_BV = 2550;
const int valor_AD_S3_BV = 2800;
const int valor_AD_S4_BV = 3050;
const int valor_AD_S5_BV = 2950;
const int valor_AD_VP = 3400;

/*|Branco|Branco c/ sobra  |Verde|Verde c/ sobra|Preto|
S1| 2605 |      2700	   | 3085|      3135	  | 4095|	
S2| 2415 |      2500	   | 3015|      3065	  | 4095|	
S3|	2658 |      2750	   | 3125|      3175	  | 4095|	
S4|	2935 |      3000	   | 3195|      3245	  | 4095|
S5| 2777 |      2900	   | 3166|      3216	  | 4095|*/


int angulo = 100;
int leituraSensorGarra = 0;
int leituraSensorS1 = 0;
int leituraSensorS2 = 0;
int leituraSensorS3 = 0;
int leituraSensorS4 = 0;
int leituraSensorS5 = 0;
int memoria = 0;
int Obs = 0;
int Resgatar = 0;
int Resgatando = 0;

unsigned long tempoSemLinha = 0;

// Parâmetros PID
float Kp = 50;  // proporcional
float Ki = 10;  // integral
float Kd = 4;   // derivativo

int velocidadeBase = 100;

// Variáveis PID
float erro = 0;
float erroAnterior = 0;
float integral = 0;
unsigned long tempoAnterior = 0;

// Estados do robô
enum EstadoRobo { SEGUINDO_LINHA,
                  DESVIANDO_OBJETO,
                  SEM_LINHA,
                  GIRO_ESQUERDA,
                  GIRO_DIREITA,
                  RESGATE,
                  RESGATE_REALIZADO};
EstadoRobo estadoAtual = SEGUINDO_LINHA;


float sensor_distancia() {
  digitalWrite(Trig_Pin, LOW);
  delayMicroseconds(2);
  digitalWrite(Trig_Pin, HIGH);
  delayMicroseconds(10);
  digitalWrite(Trig_Pin, LOW);
  long duracao = pulseIn(Echo_Pin, HIGH);
  float distancia = duracao * 0.0343 / 2;


  return distancia;
}

void moverServo(int x) {
  angulo = constrain(x, 0, 100);  // Garante que o ângulo está no intervalo válido
  meuServo.write(angulo);
}

// Mover para trás
void mover_Tras() {
  // Motor direito
  digitalWrite(Motor_D_DIR_Pin, LOW);
  digitalWrite(Motor_D_ENABLE_Pin, LOW);
  ledcWrite(Motor_D_PWM_Pin, velocidadeBase);

  // Motor esquerdo
  digitalWrite(Motor_E_DIR_Pin, LOW);
  digitalWrite(Motor_E_Enable_Pin, LOW);
  ledcWrite(Motor_E_PWM_Pin, velocidadeBase);
}

// Mover para Frente
void mover_Frente() {
  // Motor direito
  digitalWrite(Motor_D_DIR_Pin, HIGH);
  digitalWrite(Motor_D_ENABLE_Pin, LOW);
  ledcWrite(Motor_D_PWM_Pin, velocidadeBase);

  // Motor esquerdo
  digitalWrite(Motor_E_DIR_Pin, HIGH);
  digitalWrite(Motor_E_Enable_Pin, LOW);
  ledcWrite(Motor_E_PWM_Pin, velocidadeBase);
}

void curva_Esquerda() {
  // Motor direito
  digitalWrite(Motor_D_DIR_Pin, LOW);
  digitalWrite(Motor_D_ENABLE_Pin, LOW);
  ledcWrite(Motor_D_PWM_Pin, velocidadeBase);

  // Motor esquerdo
  digitalWrite(Motor_E_DIR_Pin, HIGH);
  digitalWrite(Motor_E_Enable_Pin, LOW);
  ledcWrite(Motor_E_PWM_Pin, velocidadeBase);
}

void curva_Direita() {
  // Motor direito
  digitalWrite(Motor_D_DIR_Pin, HIGH);
  digitalWrite(Motor_D_ENABLE_Pin, LOW);
  ledcWrite(Motor_D_PWM_Pin, velocidadeBase);

  // Motor esquerdo
  digitalWrite(Motor_E_DIR_Pin, LOW);
  digitalWrite(Motor_E_Enable_Pin, LOW);
  ledcWrite(Motor_E_PWM_Pin, velocidadeBase);
}

// Parar movimentos
void Frear() {
  // Motor direito
  digitalWrite(Motor_D_DIR_Pin, LOW);
  digitalWrite(Motor_D_ENABLE_Pin, LOW);
  ledcWrite(Motor_D_PWM_Pin, 0);

  // Motor esquerdo
  digitalWrite(Motor_E_DIR_Pin, LOW);
  digitalWrite(Motor_E_Enable_Pin, LOW);
  ledcWrite(Motor_E_PWM_Pin, 0);
}

void moverMotores(int velEsq, int velDir) {
  digitalWrite(Motor_E_DIR_Pin, HIGH);
  digitalWrite(Motor_E_Enable_Pin, LOW);
  analogWrite(Motor_E_PWM_Pin, velEsq);

  digitalWrite(Motor_D_DIR_Pin, HIGH);
  digitalWrite(Motor_D_ENABLE_Pin, LOW);
  analogWrite(Motor_D_PWM_Pin, velDir);
}

void Retornar() {
  Frear();
  delay(500);
  Girar_Direita();
  leituraSensorS4 = analogRead(S4SD2_Pin);
  while (leituraSensorS4 < valor_AD_VP) {
    Girar_Direita();
    leituraSensorS4 = analogRead(S4SD2_Pin);
  }
  Girar_Direita();
  leituraSensorS1 = analogRead(S1SC_Pin);
  while (leituraSensorS1 < valor_AD_VP) {
    Girar_Direita();
    leituraSensorS1 = analogRead(S1SC_Pin);
  }
}

void Girar_Esquerda() {
  Serial.println("Girar esquerda");
  // Motor direito
  digitalWrite(Motor_D_DIR_Pin, LOW);
  digitalWrite(Motor_D_ENABLE_Pin, LOW);
  ledcWrite(Motor_D_PWM_Pin, 100);

  // Motor esquerdo
  digitalWrite(Motor_E_DIR_Pin, HIGH);
  digitalWrite(Motor_E_Enable_Pin, LOW);
  ledcWrite(Motor_E_PWM_Pin, 100);
}

void Girar_Direita() {
  Serial.println("Girar Direita");
  // Motor direito
  digitalWrite(Motor_D_DIR_Pin, HIGH);
  digitalWrite(Motor_D_ENABLE_Pin, LOW);
  ledcWrite(Motor_D_PWM_Pin, 100);

  // Motor esquerdo
  digitalWrite(Motor_E_DIR_Pin, LOW);
  digitalWrite(Motor_E_Enable_Pin, LOW);
  ledcWrite(Motor_E_PWM_Pin, 100);
}

void Corrigir_Direita() {
  // Motor direito
  digitalWrite(Motor_D_DIR_Pin, HIGH);
  digitalWrite(Motor_D_ENABLE_Pin, LOW);
  ledcWrite(Motor_D_PWM_Pin, 120);

  // Motor esquerdo
  digitalWrite(Motor_E_DIR_Pin, LOW);
  digitalWrite(Motor_E_Enable_Pin, LOW);
  ledcWrite(Motor_E_PWM_Pin, 120);
}

void Corrigir_Esquerda() {
  // Motor direito
  digitalWrite(Motor_D_DIR_Pin, LOW);
  digitalWrite(Motor_D_ENABLE_Pin, LOW);
  ledcWrite(Motor_D_PWM_Pin, 120);

  // Motor esquerdo
  digitalWrite(Motor_E_DIR_Pin, HIGH);
  digitalWrite(Motor_E_Enable_Pin, LOW);
  ledcWrite(Motor_E_PWM_Pin, 120);
}

void Obstaculo() {
  curva_Direita();
  delay(1300);
  Frear();
  delay(500);
  mover_Frente();
  delay(3000);
  Frear();
  delay(500);
  curva_Esquerda();
  delay(1600);
  Frear();
  delay(500);
  mover_Frente();
  delay(4500);
  Frear();
  delay(500);
  curva_Esquerda();
  delay(1000);
  Frear();
  delay(500);
  mover_Frente();
  ler_sensores();
  while (leituraSensorS1 < valor_AD_VP) {
    mover_Frente();
    ler_sensores();
  }
  mover_Frente();
  delay(200);
  curva_Direita();
  ler_sensores();
  while (leituraSensorS1 < valor_AD_VP) {
    curva_Direita();
    ler_sensores();
  }
  Obs = 1;
}

void imprime_Sensores() {
  Serial.print("Sensor S5: ");
  Serial.print(leituraSensorS5);
  Serial.print("|");
  Serial.print("Sensor S3: ");
  Serial.print(leituraSensorS3);
  Serial.print("|");
  Serial.print("Sensor S1: ");
  Serial.print(leituraSensorS1);
  Serial.print("|");
  Serial.print("Sensor S2: ");
  Serial.print(leituraSensorS2);
  Serial.print("|");
  Serial.print("Sensor S4: ");
  Serial.println(leituraSensorS4);
}

void ler_sensores() {

  leituraSensorS1 = analogRead(S1SC_Pin);
  leituraSensorS2 = analogRead(S2SD1_Pin);
  leituraSensorS3 = analogRead(S3SE1_Pin);
  leituraSensorS4 = analogRead(S4SD2_Pin);
  leituraSensorS5 = analogRead(S5SE2_Pin);

  imprime_Sensores();
}

void seguirLinhaPID() {
  Serial.println("Seguir linha PID");
  ler_sensores();

  int S1 = (leituraSensorS1 < valor_AD_VP) ? 0 : 1;
  int S2 = (leituraSensorS2 < valor_AD_VP) ? 0 : 1;
  int S3 = (leituraSensorS3 < valor_AD_VP) ? 0 : 1;
  int S4 = (leituraSensorS4 < valor_AD_VP) ? 0 : 1;
  int S5 = (leituraSensorS5 < valor_AD_VP) ? 0 : 1;


  int somaPesos = (S1 * 0) + (S2 * 1) + (S3 * -1) + (S4 * 2) + (S5 * -2);
  int numAtivos = S1 + S2 + S3 + S4 + S5;

  if (numAtivos > 0) {
    erro = (float)somaPesos / numAtivos;
  } else {
  }

  //Calcular PID
  unsigned long tempoAtual = millis();
  float deltaT = (tempoAtual - tempoAnterior) / 1000.0;  // em segundos
  tempoAnterior = tempoAtual;

  //Integral
  integral += erro * deltaT;

  //Derivada
  float derivada = (erro - erroAnterior) / deltaT;
  erroAnterior = erro;

  //Controle PID
  float correcao = (Kp * erro) + (Ki * integral) + (Kd * derivada);

  //Calcular velocidades
  int velEsq = velocidadeBase - correcao;
  int velDir = velocidadeBase + correcao;

  velEsq = constrain(velEsq, 0, 120);
  velDir = constrain(velDir, 0, 120);

  moverMotores(velEsq, velDir);
}

void Falha_linha() {
  mover_Frente();
  if (memoria == 0) {
    tempoSemLinha = millis();
    memoria = 1;
    mover_Frente();
    Serial.print("Memoria depois do if meoria = 0: ");
    Serial.print(memoria);
    Serial.print("tempoSemLinha: ");
    Serial.println(tempoSemLinha);
  } else if (memoria == 1) {
    if ((millis() - tempoSemLinha) < 1400) {
      mover_Frente();
      Serial.print("Memoria dentro do else if meoria == 1: ");
      Serial.print(memoria);
      Serial.print("tempoSemLinha: ");
      Serial.println(tempoSemLinha);
    } else {
      Frear();
      delay(300);
      mover_Tras();
      leituraSensorS1 = analogRead(S1SC_Pin);
      while (leituraSensorS1 < valor_AD_VP) {
        mover_Tras();
        leituraSensorS1 = analogRead(S1SC_Pin);
      }
    }
  }
  ler_sensores();
  if (leituraSensorS1 > valor_AD_VP || leituraSensorS2 > valor_AD_VP || leituraSensorS3 > valor_AD_VP || leituraSensorS4 > valor_AD_VP || leituraSensorS5 > valor_AD_VP) {
    memoria = 0;
  }
}

void RESGATAR_OBJETO() {
  if (Resgatando == 0) {
    leituraSensorGarra = analogRead(Sensor_Garra_Pin);
    if (leituraSensorGarra > 1000) {
      Frear();
      delay(200);
      angulo = 0;
      moverServo(angulo);
      Resgatando = 1;
      Retornar();
      integral = 0;
      erroAnterior = 0;
    }
  }
}

void setup() {
  Serial.begin(9600);
  meuServo.attach(Servomotor_Pin, 500, 2400);
  meuServo.write(100);
  ledcAttach(Motor_D_PWM_Pin, frequencia, resolucao);
  ledcAttach(Motor_E_PWM_Pin, frequencia, resolucao);

  pinMode(Echo_Pin, INPUT);
  pinMode(Sensor_Garra_Pin, INPUT);
  pinMode(Micro_chave_D_Pin, INPUT_PULLUP);
  pinMode(Micro_chave_E_Pin, INPUT_PULLUP);
  pinMode(S1SC_Pin, INPUT);
  pinMode(S2SD1_Pin, INPUT);
  pinMode(S3SE1_Pin, INPUT);
  pinMode(S4SD2_Pin, INPUT);
  pinMode(S5SE2_Pin, INPUT);

  pinMode(Motor_D_DIR_Pin, OUTPUT);
  pinMode(Motor_D_ENABLE_Pin, OUTPUT);
  pinMode(Motor_E_DIR_Pin, OUTPUT);
  pinMode(Motor_E_Enable_Pin, OUTPUT);
  pinMode(Trig_Pin, OUTPUT);
  pinMode(LED, OUTPUT);

  digitalWrite(Motor_D_DIR_Pin, LOW);
  digitalWrite(Motor_D_ENABLE_Pin, LOW);
  digitalWrite(Motor_E_DIR_Pin, LOW);
  digitalWrite(Motor_E_Enable_Pin, LOW);
  digitalWrite(LED, HIGH);

  tempoAnterior = millis();
}

void loop() {
  ler_sensores();  // Atualiza leituras
  float distancia = sensor_distancia();

  switch (estadoAtual) {

    //SEGUINDO LINHA 
    case SEGUINDO_LINHA:
      seguirLinhaPID();
      //Detecção de obstáculo
      if (distancia < 20 && Obs == 0) {
        Serial.println("Mudando para DESVIANDO_OBJETO");
        Frear();
        delay(500);
        integral = 0;
        erroAnterior = 0;
        estadoAtual = DESVIANDO_OBJETO;
      }


      //Falha de linha
      else if (leituraSensorS1 < valor_AD_S1_BV && leituraSensorS2 < valor_AD_S2_BV && leituraSensorS3 < valor_AD_S3_BV && leituraSensorS4 < valor_AD_S4_BV && leituraSensorS5 < valor_AD_S5_BV) {
        delay(200);
        ler_sensores();
        if (leituraSensorS1 < valor_AD_S1_BV && leituraSensorS2 < valor_AD_S2_BV && leituraSensorS3 < valor_AD_S3_BV && leituraSensorS4 < valor_AD_S4_BV && leituraSensorS5 < valor_AD_S5_BV) {
          Serial.println("Mudando para SEM_LINHA");
          integral = 0;
          erroAnterior = 0;
          estadoAtual = SEM_LINHA;
        }
      }

      //Detecção da área de resgate
      else if (leituraSensorS1 > valor_AD_VP && leituraSensorS2 > valor_AD_VP && leituraSensorS3 > valor_AD_VP && leituraSensorS4 > valor_AD_VP && leituraSensorS5 > valor_AD_VP) {
        delay(160);
        ler_sensores();
        if (leituraSensorS1 > valor_AD_VP && leituraSensorS2 > valor_AD_VP && leituraSensorS3 > valor_AD_VP && leituraSensorS4 > valor_AD_VP && leituraSensorS5 > valor_AD_VP) {
          if (Resgatando == 0) {
            digitalWrite(LED, LOW);
            Serial.println("Mudando para AREA_RESGATE");
            Resgatar = 1;
            integral = 0;
            erroAnterior = 0;
          } else if (Resgatando == 1) {
            digitalWrite(LED, HIGH);
            integral = 0;
            erroAnterior = 0;
            estadoAtual = RESGATE_REALIZADO;
          }
        }
      }
      
      //Giro esquerda
      else if (leituraSensorS1 > valor_AD_VP && leituraSensorS3 > valor_AD_VP && leituraSensorS5 > valor_AD_VP) {
        Serial.println("Mudando para GIRO_ESQUERDA");
        integral = 0;
        erroAnterior = 0;
        estadoAtual = GIRO_ESQUERDA;
      }

      //Giro direita
      else if (leituraSensorS1 > valor_AD_VP && leituraSensorS2 > valor_AD_VP && leituraSensorS4 > valor_AD_VP) {
        Serial.println("Mudando para GIRO_DIREITA");
        integral = 0;
        erroAnterior = 0;
        estadoAtual = GIRO_DIREITA;
      }

      //Detecção de obstáculo na área de resgate
      else if (Resgatando == 0) {
        if (distancia < 10 && Resgatar == 1) {
          Serial.println("Mudando para AREA_RESGATE");
          integral = 0;
          erroAnterior = 0;
          estadoAtual = RESGATE;
        }
      }

      break;

    //DESVIANDO OBJETO
    case DESVIANDO_OBJETO:
      Serial.println("Estado: DESVIANDO_OBJETO");
      Obstaculo();
      integral = 0;
      erroAnterior = 0;
      estadoAtual = SEGUINDO_LINHA;
      break;

    //SEM LINHA
    case SEM_LINHA:
      Serial.println("Estado: SEM_LINHA");
      Falha_linha();
      Serial.print("Memoria após falha linha: ");
      Serial.println(memoria);
      estadoAtual = SEGUINDO_LINHA;
      break;

    //GIRO ESQUERDA
    case GIRO_ESQUERDA:
      Serial.println("Estado: GIRO_ESQUERDA");
      mover_Frente();
      delay(200);
      Girar_Esquerda();
      ler_sensores();
      while (leituraSensorS1 < valor_AD_VP) {
        Girar_Esquerda();
        ler_sensores();
      }
      estadoAtual = SEGUINDO_LINHA;
      break;

    //GIRO DIREITA
    case GIRO_DIREITA:
      Serial.println("Estado: GIRO_DIREITA");
      mover_Frente();
      delay(200);
      Girar_Direita();
      ler_sensores();
      while (leituraSensorS1 < valor_AD_VP) {
        Girar_Direita();
        ler_sensores();
      }
      estadoAtual = SEGUINDO_LINHA;
      break;


    //RESGATE
    case RESGATE:
      Serial.println("Estado: RESGATE");
      RESGATAR_OBJETO();
      estadoAtual = SEGUINDO_LINHA;
      break;

    //RESGATE REALIZADO
    case RESGATE_REALIZADO:
      Serial.println("Estado: RESGATE_REALIZADO");
      Frear();
      delay(200);
      angulo = 100;
      moverServo(angulo);
      delay(200);
      mover_Tras();
      delay(2000);
      Frear();
      angulo = 0;
      moverServo(angulo);
      delay(500);
      angulo = 100;
      moverServo(angulo);
      delay(500);
      angulo = 0;
      moverServo(angulo);
      delay(500);
      angulo = 100;
      moverServo(angulo);
      while (true) {
        Frear();
      }
      break;
  }
  delay(3);
}