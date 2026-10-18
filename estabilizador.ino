/*
  ============================================================
  ESTABILIZADOR - VERSAO 0.3 (GIMBAL EXPERIMENTAL)
  ============================================================

  Projeto Interdisciplinar III: Suporte estabilizador para pessoas com Parkinson e
  outras dificuldades motoras.

  Versao 0.3 - OTIMIZACAO DE VELOCIDADE DE RESPOSTA (base: v0.2):
  - Ciclo unico de controle a 200 Hz: le o MPU6050, calcula os angulos e
    atualiza os servos NA MESMA passada (sem esperar o timer de 20 ms).
  - dt real medido com micros() (antes: millis(), resolucao de 1 ms).
  - Filtro interno do MPU6050: 21 Hz -> 44 Hz (menos atraso, ainda filtra vibracao).
  - Filtro complementar definido por constante de tempo (independe da taxa).
  - Filtro do acelerometro mais leve e rejeicao de aceleracao linear (|a| != g).
  - Predicao por giroscopio (avanco de fase) para compensar o atraso do servo.
  - Zona morta suave (sem salto) e menor; slew em graus/segundo com dt real.
  - Servos comandados em microssegundos (resolucao < 1 grau, sem degraus).
  - Serial nao bloqueante (so imprime se houver espaco no buffer).
  - Mantidos: calibracao, compensacao do giroscopio, inversao de eixos,
    limites mecanicos, SERVO_CONTROL_ENABLED e a estrutura de funcoes.

  IMPORTANTE:
  Este firmware NAO e um dispositivo medico. E um prototipo experimental
  de gimbal de 2 eixos para teste mecanico/eletronico. Teste primeiro SEM
  CARGA e com movimentos pequenos.

  Hardware:
  - ESP32-WROOM-32
  - MPU6050 (I2C)
  - 2x SG90 (GPIO 25 e 26)
  - Alimentacao dos servos em 5V externo
  - GND da fonte dos servos conectado ao GND do ESP32

  Bibliotecas:
  - Wire (padrao)
  - Adafruit_MPU6050
  - Adafruit_Sensor
  - ESP32Servo
  - math.h
*/

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_MPU6050.h>
#include <ESP32Servo.h>
#include <math.h>

// ============================================================
// CONFIGURACOES DO SISTEMA
// ============================================================

const bool DEBUG_MODE = false;

// ---- MPU6050 ----
const uint8_t MPU6050_ENDERECO_I2C = 0x68;

// Pinos I2C (mantidos do codigo original)
const uint8_t PINO_I2C_SDA = 14;
const uint8_t PINO_I2C_SCL = 27;

const uint32_t FREQUENCIA_I2C_HZ = 400000;
const uint32_t SERIAL_BAUD_RATE = 115200;

// Ciclo de controle (leitura + angulos + servos): 5000 us = 200 Hz.
// Pode-se testar 4000 ou 3000 us; o servo SG90 so "enxerga" 1 pulso a cada 20 ms.
const uint32_t INTERVALO_LEITURA_US = 5000;

// Se uma leitura falhar, dt maior que isso e descartado (evita salto no angulo)
const float DT_MAX_S = 0.050;

// Intervalo de impressao no Serial
const uint16_t INTERVALO_IMPRESSAO_MS = 500;

// Filtro interno (DLPF) do MPU6050. Atraso aproximado (datasheet):
//   21 Hz ~ 8,5 ms | 44 Hz ~ 4,8 ms | 94 Hz ~ 3 ms | 184 Hz ~ 2 ms
// Com amostragem de 200 Hz, 44 Hz tambem evita aliasing de vibracao dos servos.
const mpu6050_bandwidth_t MPU_BANDA_FILTRO = MPU6050_BAND_44_HZ;

// ---- Calibracao ----
const uint16_t AMOSTRAS_CALIBRACAO = 500;
const uint16_t INTERVALO_CALIBRACAO_MS = 3;

// ---- Filtro complementar ----
// Definido pela constante de tempo (s): abaixo dela manda o giroscopio
// (resposta rapida), acima dela o acelerometro corrige a deriva.
// 0,5 s equivale ao alpha 0,98 antigo a 100 Hz (0,49 s), mas agora
// permanece igual se a taxa de amostragem mudar.
// Menor = corrige deriva mais rapido, mas deixa a vibracao/aceleracao entrar.
const float COMPLEMENTARY_TAU_S = 0.5;

// Rejeicao de aceleracao linear: se |a| fugir de 1 g mais que essa fracao,
// o acelerometro nao corrige o angulo naquela amostra (so o giroscopio).
const float ACCEL_TOLERANCIA_G = 0.15;

// ---- Filtro passa-baixa do acelerometro ----
// Antes 0,22 (atraso ~35 ms a 100 Hz). Como o filtro complementar so usa o
// acelerometro abaixo de ~0,3 Hz, esse atraso nao ajuda; 0,4 a 200 Hz = ~7,5 ms.
const float FILTRO_ALPHA = 0.4;

// Constante da gravidade
const float GRAVIDADE_MS2 = 9.80665;

// ============================================================
// CONFIGURACOES DOS SERVOS
// ============================================================

const uint8_t PINO_SERVO_X = 25;
const uint8_t PINO_SERVO_Y = 26;

// Posicao central e limites de seguranca
const int SERVO_CENTRO = 90;
const int SERVO_MIN = 20;
const int SERVO_MAX = 160;

// Largura de pulso para 0 e 180 graus (centro 90 = 1500 us).
// Se o seu SG90 batia no fim de curso com valores diferentes, ajuste aqui.
const int SERVO_US_MIN = 500;
const int SERVO_US_MAX = 2500;

// Frequencia do PWM do servo. SG90 e analogico: 50 Hz e o padrao seguro.
// (Opcional/experimental: ~100 Hz reduz ~10 ms de atraso medio, mas pode
//  aquecer ou zumbir. So teste com o servo sem carga e observe.)
const int SERVO_PWM_HZ = 50;

// Inversao de eixos (ajuste fino sem mexer na matematica)
const bool SERVO_X_INVERT = false;
const bool SERVO_Y_INVERT = true;

// Modo de teste: false = servos parados em 90, true = controle ativo
bool SERVO_CONTROL_ENABLED = true;

// Onde o MPU6050 esta montado:
//   false = na BASE (parte que o usuario inclina; o servo move a plataforma):
//           servo = -GAIN * inclinacao (malha aberta, como na v0.2).
//           Ganho ideal = 1,0 (compensacao 1:1); acima disso sobrecompensa.
//   true  = na PLATAFORMA (o sensor se move junto com os servos):
//           o angulo medido e o erro real; usa integrador para zerar o erro.
//           (modo opcional, so em simulacao; confirme o sentido com cuidado)
const bool SENSOR_NA_PLATAFORMA = false;

// Ganhos proporcionais (comece baixo!)
float GAIN_X = 1.2;   // Roll  -> Servo X
float GAIN_Y = 1.2;   // Pitch -> Servo Y

// Ganho do integrador (1/s), usado so se SENSOR_NA_PLATAFORMA = true
const float GAIN_INTEGRAL = 20.0;

// Predicao por giroscopio (s): o alvo usa angulo + taxa * tempo.
// Compensa o atraso do PWM + servo. 0 = desligado. Faixa util: 0,015 a 0,035.
// Acima do atraso real o servo passa do ponto em inversoes rapidas.
const float TEMPO_PREDICAO_S = 0.025;

// Zona morta suave: erros menores que isso sao ignorados e, acima dele,
// o excedente e usado (sem degrau na saida) (graus)
const float DEAD_ZONE = 0.4;

// Correcao maxima em graus (evita que servo va para extremos)
const float MAX_CORRECTION = 40.0;

// Velocidade maxima de aproximacao dos servos (graus por SEGUNDO).
// Antes: 2 graus a cada 20 ms = 100 graus/s. SG90 sem carga: ~0,1 s/60 graus
// (~500 graus/s); com carga bem menos. 400 evita saltos bruscos sem limitar.
const float SERVO_SLEW_DPS = 400.0;

// ============================================================
// ESTRUTURAS DE DADOS
// ============================================================

struct Aceleracao3D { float x, y, z; };
struct Giroscopio3D  { float x, y, z; };

struct OffsetsSensor {
  float accelX, accelY, accelZ;
  float gyroX, gyroY, gyroZ;
};

// ============================================================
// VARIAVEIS GLOBAIS
// ============================================================

Adafruit_MPU6050 mpu;
Servo servoX;
Servo servoY;

OffsetsSensor offsets = {0, 0, 0, 0, 0, 0};

Aceleracao3D accelBruto    = {0, 0, 0};
Aceleracao3D accelCalibrado = {0, 0, 0};
Aceleracao3D accelFiltrado  = {0, 0, 0};
Giroscopio3D gyroCalibrado  = {0, 0, 0};

// Angulos estimados (graus) e taxas (graus/s)
float pitch = 0.0;
float roll  = 0.0;
float pitchRate = 0.0;
float rollRate  = 0.0;

// Posicoes atuais dos servos (para movimento suave), em graus
float servoXPos = SERVO_CENTRO;
float servoYPos = SERVO_CENTRO;

// Correcao acumulada (so usada no modo SENSOR_NA_PLATAFORMA), em graus
float corrIntX = 0.0;
float corrIntY = 0.0;

bool sensorConectado = false;
bool filtroInicializado = false;
bool angulosInicializados = false;

uint32_t ultimoTempoLeituraUs = 0;   // inicio do ciclo anterior (agendamento)
uint32_t ultimoTempoAngulosUs = 0;   // ultima amostra valida (para o dt)
uint32_t ultimoTempoImpressaoMs = 0;

// Diagnostico de tempo de ciclo (aparece na linha do Serial)
uint32_t diagCiclos = 0;
uint32_t diagDtMaxUs = 0;

// ============================================================
// DECLARACOES
// ============================================================

void setupSensor();
void calibrateSensor();
bool readMPU6050(Aceleracao3D &accel, Giroscopio3D &gyro);
void applyCalibration(const Aceleracao3D &in, const Giroscopio3D &gin,
                      Aceleracao3D &out, Giroscopio3D &gout);
void filterAccel(const Aceleracao3D &in, Aceleracao3D &out);
void updateAngles(float dt);
void updateServos(float dt);
void writeServoAngle(Servo &servo, float graus);
float softDeadZone(float e, float zona);
float stepServo(float atual, float alvo, float passoMax);
void printSerialData();
void printSystemHeader();
float clampFloat(float v, float lo, float hi);
int clampInt(int v, int lo, int hi);

// ============================================================
// SETUP
// ============================================================

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
  delay(500);

  printSystemHeader();
  setupSensor();

  if (!sensorConectado) {
    Serial.println("[ERRO] MPU6050 nao encontrado. Servos mantidos em 90 graus.");
    // Mesmo sem sensor, inicializa servos em posicao segura
    servoX.setPeriodHertz(SERVO_PWM_HZ);
    servoY.setPeriodHertz(SERVO_PWM_HZ);
    servoX.attach(PINO_SERVO_X, SERVO_US_MIN, SERVO_US_MAX);
    servoY.attach(PINO_SERVO_Y, SERVO_US_MIN, SERVO_US_MAX);
    writeServoAngle(servoX, SERVO_CENTRO);
    writeServoAngle(servoY, SERVO_CENTRO);
    while (true) { delay(1000); }
  }

  calibrateSensor();

  // Inicializa servos
  servoX.setPeriodHertz(SERVO_PWM_HZ);
  servoY.setPeriodHertz(SERVO_PWM_HZ);
  servoX.attach(PINO_SERVO_X, SERVO_US_MIN, SERVO_US_MAX);
  servoY.attach(PINO_SERVO_Y, SERVO_US_MIN, SERVO_US_MAX);
  writeServoAngle(servoX, SERVO_CENTRO);
  writeServoAngle(servoY, SERVO_CENTRO);

  Serial.println("[SERVO] X em GPIO " + String(PINO_SERVO_X) +
                 ", Y em GPIO " + String(PINO_SERVO_Y));
  Serial.println("[SERVO] Posicao inicial: 90 graus");
  Serial.println("[SERVO] Controle automatico: " +
                 String(SERVO_CONTROL_ENABLED ? "ATIVADO" : "DESATIVADO"));
  Serial.println("[SERVO] Sensor na " +
                 String(SENSOR_NA_PLATAFORMA ? "PLATAFORMA (integrador)" : "BASE (malha aberta)"));
  Serial.println();

  ultimoTempoLeituraUs = micros();
  ultimoTempoAngulosUs = ultimoTempoLeituraUs;
  ultimoTempoImpressaoMs = millis();
}

// ============================================================
// LOOP PRINCIPAL
// ============================================================

void loop() {
  uint32_t agoraUs = micros();

  // ---- Ciclo de controle: sensor -> angulos -> servos (mesma passada) ----
  if (agoraUs - ultimoTempoLeituraUs >= INTERVALO_LEITURA_US) {
    ultimoTempoLeituraUs = agoraUs;

    Aceleracao3D accelRaw;
    Giroscopio3D gyroRaw;

    if (readMPU6050(accelRaw, gyroRaw)) {
      // Instante da amostra (logo apos a leitura I2C); dt REAL desde a ultima valida
      uint32_t tAmostraUs = micros();
      uint32_t dtUs = tAmostraUs - ultimoTempoAngulosUs;
      ultimoTempoAngulosUs = tAmostraUs;

      float dt = dtUs / 1000000.0f;
      if (dt > DT_MAX_S) dt = INTERVALO_LEITURA_US / 1000000.0f;  // apos falha longa

      applyCalibration(accelRaw, gyroRaw, accelCalibrado, gyroCalibrado);
      filterAccel(accelCalibrado, accelFiltrado);
      updateAngles(dt);
      updateServos(dt);   // usa o angulo recem-calculado: sem espera extra

      diagCiclos++;
      if (dtUs > diagDtMaxUs) diagDtMaxUs = dtUs;
    }
  }

  // ---- Impressao Serial (nao bloqueante) ----
  uint32_t agoraMs = millis();
  if (agoraMs - ultimoTempoImpressaoMs >= INTERVALO_IMPRESSAO_MS) {
    ultimoTempoImpressaoMs = agoraMs;
    printSerialData();
  }
}

// ============================================================
// INICIALIZACAO DO MPU6050
// ============================================================

void setupSensor() {
  Serial.println("[STATUS] Inicializando I2C...");
  Serial.print("SDA = GPIO "); Serial.print(PINO_I2C_SDA);
  Serial.print(" | SCL = GPIO "); Serial.println(PINO_I2C_SCL);

  Wire.begin(PINO_I2C_SDA, PINO_I2C_SCL);
  Wire.setClock(FREQUENCIA_I2C_HZ);

  sensorConectado = mpu.begin(MPU6050_ENDERECO_I2C);

  Serial.print("MPU6050: ");
  Serial.println(sensorConectado ? "CONECTADO" : "NAO ENCONTRADO");

  if (!sensorConectado) return;

  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU_BANDA_FILTRO);

  Serial.println("Faixa accel: +/- 4g");
  Serial.println("Faixa gyro:  +/- 500 deg/s");
  Serial.println("Filtro interno: 44 Hz");
  Serial.println();
}

// ============================================================
// CALIBRACAO
// ============================================================

void calibrateSensor() {
  Serial.println("==================================================");
  Serial.println("              CALIBRACAO DO MPU6050");
  Serial.println("==================================================");
  Serial.println("Mantenha o gimbal PARADO e na posicao horizontal.");
  Serial.println("Calibracao inicia em 3 segundos...");
  delay(3000);

  double somaAX = 0, somaAY = 0, somaAZ = 0;
  double somaGX = 0, somaGY = 0, somaGZ = 0;
  uint16_t validas = 0;

  for (uint16_t i = 0; i < AMOSTRAS_CALIBRACAO; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    somaAX += a.acceleration.x;
    somaAY += a.acceleration.y;
    somaAZ += a.acceleration.z;
    somaGX += g.gyro.x;
    somaGY += g.gyro.y;
    somaGZ += g.gyro.z;
    validas++;

    delay(INTERVALO_CALIBRACAO_MS);
  }

  if (validas == 0) {
    Serial.println("[ERRO] Nenhuma amostra valida na calibracao.");
    while (true) delay(1000);
  }

  // Offsets do acelerometro: subtrair a media.
  // Em repouso, X e Y devem ser ~0 e Z deve ser ~+9.8 m/s^2.
  offsets.accelX = somaAX / validas;
  offsets.accelY = somaAY / validas;
  offsets.accelZ = (somaAZ / validas) - GRAVIDADE_MS2;

  // Offsets do giroscopio: em repouso, a media deve ser ~0.
  offsets.gyroX = somaGX / validas;
  offsets.gyroY = somaGY / validas;
  offsets.gyroZ = somaGZ / validas;

  Serial.println();
  Serial.println("Calibracao concluida.");
  Serial.print("Offset Accel X: "); Serial.print(offsets.accelX, 4); Serial.println(" m/s^2");
  Serial.print("Offset Accel Y: "); Serial.print(offsets.accelY, 4); Serial.println(" m/s^2");
  Serial.print("Offset Accel Z: "); Serial.print(offsets.accelZ, 4); Serial.println(" m/s^2");
  Serial.print("Offset Gyro  X: "); Serial.print(offsets.gyroX, 4); Serial.println(" rad/s");
  Serial.print("Offset Gyro  Y: "); Serial.print(offsets.gyroY, 4); Serial.println(" rad/s");
  Serial.print("Offset Gyro  Z: "); Serial.print(offsets.gyroZ, 4); Serial.println(" rad/s");
  Serial.println();
}

// ============================================================
// LEITURA DO MPU6050
// ============================================================

bool readMPU6050(Aceleracao3D &accel, Giroscopio3D &gyro) {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // A biblioteca Adafruit ja retorna accel em m/s^2 e gyro em rad/s.
  accel.x = a.acceleration.x;
  accel.y = a.acceleration.y;
  accel.z = a.acceleration.z;

  gyro.x = g.gyro.x;
  gyro.y = g.gyro.y;
  gyro.z = g.gyro.z;

  // Sanidade
  if (isnan(accel.x) || isnan(accel.y) || isnan(accel.z)) return false;
  if (isnan(gyro.x)  || isnan(gyro.y)  || isnan(gyro.z))  return false;

  return true;
}

void applyCalibration(const Aceleracao3D &in, const Giroscopio3D &gin,
                      Aceleracao3D &out, Giroscopio3D &gout) {
  out.x = in.x - offsets.accelX;
  out.y = in.y - offsets.accelY;
  out.z = in.z - offsets.accelZ;

  gout.x = gin.x - offsets.gyroX;
  gout.y = gin.y - offsets.gyroY;
  gout.z = gin.z - offsets.gyroZ;
}

// ============================================================
// FILTRAGEM DO ACELEROMETRO
// ============================================================

void filterAccel(const Aceleracao3D &in, Aceleracao3D &out) {
  if (!filtroInicializado) {
    out = in;
    filtroInicializado = true;
    return;
  }
  out.x = FILTRO_ALPHA * in.x + (1.0 - FILTRO_ALPHA) * out.x;
  out.y = FILTRO_ALPHA * in.y + (1.0 - FILTRO_ALPHA) * out.y;
  out.z = FILTRO_ALPHA * in.z + (1.0 - FILTRO_ALPHA) * out.z;
}

// ============================================================
// ESTIMATIVA DE ANGULOS (FILTRO COMPLEMENTAR)
// ============================================================

void updateAngles(float dt) {
  // ---- Angulos do acelerometro (referencia lenta) ----
  // Pitch: inclinacao em torno do eixo Y (frente/tras).
  //   Quando inclina para frente, a gravidade vai para -X.
  //   atan2(-ax, sqrt(ay^2 + az^2)) da o angulo correto.
  float accelPitch = atan2(-accelFiltrado.x,
                            sqrt(accelFiltrado.y * accelFiltrado.y +
                                 accelFiltrado.z * accelFiltrado.z)) * 180.0 / PI;

  // Roll: inclinacao em torno do eixo X (lado a lado).
  //   atan2(ay, az) da o angulo da gravidade projetada em Y/Z.
  float accelRoll = atan2(accelFiltrado.y, accelFiltrado.z) * 180.0 / PI;

  // ---- Taxas do giroscopio ----
  // gyro em rad/s -> converte para graus/s (guardadas para a predicao)
  pitchRate = gyroCalibrado.y * 180.0 / PI;
  rollRate  = gyroCalibrado.x * 180.0 / PI;

  // Primeira amostra: parte do angulo do acelerometro (sem transiente)
  if (!angulosInicializados) {
    pitch = accelPitch;
    roll  = accelRoll;
    angulosInicializados = true;
    return;
  }

  // alpha vem da constante de tempo e do dt REAL
  float alpha = COMPLEMENTARY_TAU_S / (COMPLEMENTARY_TAU_S + dt);

  // Rejeicao de aceleracao linear: sob aceleracao o acelerometro nao
  // representa a gravidade; nesse caso so o giroscopio atualiza o angulo.
  float magnitude = sqrt(accelFiltrado.x * accelFiltrado.x +
                         accelFiltrado.y * accelFiltrado.y +
                         accelFiltrado.z * accelFiltrado.z);
  if (fabs(magnitude - GRAVIDADE_MS2) > ACCEL_TOLERANCIA_G * GRAVIDADE_MS2) {
    alpha = 1.0;
  }

  // Filtro complementar: combina previsao do giroscopio com correcao do accel
  pitch = alpha * (pitch + pitchRate * dt) + (1.0 - alpha) * accelPitch;
  roll  = alpha * (roll  + rollRate  * dt) + (1.0 - alpha) * accelRoll;
}

// ============================================================
// CONTROLE DOS SERVOS
// ============================================================

// Zona morta suave: dentro da zona = 0; fora, subtrai a zona (continua em 0)
float softDeadZone(float e, float zona) {
  if (e >  zona) return e - zona;
  if (e < -zona) return e + zona;
  return 0.0;
}

// Aproxima "atual" de "alvo" andando no maximo "passoMax" graus
float stepServo(float atual, float alvo, float passoMax) {
  if (atual < alvo) return min(atual + passoMax, alvo);
  return max(atual - passoMax, alvo);
}

// Escreve o angulo em microssegundos (resolucao ~0,1 grau)
void writeServoAngle(Servo &servo, float graus) {
  graus = clampFloat(graus, 0.0, 180.0);
  int us = SERVO_US_MIN + (int)round(graus * (SERVO_US_MAX - SERVO_US_MIN) / 180.0);
  servo.writeMicroseconds(us);
}

void updateServos(float dt) {
  if (!SERVO_CONTROL_ENABLED) {
    // Modo teste: servos parados em 90
    writeServoAngle(servoX, SERVO_CENTRO);
    writeServoAngle(servoY, SERVO_CENTRO);
    servoXPos = SERVO_CENTRO;
    servoYPos = SERVO_CENTRO;
    return;
  }

  // ---- Calculo do erro (com predicao pelo giroscopio) ----
  // Angulo desejado = 0 (gimbal nivelado). A predicao antecipa o angulo
  // daqui a TEMPO_PREDICAO_S, compensando o atraso de PWM + servo.
  float erroRoll  = roll  + rollRate  * TEMPO_PREDICAO_S;   // Roll  -> Servo X
  float erroPitch = pitch + pitchRate * TEMPO_PREDICAO_S;   // Pitch -> Servo Y

  // ---- Zona morta (suave, sem degrau) ----
  erroRoll  = softDeadZone(erroRoll,  DEAD_ZONE);
  erroPitch = softDeadZone(erroPitch, DEAD_ZONE);

  float corrX, corrY;
  if (SENSOR_NA_PLATAFORMA) {
    // ---- Malha fechada: integrador (zera o erro medido na plataforma) ----
    corrIntX += erroRoll  * GAIN_INTEGRAL * dt;
    corrIntY += erroPitch * GAIN_INTEGRAL * dt;
    corrIntX = clampFloat(corrIntX, -MAX_CORRECTION, MAX_CORRECTION);  // anti-windup
    corrIntY = clampFloat(corrIntY, -MAX_CORRECTION, MAX_CORRECTION);
    corrX = corrIntX;
    corrY = corrIntY;
  } else {
    // ---- Malha aberta: correcao proporcional ----
    corrX = erroRoll  * GAIN_X;
    corrY = erroPitch * GAIN_Y;
  }

  // ---- Inversao de eixo ----
  if (SERVO_X_INVERT) corrX = -corrX;
  if (SERVO_Y_INVERT) corrY = -corrY;

  // ---- Limite de correcao ----
  corrX = clampFloat(corrX, -MAX_CORRECTION, MAX_CORRECTION);
  corrY = clampFloat(corrY, -MAX_CORRECTION, MAX_CORRECTION);

  // ---- Posicao alvo ----
  float alvoX = SERVO_CENTRO + corrX;
  float alvoY = SERVO_CENTRO + corrY;

  // ---- Movimento suave (slew rate em graus/s, com dt real) ----
  float passoMax = SERVO_SLEW_DPS * dt;
  servoXPos = stepServo(servoXPos, alvoX, passoMax);
  servoYPos = stepServo(servoYPos, alvoY, passoMax);

  // ---- Limites de seguranca ----
  float posX = clampFloat(servoXPos, SERVO_MIN, SERVO_MAX);
  float posY = clampFloat(servoYPos, SERVO_MIN, SERVO_MAX);

  writeServoAngle(servoX, posX);
  writeServoAngle(servoY, posY);
}

// ============================================================
// SERIAL
// ============================================================

// Monta a linha em um buffer e so envia se couber no buffer de TX:
// assim o Serial nunca bloqueia o ciclo de controle.
void printSerialData() {
  char linha[240];
  int n = snprintf(linha, sizeof(linha),
                   "Pitch: %.2f graus | Roll: %.2f graus | ServoX: %.1f | ServoY: %.1f"
                   " | ciclos: %lu | dtMax: %lu us\n",
                   pitch, roll, servoXPos, servoYPos,
                   (unsigned long)(diagCiclos * 1000UL / INTERVALO_IMPRESSAO_MS),
                   (unsigned long)diagDtMaxUs);
  diagCiclos = 0;
  diagDtMaxUs = 0;

  if (DEBUG_MODE) {
    n += snprintf(linha + n, sizeof(linha) - n,
                  "Accel X/Y/Z: %.3f / %.3f / %.3f m/s^2 | Gyro X/Y/Z: %.3f / %.3f / %.3f rad/s\n",
                  accelFiltrado.x, accelFiltrado.y, accelFiltrado.z,
                  gyroCalibrado.x, gyroCalibrado.y, gyroCalibrado.z);
  }

  if (n > 0 && n < (int)sizeof(linha) && Serial.availableForWrite() >= n) {
    Serial.write((const uint8_t *)linha, n);
  }
}

void printSystemHeader() {
  Serial.println();
  Serial.println("======================================");
  Serial.println("     PROJETO INTERDISCIPLINAR III");
  Serial.println("      ESTABILIZADOR - GIMBAL v0.3");
  Serial.println("======================================");
  Serial.println("Equipe:");
  Serial.println("- Isadora Ferreira Ferreira");
  Serial.println("- Leticia Pietra Bertola");
  Serial.println("- Lucas de Souza Zutin");
  Serial.println("- Maria Eduarda Pereira de Jesus");
  Serial.println("- Maria Eduarda Ravanhani");
  Serial.println("- Mariana Heloisa Araujo Toto");
  Serial.println("======================================");
  Serial.println();
}

// ============================================================
// AUXILIARES
// ============================================================

float clampFloat(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

int clampInt(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}
