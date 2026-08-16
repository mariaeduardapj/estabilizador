/*
  ============================================================
  ESTABILIZADOR - VERSAO 0.1
  ============================================================

  Projeto Interdisciplinar III: Suporte estabilizador para pessoas com Parkinson e
  outras dificuldades motoras.

  Versao 0.1:
  - ESP32 + ADXL345.
  - Aquisicao de dados do acelerometro em 3 eixos.
  - Calibracao inicial por media.
  - Filtragem simples para reduzir ruido.
  - Calculo de magnitude e RMS.
  - Analise experimental de intensidade de movimento e possivel tremor.
  - Saida organizada no Serial Monitor.
  - Sem controle de servo motor nesta etapa.

  IMPORTANTE:
  Este firmware NAO diagnostica Parkinson, tremor essencial ou qualquer
  condicao medica. Ele apenas descreve sinais de aceleracao medidos pelo
  ADXL345 usando termos como "nivel de movimento", "movimento repetitivo"
  e "possivel tremor".

  LIMITACAO DO SENSOR:
  O ADXL345 e um acelerometro de 3 eixos. Ele NAO possui giroscopio.
  Portanto, nesta versao nao tentamos obter diretamente velocidade angular,
  orientacao angular precisa, yaw, pitch ou roll como se houvesse uma IMU
  de 6 eixos. Podemos analisar aceleracao, variacao da aceleracao,
  intensidade do movimento e padroes temporais.

  Bibliotecas utilizadas:
  - Wire: biblioteca padrao do Arduino/ESP32 para comunicacao I2C.
  - Adafruit_Sensor: camada comum usada pelas bibliotecas da Adafruit.
  - Adafruit_ADXL345_U: biblioteca confiavel e simples para ler o ADXL345.
*/

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>
#include <math.h>

// ============================================================
// CONFIGURACOES DO SISTEMA
// ============================================================

// True para imprimir informacoes extras de depuracao.
// False para deixar o Serial Monitor mais limpo durante os testes.
const bool DEBUG_MODE = false;

// Endereco I2C do ADXL345
const uint8_t ADXL345_ENDERECO_I2C = 0x53;

// Pinos I2C conectados ESP32 DevKit.
const uint8_t PINO_I2C_SDA = 14;
const uint8_t PINO_I2C_SCL = 27;

// Velocidade da comunicacao I2C.
const uint32_t FREQUENCIA_I2C_HZ = 400000;

// Velocidade da porta serial. Use o mesmo valor no Serial Monitor.
const uint32_t SERIAL_BAUD_RATE = 115200;

// Intervalo entre leituras do acelerometro.
const uint16_t INTERVALO_LEITURA_MS = 10;

// Intervalo de impressao no Serial Monitor.
const uint16_t INTERVALO_IMPRESSAO_MS = 1000;

// Quantidade de leituras usadas na calibracao inicial.
const uint16_t AMOSTRAS_CALIBRACAO = 800;

// Pausa entre amostras de calibracao.
const uint16_t INTERVALO_CALIBRACAO_MS = 3;

// Faixa de medicao do ADXL345.
const range_t FAIXA_ADXL345 = ADXL345_RANGE_4_G;
const char *FAIXA_ADXL345_TEXTO = "+/- 4g";

// Taxa interna de dados do ADXL345.
const dataRate_t TAXA_DADOS_ADXL345 = ADXL345_DATARATE_100_HZ;
const char *TAXA_DADOS_ADXL345_TEXTO = "100 Hz";

// Constante da gravidade em m/s^2.
const float GRAVIDADE_MS2 = 9.80665;

// Filtro passa-baixa exponencial.
const float FILTRO_ALPHA = 0.22;

// Media lenta usada como referencia para separar movimento rapido.
const float BASELINE_ALPHA = 0.03;

// Tamanho da janela usada para RMS.
const uint16_t TAMANHO_JANELA_RMS = 100;

// Limiares de aceleracao dinamica para classificar a intensidade do movimento.
const float LIMIAR_MOVIMENTO_LEVE_MS2 = 0.35;
const float LIMIAR_MOVIMENTO_MODERADO_MS2 = 1.20;
const float LIMIAR_MOVIMENTO_INTENSO_MS2 = 2.80;

// Limiar para considerar uma oscilacao rapida relevante na analise de tremor.
const float LIMIAR_POSSIVEL_TREMOR_MS2 = 0.45;

// Janela temporal para contar inversoes de sinal do movimento rapido.
const uint32_t JANELA_TREMOR_MS = 2000;

// Numero minimo de inversoes na janela para sinalizar movimento repetitivo.
const uint8_t MIN_INVERSOES_TREMOR = 8;

// Limites de sanidade para descartar leituras absurdas.
const float ACEL_MAXIMA_VALIDA_MS2 = 160.0;

// ============================================================
// ESTRUTURAS DE DADOS
// ============================================================

struct Aceleracao3D {
  // O ADXL345 mede aceleracao nos eixos X, Y e Z.
  // Aceleracao nao e velocidade: aceleracao descreve mudanca de velocidade.
  // Mesmo parado, o sensor mede a gravidade projetada em seus eixos.
  float x;
  float y;
  float z;
};

struct OffsetsAcelerometro {
  // Offset e o erro medio observado quando o sensor esta parado.
  // Subtrair offsets ajuda a aproximar as leituras reais do comportamento
  // fisico esperado, principalmente depois de montagem mecanica.
  float x;
  float y;
  float z;
};

struct AnaliseMovimento {
  const char *estado;
  bool movimentoSignificativo;
  bool possivelTremor;
  float magnitudeMs2;
  float magnitudeG;
  float aceleracaoDinamicaMs2;
  float rmsMs2;
  float nivelAtividade;
  float frequenciaEstimadaHz;
  uint8_t inversoesNaJanela;
};

// ============================================================
// VARIAVEIS GLOBAIS
// ============================================================

Adafruit_ADXL345_Unified adxl = Adafruit_ADXL345_Unified(34501);

OffsetsAcelerometro offsets = {0.0, 0.0, 0.0};
Aceleracao3D leituraBruta = {0.0, 0.0, 0.0};
Aceleracao3D leituraCalibrada = {0.0, 0.0, 0.0};
Aceleracao3D leituraFiltrada = {0.0, 0.0, 0.0};
Aceleracao3D baselineLenta = {0.0, 0.0, GRAVIDADE_MS2};
Aceleracao3D componenteRapida = {0.0, 0.0, 0.0};

AnaliseMovimento analise = {"PARADO", false, false, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0};

float janelaRMS[TAMANHO_JANELA_RMS];
uint16_t indiceJanelaRMS = 0;
uint16_t amostrasJanelaRMS = 0;
double somaQuadradosRMS = 0.0;

bool sensorConectado = false;
bool filtroInicializado = false;
bool baselineInicializada = false;

uint32_t ultimoTempoLeituraMs = 0;
uint32_t ultimoTempoImpressaoMs = 0;
uint32_t inicioJanelaTremorMs = 0;
uint32_t fimUltimaJanelaTremorMs = 0;
int8_t ultimoSinalTremor = 0;

// ============================================================
// DECLARACOES DAS FUNCOES
// ============================================================

void setupSensor();
void calibrateSensor();
bool readAccelerometer(Aceleracao3D &leitura);
void applyCalibration(const Aceleracao3D &entrada, Aceleracao3D &saida);
void filterData(const Aceleracao3D &entrada, Aceleracao3D &saida);
float calculateAccelerationMagnitude(const Aceleracao3D &leitura);
float calculateRMS(float amostra);
void analyzeMotion();
void analyzeTremor();
void printSerialData();
void printSystemHeader();
bool leituraPareceValida(const Aceleracao3D &leitura);
float converterMs2ParaG(float valorMs2);
const char *simNao(bool valor);

// ============================================================
// SETUP
// ============================================================

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
  delay(1200);

  printSystemHeader();
  setupSensor();

  if (!sensorConectado) {
    Serial.println("[ERRO]");
    Serial.println("ADXL345 nao encontrado. Verifique VCC, GND, SDA, SCL e endereco I2C.");
    Serial.println("O firmware ficara parado para evitar leituras simuladas ou falsas.");
    while (true) {
      delay(1000);
    }
  }

  calibrateSensor();

  ultimoTempoLeituraMs = millis();
  ultimoTempoImpressaoMs = millis();
  inicioJanelaTremorMs = millis();
  fimUltimaJanelaTremorMs = inicioJanelaTremorMs;
}

// ============================================================
// LOOP PRINCIPAL
// ============================================================

void loop() {
  uint32_t agoraMs = millis();

  if (agoraMs - ultimoTempoLeituraMs >= INTERVALO_LEITURA_MS) {
    ultimoTempoLeituraMs = agoraMs;

    if (readAccelerometer(leituraBruta)) {
      applyCalibration(leituraBruta, leituraCalibrada);
      filterData(leituraCalibrada, leituraFiltrada);
      analyzeMotion();
      analyzeTremor();
    } else {
      Serial.println("[AVISO] Leitura invalida do ADXL345. Verifique conexoes e alimentacao.");
    }
  }

  if (agoraMs - ultimoTempoImpressaoMs >= INTERVALO_IMPRESSAO_MS) {
    ultimoTempoImpressaoMs = agoraMs;
    printSerialData();
  }
}

// ============================================================
// INICIALIZACAO DO ADXL345
// ============================================================

void setupSensor() {
  Serial.println("[STATUS]");
  Serial.println("ESP32: OK");
  Serial.print("Inicializando I2C nos pinos SDA=");
  Serial.print(PINO_I2C_SDA);
  Serial.print(" e SCL=");
  Serial.println(PINO_I2C_SCL);

  Wire.begin(PINO_I2C_SDA, PINO_I2C_SCL);
  Wire.setClock(FREQUENCIA_I2C_HZ);

  sensorConectado = adxl.begin(ADXL345_ENDERECO_I2C);

  Serial.print("ADXL345: ");
  Serial.println(sensorConectado ? "CONECTADO" : "NAO ENCONTRADO");

  if (!sensorConectado) {
    return;
  }

  adxl.setRange(FAIXA_ADXL345);
  adxl.setDataRate(TAXA_DADOS_ADXL345);

  Serial.print("Faixa de medicao: ");
  Serial.println(FAIXA_ADXL345_TEXTO);
  Serial.print("Taxa de dados do sensor: ");
  Serial.println(TAXA_DADOS_ADXL345_TEXTO);
  Serial.println("Sistema: INICIALIZANDO");
  Serial.println();
}

// ============================================================
// CALIBRACAO
// ============================================================

void calibrateSensor() {
  delay(500);
  Serial.println("==================================================");
  Serial.println("              CALIBRACAO DO ADXL345");
  Serial.println("==================================================");
  delay(300);
  Serial.println("Calibração iniciará em 10 segundos.");
  Serial.println("Mantenha o sensor completamente parado.");
  Serial.println("Idealmente, deixe o eixo Z apontando para cima.");
  Serial.println();
  delay(10000);

  double somaX = 0.0;
  double somaY = 0.0;
  double somaZ = 0.0;
  uint16_t amostrasValidas = 0;
  uint8_t proximoProgresso = 10;

  uint8_t ultimoProgresso = 255;

  for (uint16_t i = 0; i < AMOSTRAS_CALIBRACAO; i++) {
    Aceleracao3D amostra;

    if (readAccelerometer(amostra)) {
      somaX += amostra.x;
      somaY += amostra.y;
      somaZ += amostra.z;
      amostrasValidas++;
    }

    uint8_t ultimoProgresso = 255;
  }

  for (uint16_t i = 0; i < AMOSTRAS_CALIBRACAO; i++) {
    Aceleracao3D amostra;

    if (readAccelerometer(amostra)) {
      somaX += amostra.x;
      somaY += amostra.y;
      somaZ += amostra.z;
      amostrasValidas++;
    }

    uint8_t progresso = ((uint32_t)(i + 1) * 100) / AMOSTRAS_CALIBRACAO;

    // Imprime somente a cada 10%
    if (progresso % 10 == 0 && progresso != ultimoProgresso) {
      ultimoProgresso = progresso;

      Serial.print("[");

      uint8_t blocos = progresso / 5;

      for (uint8_t j = 0; j < 20; j++) {
        if (j < blocos) {
          Serial.print("■");
        } else {
          Serial.print("□");
        }
      }

      Serial.print("] ");
      Serial.print(progresso);
      Serial.println("%");
    }

    delay(INTERVALO_CALIBRACAO_MS);
  }

  if (amostrasValidas < AMOSTRAS_CALIBRACAO / 2) {
    Serial.println();
    Serial.println("[ERRO] Poucas amostras validas durante a calibracao.");
    Serial.println("Confira a conexao do ADXL345 e reinicie o ESP32.");
    while (true) {
      delay(1000);
    }
  }

  float mediaX = somaX / amostrasValidas;
  float mediaY = somaY / amostrasValidas;
  float mediaZ = somaZ / amostrasValidas;

  offsets.x = mediaX;
  offsets.y = mediaY;
  offsets.z = mediaZ - GRAVIDADE_MS2;

  Serial.println();
  Serial.println("Calibracao concluida.");
  Serial.println();
  Serial.println("Offsets encontrados:");
  Serial.print("X: ");
  Serial.print(offsets.x, 5);
  Serial.println(" m/s^2");
  Serial.print("Y: ");
  Serial.print(offsets.y, 5);
  Serial.println(" m/s^2");
  Serial.print("Z: ");
  Serial.print(offsets.z, 5);
  Serial.println(" m/s^2");
  Serial.println();
}

// ============================================================
// LEITURA DO ACELEROMETRO
// ============================================================

bool readAccelerometer(Aceleracao3D &leitura) {
  sensors_event_t evento;
  adxl.getEvent(&evento);

  /*
    A biblioteca Adafruit retorna aceleracao em m/s^2.
    A unidade g tambem e comum em acelerometros: 1 g equivale a aceleracao da
    gravidade na Terra, aproximadamente 9,80665 m/s^2. O codigo imprime as
    duas formas quando isso ajuda na interpretacao.
  */
  leitura.x = evento.acceleration.x;
  leitura.y = evento.acceleration.y;
  leitura.z = evento.acceleration.z;

  return leituraPareceValida(leitura);
}

void applyCalibration(const Aceleracao3D &entrada, Aceleracao3D &saida) {
  saida.x = entrada.x - offsets.x;
  saida.y = entrada.y - offsets.y;
  saida.z = entrada.z - offsets.z;
}

// ============================================================
// FILTRAGEM
// ============================================================

void filterData(const Aceleracao3D &entrada, Aceleracao3D &saida) {
  if (!filtroInicializado) {
    saida = entrada;
    filtroInicializado = true;
    return;
  }

  /*
    Filtro passa-baixa exponencial:
      saida = alpha * leitura_nova + (1 - alpha) * saida_anterior

    Por que filtrar?
    Acelerometros tem ruido eletrico, pequenas vibracoes mecanicas e variacoes
    naturais de leitura. O filtro suaviza essas oscilacoes pequenas.

    O que ele remove?
    Principalmente ruido rapido e pequenas variacoes aleatorias.

    O que ele pode prejudicar?
    Se o filtro for forte demais, ele atrasa o sinal e pode reduzir justamente
    as oscilacoes rapidas que queremos estudar como possivel tremor.

    Como alterar a intensidade?
    Aumente FILTRO_ALPHA para resposta mais rapida. Diminua FILTRO_ALPHA para
    sinal mais suave.
  */
  saida.x = FILTRO_ALPHA * entrada.x + (1.0 - FILTRO_ALPHA) * saida.x;
  saida.y = FILTRO_ALPHA * entrada.y + (1.0 - FILTRO_ALPHA) * saida.y;
  saida.z = FILTRO_ALPHA * entrada.z + (1.0 - FILTRO_ALPHA) * saida.z;
}

// ============================================================
// MAGNITUDE DA ACELERACAO
// ============================================================

float calculateAccelerationMagnitude(const Aceleracao3D &leitura) {
  /*
    Magnitude:
      A = sqrt(X^2 + Y^2 + Z^2)

    Ela resume os tres eixos em um unico valor de intensidade. Isso e util
    porque um movimento pode aparecer mais em X, Y ou Z dependendo de como o
    objeto esta segurado. A magnitude ajuda a comparar movimentos sem depender
    apenas de um eixo.

    Influencia da gravidade:
    Mesmo parado, o acelerometro mede aproximadamente 9,8 m/s^2 por causa da
    gravidade. Por isso, para estimar "movimento dinamico", o codigo calcula
    abs(magnitude - gravidade). Essa aproximacao e simples e suficiente para
    esta v0.1, mas nao separa perfeitamente inclinacao lenta de aceleracao real.
  */
  return sqrt(leitura.x * leitura.x + leitura.y * leitura.y + leitura.z * leitura.z);
}

// ============================================================
// RMS DA ACELERACAO
// ============================================================

float calculateRMS(float amostra) {
  /*
    RMS significa Root Mean Square, ou raiz da media dos quadrados.

    Como funciona:
    1. Guardamos uma janela com as ultimas N amostras.
    2. Elevamos cada amostra ao quadrado, para valores positivos e negativos
       contribuirem como intensidade.
    3. Calculamos a media desses quadrados.
    4. Tiramos a raiz quadrada.

    Por que e util?
    O RMS indica energia/intensidade do movimento ao longo de uma janela, nao
    apenas o valor instantaneo. Em sinais oscilatorios, como um movimento
    repetitivo, ele ajuda a quantificar se a atividade esta fraca ou forte.

    Como interpretar:
    - RMS menor: sensor mais parado ou movimento suave.
    - RMS maior: mais variacao e maior intensidade de movimento.

    Importante:
    RMS aqui e uma metrica fisica experimental. Nao e diagnostico medico.
  */
  float quadradoNovo = amostra * amostra;

  if (amostrasJanelaRMS < TAMANHO_JANELA_RMS) {
    janelaRMS[indiceJanelaRMS] = amostra;
    somaQuadradosRMS += quadradoNovo;
    amostrasJanelaRMS++;
  } else {
    float amostraAntiga = janelaRMS[indiceJanelaRMS];
    somaQuadradosRMS -= amostraAntiga * amostraAntiga;
    janelaRMS[indiceJanelaRMS] = amostra;
    somaQuadradosRMS += quadradoNovo;
  }

  indiceJanelaRMS++;
  if (indiceJanelaRMS >= TAMANHO_JANELA_RMS) {
    indiceJanelaRMS = 0;
  }

  if (amostrasJanelaRMS == 0) {
    return 0.0;
  }

  return sqrt(somaQuadradosRMS / amostrasJanelaRMS);
}

// ============================================================
// ANALISE DO MOVIMENTO
// ============================================================

void analyzeMotion() {
  analise.magnitudeMs2 = calculateAccelerationMagnitude(leituraFiltrada);
  analise.magnitudeG = converterMs2ParaG(analise.magnitudeMs2);
  analise.aceleracaoDinamicaMs2 = fabs(analise.magnitudeMs2 - GRAVIDADE_MS2);
  analise.rmsMs2 = calculateRMS(analise.aceleracaoDinamicaMs2);

  if (analise.aceleracaoDinamicaMs2 < LIMIAR_MOVIMENTO_LEVE_MS2) {
    analise.estado = "PARADO";
  } else if (analise.aceleracaoDinamicaMs2 < LIMIAR_MOVIMENTO_MODERADO_MS2) {
    analise.estado = "MOVIMENTO LEVE";
  } else if (analise.aceleracaoDinamicaMs2 < LIMIAR_MOVIMENTO_INTENSO_MS2) {
    analise.estado = "MOVIMENTO MODERADO";
  } else {
    analise.estado = "MOVIMENTO INTENSO";
  }

  analise.movimentoSignificativo = analise.aceleracaoDinamicaMs2 >= LIMIAR_MOVIMENTO_LEVE_MS2;
  analise.nivelAtividade = analise.aceleracaoDinamicaMs2 / LIMIAR_MOVIMENTO_LEVE_MS2;
}

// ============================================================
// ANALISE EXPERIMENTAL DE POSSIVEL TREMOR
// ============================================================

void analyzeTremor() {
  /*
    Sem giroscopio e sem FFT, usamos uma ideia simples:
    - criamos uma baseline lenta, que acompanha gravidade e inclinacoes lentas;
    - subtraimos essa baseline da leitura filtrada;
    - observamos a componente rapida restante;
    - contamos inversoes de sinal no eixo dominante.

    Movimentos repetitivos tendem a cruzar de positivo para negativo e de
    negativo para positivo varias vezes. Isso pode indicar atividade de alta
    frequencia ou movimento repetitivo, mas NAO significa diagnostico.
  */

  if (!baselineInicializada) {
    baselineLenta = leituraFiltrada;
    baselineInicializada = true;
  }

  baselineLenta.x = BASELINE_ALPHA * leituraFiltrada.x + (1.0 - BASELINE_ALPHA) * baselineLenta.x;
  baselineLenta.y = BASELINE_ALPHA * leituraFiltrada.y + (1.0 - BASELINE_ALPHA) * baselineLenta.y;
  baselineLenta.z = BASELINE_ALPHA * leituraFiltrada.z + (1.0 - BASELINE_ALPHA) * baselineLenta.z;

  componenteRapida.x = leituraFiltrada.x - baselineLenta.x;
  componenteRapida.y = leituraFiltrada.y - baselineLenta.y;
  componenteRapida.z = leituraFiltrada.z - baselineLenta.z;

  float eixoDominante = componenteRapida.x;
  if (fabs(componenteRapida.y) > fabs(eixoDominante)) {
    eixoDominante = componenteRapida.y;
  }
  if (fabs(componenteRapida.z) > fabs(eixoDominante)) {
    eixoDominante = componenteRapida.z;
  }

  int8_t sinalAtual = 0;
  if (eixoDominante > LIMIAR_POSSIVEL_TREMOR_MS2) {
    sinalAtual = 1;
  } else if (eixoDominante < -LIMIAR_POSSIVEL_TREMOR_MS2) {
    sinalAtual = -1;
  }

  if (sinalAtual != 0 && ultimoSinalTremor != 0 && sinalAtual != ultimoSinalTremor) {
    analise.inversoesNaJanela++;
  }

  if (sinalAtual != 0) {
    ultimoSinalTremor = sinalAtual;
  }

  uint32_t agoraMs = millis();
  uint32_t duracaoJanelaMs = agoraMs - inicioJanelaTremorMs;

  if (duracaoJanelaMs >= JANELA_TREMOR_MS) {
    float duracaoSegundos = duracaoJanelaMs / 1000.0;

    if (duracaoSegundos > 0.0) {
      analise.frequenciaEstimadaHz = analise.inversoesNaJanela / (2.0 * duracaoSegundos);
    } else {
      analise.frequenciaEstimadaHz = 0.0;
    }

    analise.possivelTremor =
      analise.inversoesNaJanela >= MIN_INVERSOES_TREMOR &&
      analise.rmsMs2 >= LIMIAR_POSSIVEL_TREMOR_MS2;

    fimUltimaJanelaTremorMs = agoraMs;
    inicioJanelaTremorMs = agoraMs;
    analise.inversoesNaJanela = 0;
    ultimoSinalTremor = 0;
  }
}

// ============================================================
// SAIDA SERIAL
// ============================================================

void printSerialData() {
  Serial.print("X: ");
  Serial.print(leituraFiltrada.x, 3);

  Serial.print(" | Y: ");
  Serial.print(leituraFiltrada.y, 3);

  Serial.print(" | Z: ");
  Serial.print(leituraFiltrada.z, 3);

  Serial.print(" | Mag: ");
  Serial.print(analise.magnitudeMs2, 3);

  Serial.print(" | Din: ");
  Serial.print(analise.aceleracaoDinamicaMs2, 3);

  Serial.print(" | RMS: ");
  Serial.print(analise.rmsMs2, 3);

  Serial.print(" | Estado: ");
  Serial.print(analise.estado);

  Serial.print(" | Tremor: ");
  Serial.print(simNao(analise.possivelTremor));

  Serial.print(" | Freq: ");
  Serial.print(analise.frequenciaEstimadaHz, 2);

  Serial.println(" Hz");


  if (DEBUG_MODE) {
    Serial.println("----------------------------------------");
    Serial.println("DEBUG");
    Serial.println("----------------------------------------");
    Serial.print("Leitura bruta X/Y/Z: ");
    Serial.print(leituraBruta.x, 3);
    Serial.print(" / ");
    Serial.print(leituraBruta.y, 3);
    Serial.print(" / ");
    Serial.print(leituraBruta.z, 3);
    Serial.println(" m/s^2");
    Serial.print("Componente rapida X/Y/Z: ");
    Serial.print(componenteRapida.x, 3);
    Serial.print(" / ");
    Serial.print(componenteRapida.y, 3);
    Serial.print(" / ");
    Serial.print(componenteRapida.z, 3);
    Serial.println(" m/s^2");
    Serial.print("Inversoes na janela atual: ");
    Serial.println(analise.inversoesNaJanela);
    Serial.print("Ultima janela encerrada em: ");
    Serial.print(fimUltimaJanelaTremorMs);
    Serial.println(" ms");
    Serial.println();
  }
}

void printSystemHeader() {
Serial.println();
Serial.println("======================================");
Serial.println("     PROJETO INTERDISCIPLINAR III");
Serial.println("      ESTABILIZADOR INTELIGENTE");
Serial.println("             VERSAO 0.1");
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

  delay(8000);
}

// ============================================================
// FUNCOES AUXILIARES
// ============================================================

bool leituraPareceValida(const Aceleracao3D &leitura) {
  if (isnan(leitura.x) || isnan(leitura.y) || isnan(leitura.z)) {
    return false;
  }

  if (fabs(leitura.x) > ACEL_MAXIMA_VALIDA_MS2 ||
      fabs(leitura.y) > ACEL_MAXIMA_VALIDA_MS2 ||
      fabs(leitura.z) > ACEL_MAXIMA_VALIDA_MS2) {
    return false;
  }

  return true;
}

float converterMs2ParaG(float valorMs2) {
  return valorMs2 / GRAVIDADE_MS2;
}

const char *simNao(bool valor) {
  return valor ? "SIM" : "NAO";
}


