#include <Arduino.h>
#include "driver/gpio.h"
#include <Bluepad32.h>

// ================= CONFIGURAÇÕES =================
//Pinos
#define PINO_SDA  21
#define PINO_SCL  22
#define STEP_L    4
#define DIR_L     15
#define STEP_R    18
#define DIR_R     19

//Ganhos
float Kp = 700.0f;
float Kd = 110.0f;
float Ks = 0.006f;
float anguloZero = -9.4f;

//Tempos
#define PERIODO_CONTROLE_MS     5
#define PERIODO_TELEMETRIA_MS   20
#define PERIODO_BT_MS           20
#define PAUSA_APOS_COMANDO_MS   3000
#define INTERVALO_MEDICAO_MS    5000
#define TOLERANCIA_DEADLINE_US  500
#define DT_NOMINAL  (PERIODO_CONTROLE_MS / 1000.0f)
#define DT_MAX      0.05f

//Limites
#define VEL_MAX         4000.0f
#define ACEL_MAX        40000.0f
#define INCLINACAO_MAX  8.0f
#define ANGULO_QUEDA    35.0f
#define ANGULO_ARMAR    5.0f

//Filtros
#define FILTRO_GIRO        0.40f
#define FILTRO_VELOCIDADE  0.05f
#define DLPF_MPU           0x03

//Bluetooth
#define VEL_SETAS    1200.0f
#define GIRO_SETAS   600.0f
#define ACEL_GIRO    6000.0f

// ================= VARIÁVEIS COMPARTILHADAS =================

volatile bool pidLiberado = false;
volatile bool pedidoCalibracao = false;
volatile float velPedida = 0.0f;
volatile float giroPedido = 0.0f;

float anguloRobo = 0.0f;
float offsetGiro = 0.0f;

//Dados da telemetria
typedef struct {
  float angulo;
  bool armado;
} DadosTelemetria;

QueueHandle_t filaTelemetria;

// ================= MEDIÇÕES DE TEMPO =================

//Estatística de um tempo (us)
typedef struct {
  uint32_t n, min, max;
  uint64_t soma, soma2;
} Tempo;

typedef struct {
  Tempo periodo;
  Tempo execucao;
  Tempo imu;
  Tempo btPeriodo;
  Tempo btUpdate;
  uint32_t deadlines;
  uint32_t imuFalhas;
} Medicoes;

Medicoes med = {};
Medicoes ultima = {};
portMUX_TYPE trava = portMUX_INITIALIZER_UNLOCKED;

//Guarda uma medição
void medir(Tempo &t, uint32_t us) {
  portENTER_CRITICAL(&trava);
  if (t.n == 0 || us < t.min) {
    t.min = us;
  }
  if (us > t.max) {
    t.max = us;
  }
  t.n++;
  t.soma += us;
  t.soma2 += (uint64_t)us * us;
  portEXIT_CRITICAL(&trava);
}

//Contador
void contar(uint32_t &contador) {
  portENTER_CRITICAL(&trava);
  contador++;
  portEXIT_CRITICAL(&trava);
}

//Média (ms)
float media(const Tempo &t) {
  if (t.n == 0) {
    return 0.0f;
  }
  return t.soma / (double)t.n / 1000.0;
}

//Jitter (us)
float jitter(const Tempo &t) {
  if (t.n < 2) {
    return 0.0f;
  }
  double m = t.soma / (double)t.n;
  double variancia = t.soma2 / (double)t.n - m * m;
  if (variancia < 0) {
    variancia = 0;
  }
  return sqrt(variancia);
}

//Fecha o intervalo de medição
void fechaIntervalo() {
  portENTER_CRITICAL(&trava);
  ultima = med;
  med = {};
  portEXIT_CRITICAL(&trava);
}

// ================= MOTORES =================

#define FREQ_ISR 50000

volatile int32_t velEsq = 0;
volatile int32_t velDir = 0;
uint32_t acumEsq = 0;
uint32_t acumDir = 0;
hw_timer_t *timerMotores = nullptr;

//Pulso de passo via DDS
static inline void IRAM_ATTR passoMotor(int32_t vel, uint32_t &acum, int pinoStep, int pinoDir) {
  if (vel == 0) {
    return;
  }
  if (vel > 0) {
    digitalWrite(pinoDir, HIGH);
  } else {
    digitalWrite(pinoDir, LOW);
  }
  acum += abs(vel);
  if (acum >= FREQ_ISR) {
    acum -= FREQ_ISR;
    digitalWrite(pinoStep, HIGH);
  }
}

//ISR do timer
void IRAM_ATTR isrMotores() {
  digitalWrite(STEP_L, LOW);
  digitalWrite(STEP_R, LOW);
  passoMotor(velEsq, acumEsq, STEP_L, DIR_L);
  passoMotor(velDir, acumDir, STEP_R, DIR_R);
}

//Velocidade dos motores
void setMotores(float esquerda, float direita) {
  velEsq = (int32_t)esquerda;
  velDir = (int32_t)(-direita);
}

//Inicializa motores e timer
void iniciaMotores() {
  pinMode(STEP_L, OUTPUT);
  pinMode(DIR_L, OUTPUT);
  pinMode(STEP_R, OUTPUT);
  pinMode(DIR_R, OUTPUT);

  timerMotores = timerBegin(0, 80, true);
  timerAttachInterrupt(timerMotores, &isrMotores, true);
  timerAlarmWrite(timerMotores, 1000000 / FREQ_ISR, true);
  timerAlarmEnable(timerMotores);
}

// ================= MPU6050 (I2C POR SOFTWARE) =================

#define MPU_ADDR           0x68
#define I2C_MEIO_US        5
#define I2C_ESPERA_MAX_US  100

//Nível da linha I2C
void linha(int pino, int nivel) {
  gpio_set_level((gpio_num_t)pino, nivel);
}

//Sobe o SCL
bool sobeSCL() {
  linha(PINO_SCL, 1);
  uint32_t t0 = micros();
  while (gpio_get_level((gpio_num_t)PINO_SCL) == 0) {
    if (micros() - t0 > I2C_ESPERA_MAX_US) {
      return false;
    }
  }
  return true;
}

//Pulso de clock
bool pulsoI2C(int valor, int &lido) {
  linha(PINO_SDA, valor);
  delayMicroseconds(I2C_MEIO_US);
  if (!sobeSCL()) {
    return false;
  }
  delayMicroseconds(I2C_MEIO_US);
  lido = gpio_get_level((gpio_num_t)PINO_SDA);
  linha(PINO_SCL, 0);
  return true;
}

//Início I2C
bool inicioI2C() {
  linha(PINO_SDA, 1);
  if (!sobeSCL()) {
    return false;
  }
  delayMicroseconds(I2C_MEIO_US);
  linha(PINO_SDA, 0);
  delayMicroseconds(I2C_MEIO_US);
  linha(PINO_SCL, 0);
  return true;
}

//Fim I2C
void fimI2C() {
  linha(PINO_SDA, 0);
  delayMicroseconds(I2C_MEIO_US);
  sobeSCL();
  delayMicroseconds(I2C_MEIO_US);
  linha(PINO_SDA, 1);
  delayMicroseconds(I2C_MEIO_US);
}

//Destrava o barramento
void destravaI2C() {
  int lido;
  for (int i = 0; i < 9; i++) {
    pulsoI2C(1, lido);
  }
  fimI2C();
}

//Envia um byte
bool enviaByte(uint8_t b) {
  int lido;
  for (int i = 7; i >= 0; i--) {
    if (!pulsoI2C((b >> i) & 1, lido)) {
      return false;
    }
  }
  if (!pulsoI2C(1, lido)) {
    return false;
  }
  return lido == 0;
}

//Recebe um byte
bool recebeByte(uint8_t &b, bool continuar) {
  int lido;
  b = 0;
  for (int i = 0; i < 8; i++) {
    if (!pulsoI2C(1, lido)) {
      return false;
    }
    b = (b << 1) | lido;
  }
  int resposta = 1;
  if (continuar) {
    resposta = 0;
  }
  return pulsoI2C(resposta, lido);
}

//Escrita I2C
bool escreveRegistrador(uint8_t reg, uint8_t valor) {
  bool ok = inicioI2C() && enviaByte(MPU_ADDR << 1) && enviaByte(reg) && enviaByte(valor);
  fimI2C();
  if (!ok) {
    destravaI2C();
  }
  return ok;
}

//Leitura I2C
bool leRegistradores(uint8_t reg, uint8_t *buf, int n) {
  bool ok = inicioI2C() && enviaByte(MPU_ADDR << 1) && enviaByte(reg)
            && inicioI2C() && enviaByte((MPU_ADDR << 1) | 1);
  for (int i = 0; ok && i < n; i++) {
    ok = recebeByte(buf[i], i < n - 1);
  }
  fimI2C();
  if (!ok) {
    destravaI2C();
  }
  return ok;
}

//Inicializa IMU
void iniciaIMU() {
  //Pinos em dreno aberto
  gpio_config_t io = {};
  io.pin_bit_mask = (1ULL << PINO_SDA) | (1ULL << PINO_SCL);
  io.mode = GPIO_MODE_INPUT_OUTPUT_OD;
  io.pull_up_en = GPIO_PULLUP_ENABLE;
  gpio_config(&io);
  linha(PINO_SDA, 1);
  linha(PINO_SCL, 1);

  destravaI2C();
  escreveRegistrador(0x6B, 0x01);
  escreveRegistrador(0x1A, DLPF_MPU);
  delay(100);
}

//Leitura dos sensores
bool lerIMU(float &anguloAcel, float &giro) {
  uint8_t b[14];
  uint32_t t0 = micros();
  bool ok = leRegistradores(0x3B, b, 14);
  medir(med.imu, micros() - t0);
  if (!ok) {
    contar(med.imuFalhas);
    return false;
  }
  int16_t ax = (b[0] << 8) | b[1];
  int16_t az = (b[4] << 8) | b[5];
  int16_t gy = (b[10] << 8) | b[11];
  anguloAcel = atan2f(ax, az) * 57.2958f;
  giro = gy / 131.0f;
  return true;
}

//Calibração da IMU
void calibraIMU() {
  Serial.println(">> Calibrando giroscopio... MANTENHA O ROBO PARADO!");
  float anguloAcel = 0.0f;
  float giro = 0.0f;
  float soma = 0.0f;
  for (int i = 0; i < 200; i++) {
    lerIMU(anguloAcel, giro);
    soma += giro;
    delay(5);
  }
  offsetGiro = soma / 200.0f;
  lerIMU(anguloAcel, giro);
  anguloRobo = anguloAcel;
  anguloZero = anguloRobo;
  Serial.printf(">> Calibracao OK! Offset giro: %.2f graus/s | angulo zero: %.2f graus\n",
                offsetGiro, anguloZero);
}

//Filtro complementar
float atualizaAngulo(float dt) {
  static float anguloAcel = 0.0f;
  static float giro = 0.0f;
  lerIMU(anguloAcel, giro);
  float taxa = -(giro - offsetGiro);
  anguloRobo = 0.99f * (anguloRobo + taxa * dt) + 0.01f * anguloAcel;
  return taxa;
}

// ================= COMANDOS DO SERIAL =================

uint32_t pausaAte = 0;

//Leitura de comandos
void leComandos() {
  if (!Serial.available()) {
    return;
  }
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.length() == 0) {
    return;
  }
  pausaAte = millis() + PAUSA_APOS_COMANDO_MS;

  if (cmd == "0") {
    pedidoCalibracao = true;
  } else if (cmd == "go") {
    pidLiberado = true;
    Serial.println(">> PID LIBERADO.");
  } else if (cmd == "stop") {
    pidLiberado = false;
    Serial.println(">> PID PARADO.");
  } else if (cmd.startsWith("kp=")) {
    Kp = cmd.substring(3).toFloat();
  } else if (cmd.startsWith("kd=")) {
    Kd = cmd.substring(3).toFloat();
  } else if (cmd.startsWith("ks=")) {
    Ks = cmd.substring(3).toFloat();
  } else if (cmd.startsWith("zero=")) {
    anguloZero = cmd.substring(5).toFloat();
  }
}

// ================= TASKS =================

//Task de controle
void TaskControl(void *pvParameters) {
  TickType_t proximo = xTaskGetTickCount();
  float taxaFiltrada = 0.0f;
  float vel = 0.0f;
  float velFiltrada = 0.0f;
  float giroAtual = 0.0f;
  bool armado = false;
  uint32_t inicioAnterior = 0;

  for (;;) {
    vTaskDelayUntil(&proximo, pdMS_TO_TICKS(PERIODO_CONTROLE_MS));
    uint32_t inicio = micros();

    //Medição do período (também vira o dt real do ciclo)
    float dt = DT_NOMINAL;
    if (inicioAnterior != 0) {
      uint32_t periodo = inicio - inicioAnterior;
      dt = min(periodo / 1000000.0f, DT_MAX);
      medir(med.periodo, periodo);
      if (periodo > PERIODO_CONTROLE_MS * 1000 + TOLERANCIA_DEADLINE_US) {
        contar(med.deadlines);
      }
    }
    inicioAnterior = inicio;

    //Calibração
    if (pedidoCalibracao) {
      pidLiberado = false;
      setMotores(0, 0);
      calibraIMU();
      pedidoCalibracao = false;
      proximo = xTaskGetTickCount();
      inicioAnterior = 0;
      continue;
    }

    //Leitura angular
    float taxa = atualizaAngulo(dt);
    taxaFiltrada += FILTRO_GIRO * (taxa - taxaFiltrada);
    float angulo = anguloRobo - anguloZero;

    //Armar/desarmar
    if (!pidLiberado || fabsf(angulo) > ANGULO_QUEDA) {
      armado = false;
    } else if (fabsf(angulo) < ANGULO_ARMAR) {
      armado = true;
    }

    if (armado) {
      //Malha de velocidade
      velFiltrada += FILTRO_VELOCIDADE * (vel - velFiltrada);
      float inclinacaoAlvo = constrain(Ks * (velPedida - velFiltrada), -INCLINACAO_MAX, INCLINACAO_MAX);

      //PD
      float acel = constrain(Kp * (angulo - inclinacaoAlvo) + Kd * taxaFiltrada, -ACEL_MAX, ACEL_MAX);
      vel = constrain(vel + acel * dt, -VEL_MAX, VEL_MAX);

      //Giro suave
      float alvoGiro = giroPedido;
      float passoGiro = ACEL_GIRO * dt;
      if (giroAtual < alvoGiro - passoGiro) {
        giroAtual += passoGiro;
      } else if (giroAtual > alvoGiro + passoGiro) {
        giroAtual -= passoGiro;
      } else {
        giroAtual = alvoGiro;
      }
      setMotores(constrain(vel + giroAtual, -VEL_MAX, VEL_MAX), constrain(vel - giroAtual, -VEL_MAX, VEL_MAX));
    } else {
      vel = 0.0f;
      velFiltrada = 0.0f;
      giroAtual = 0.0f;
      setMotores(0, 0);
    }

    DadosTelemetria dados = {angulo, armado};
    xQueueOverwrite(filaTelemetria, &dados);

    medir(med.execucao, micros() - inicio);
  }
}

//Task de telemetria
void TaskTelemetry(void *pvParameters) {
  TickType_t proximo = xTaskGetTickCount();
  uint32_t ultimoResumo = millis();
  DadosTelemetria dados;

  for (;;) {
    vTaskDelayUntil(&proximo, pdMS_TO_TICKS(PERIODO_TELEMETRIA_MS));
    leComandos();

    if (millis() - ultimoResumo >= INTERVALO_MEDICAO_MS) {
      fechaIntervalo();
      ultimoResumo = millis();
    }

    if (millis() < pausaAte) {
      continue;
    }
    if (xQueueReceive(filaTelemetria, &dados, 0) != pdPASS) {
      continue;
    }

    const char *armado = "NAO";
    if (dados.armado) {
      armado = "SIM";
    }
    float periodo = media(ultima.periodo);
    float execucao = media(ultima.execucao);
    float cpu = 0.0f;
    if (periodo > 0.0f) {
      cpu = 100.0f * execucao / periodo;
    }

    //Imprime no Serial
    Serial.printf("ang:%.2f PID:%s | T:%.3f Tmin:%.3f Tmax:%.3f jit:%.1fus dl:%lu"
                  " | ex:%.2f wcet:%.2f cpu:%.0f%%"
                  " | imu:%.2f imuMax:%.2f falha:%lu"
                  " | btT:%.2f btJit:%.1fus bt:%.2f btMax:%.2f\n",
                  dados.angulo, armado,
                  periodo, ultima.periodo.min / 1000.0f, ultima.periodo.max / 1000.0f,
                  jitter(ultima.periodo), (unsigned long)ultima.deadlines,
                  execucao, ultima.execucao.max / 1000.0f, cpu,
                  media(ultima.imu), ultima.imu.max / 1000.0f, (unsigned long)ultima.imuFalhas,
                  media(ultima.btPeriodo), jitter(ultima.btPeriodo),
                  media(ultima.btUpdate), ultima.btUpdate.max / 1000.0f);
  }
}

// ================= BLUETOOTH =================
ControllerPtr controle = nullptr;

//Callbacks do Bluepad32
void aoConectar(ControllerPtr c) {
  controle = c;
}

void aoDesconectar(ControllerPtr c) {
  controle = nullptr;
}

//Task do Bluetooth
void TaskBluetooth(void *pvParameters) {
  TickType_t proximo = xTaskGetTickCount();
  uint32_t inicioAnterior = 0;

  for (;;) {
    vTaskDelayUntil(&proximo, pdMS_TO_TICKS(PERIODO_BT_MS));
    uint32_t inicio = micros();
    if (inicioAnterior != 0) {
      medir(med.btPeriodo, inicio - inicioAnterior);
    }
    inicioAnterior = inicio;

    BP32.update();
    medir(med.btUpdate, micros() - inicio);

    //Leitura das setas
    float vel = 0.0f;
    float giro = 0.0f;
    if (controle != nullptr && controle->isConnected()) {
      uint8_t setas = controle->dpad();
      if (setas & DPAD_UP) {
        vel = -VEL_SETAS;
      } else if (setas & DPAD_DOWN) {
        vel = VEL_SETAS;
      }
      if (setas & DPAD_RIGHT) {
        giro = GIRO_SETAS;
      } else if (setas & DPAD_LEFT) {
        giro = -GIRO_SETAS;
      }
    }
    velPedida = vel;
    giroPedido = giro;
  }
}

// ================= INICIALIZAÇÃO =================

//Inicialização geral
void setup() {
  Serial.begin(115200);
  delay(800);

  iniciaIMU();
  iniciaMotores();
  BP32.setup(&aoConectar, &aoDesconectar);
  BP32.enableVirtualDevice(false);

  filaTelemetria = xQueueCreate(1, sizeof(DadosTelemetria));

  xTaskCreatePinnedToCore(TaskControl,   "Control",   4096,  NULL, 3,         NULL,  1);
  xTaskCreatePinnedToCore(TaskBluetooth, "Bluetooth", 4096,  NULL, 2,         NULL,  0);
  xTaskCreatePinnedToCore(TaskTelemetry, "Telemetry", 4096,  NULL, 1,         NULL,  0);
}

//Loop inativo
void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}
