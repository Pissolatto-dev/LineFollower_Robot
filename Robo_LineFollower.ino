#include <Arduino.h>

/**
 * @file Robo_LineFollower.ino
 * @brief Sistema de controle para Robô Seguidor de Linha Proporcional Derivativo (PD).
 * @details Implementa leitura de matriz de 8 sensores infravermelhos, cálculo de centro 
 * por média ponderada, controle de estabilidade PD e velocidade adaptativa.
 */

// Ponte H - Controle do Motor A (Esquerdo)
#define PWMA 9  // Controle de velocidade por PWM
#define AIN1 8  // Sentido de rotação 1
#define AIN2 7  // Sentido de rotação 2

// Ponte H - Controle do Motor B (Direito)
#define PWMB 3  // Controle de velocidade por PWM
#define BIN1 6  // Sentido de rotação 1
#define BIN2 5  // Sentido de rotação 2

// Controle de Standby do Driver de Motores
#define STBY 4

// Matriz de Sensores Ópticos 
#define S1 A0
#define S2 A1
#define S3 A2
#define S4 A3
#define S5 A4
#define S6 A5
#define S7 A6
#define S8 A7

// Dinâmica de Velocidade
const int velBase = 255;    // Velocidade nominal em trechos retos
const int velMax = 170;     // Teto máximo de segurança permitido para os motores
const int velMin = 90;      // Piso mínimo da velocidade adaptativa em curvas fechadas
const int velMinRoda = 60;  // Velocidade mínima por roda para evitar travamento estático (stiction)

// Calibração do Sensor
const int LIMIAR = 910; 

// Ganhos do Controlador PD
float Kp = 0.085;           // Ganho Proporcional: Corrige o erro atual com base na distância do centro
float Kd = 1.62;            // Ganho Derivativo: Amortece a oscilação prevendo a taxa de variação do erro

int erroAnterior = 0;       // Armazena o histórico para o cálculo da derivada no próximo ciclo

void setup() {
  // Inicialização dos pinos de saída do driver de motores
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  // Ativação do Driver de Motores 
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  // Inicialização da comunicação serial para telemetria e debug
  Serial.begin(115200);
}

// Funções de Atuação

/**
 * @brief Envia os sinais de controle PWM e direção para os motores.
 * @param velEsq Velocidade corrigida do motor esquerdo.
 * @param velDir Velocidade corrigida do motor direito.
 */
void moverMotores(int velEsq, int velDir) {
  // Garante que os valores fiquem estritamente dentro da zona operacional do PWM
  velEsq = constrain(velEsq, 0, 255);
  velDir = constrain(velDir, 0, 255);

  // Atuação no Canal Esquerdo (Avanço)
  analogWrite(PWMA, velEsq);
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);

  // Atuação no Canal Direito (Avanço)
  analogWrite(PWMB, velDir);
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, LOW);
}

void loop() {
  int valores[8];
  
  // 1. Aquisição de dados analógicos da matriz de sensores
  valores[0] = analogRead(S1);
  valores[1] = analogRead(S2);
  valores[2] = analogRead(S3);
  valores[3] = analogRead(S4);
  valores[4] = analogRead(S5);
  valores[5] = analogRead(S6);
  valores[6] = analogRead(S7);
  valores[7] = analogRead(S8);

  // 2. Binarização dos dados (Filtro passa-alta baseado no limiar de calibração)
  int ativos[8];
  for (int i = 0; i < 8; i++) {
    ativos[i] = (valores[i] > LIMIAR) ? 1 : 0; // 1 para linha detectada, 0 para fundo
  }

  // 3. Estimação da Posição do Robô usando Média Ponderada
  // Atribui pesos geométricos aos sensores (de 0 a 7000). O centro perfeito é 3500.
  long numerador = 0;
  long denominador = 0;
  int pesos[8] = {0, 1000, 2000, 3000, 4000, 5000, 6000, 7000};
  
  for (int i = 0; i < 8; i++) {
    if (ativos[i]) {
      numerador += pesos[i];
      denominador += 1; // Conta quantos sensores estão lendo a linha simultaneamente
    }
  }

  int posicao;
  if (denominador > 0) {
    posicao = numerador / denominador; // Centro de massa da linha na matriz
  } else {
    posicao = 3500; // Caso perca a linha por completo, assume o último centro padrão
  }

  // 4. Algoritmo de Controle PD (Proporcional Derivativo)
  int erro = posicao - 3500;                    // Afastamento do robô em relação ao centro (SetPoint)
  int deriv = erro - erroAnterior;              // Taxa de variação do erro (velocidade de afastamento)
  int correcao = (Kp * erro) + (Kd * deriv);    // Sinal de correção gerado pelo controlador
  erroAnterior = erro;                          // Atualiza o histórico para o próximo ciclo recursivo

  // 5. Gerenciamento de Velocidade Adaptativa
  // Reduz a velocidade linear do robô proporcionalmente ao tamanho do erro (curvas fechadas)
  int ajuste = abs(erro) / 20; 
  int velAdapt = velBase - ajuste;
  velAdapt = constrain(velAdapt, velMin, velMax); // Aplica saturação para manter a velocidade segura

  // 6. Mixagem de Sinais e Cálculo das Velocidades Finais por Roda
  int velEsq = velAdapt - correcao; // Curva para a esquerda diminui a roda esquerda
  int velDir = velAdapt + correcao; // Curva para a direita diminui a roda direita

  // 7. Tratamento de Exceções e Segurança de Atuação
  if (denominador == 0) {
    // Fail-safe: Linha completamente perdida -> Interrompe a energia de ambos os motores
    velEsq = 0;
    velDir = 0;
  } else {
    // Saturação inferior para evitar que uma roda pare totalmente e trave o robô no meio da curva
    velEsq = constrain(velEsq, velMinRoda, velMax);
    velDir = constrain(velDir, velMinRoda, velMax);
  }

  // 8. Envio dos comandos calculados para a camada física de hardware
  moverMotores(velEsq, velDir);

  // Telemetria via Serial Monitor para debug em tempo real (Análise Gráfica/Serial Plotter)
  Serial.print("Erro: "); Serial.print(erro);
  Serial.print(" | VelAdapt: "); Serial.print(velAdapt);
  Serial.print(" | Esq: "); Serial.print(velEsq);
  Serial.print(" | Dir: "); Serial.println(velDir);

  // Loop de controle rodando a aproximadamente 200Hz
  delay(5);
}