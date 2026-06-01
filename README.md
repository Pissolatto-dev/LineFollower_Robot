# Robô Seguidor de Linha (Line Follower) — Mark I

Este repositório contém o firmware de controle desenvolvido em linguagem C (C++/Arduino) para um robô seguidor de linha de alta velocidade. O projeto foi projetado e construído do zero para competir na **competição interna de robótica da UENP** (Universidade Estadual do Norte do Paraná).

O foco principal do desenvolvimento foi a implementação de uma malha de controle fechada robusta baseada em **Controle PD (Proporcional Derivativo)** e **Velocidade Adaptativa**, garantindo uma navegação fluida através de leitura matricial de sensores.

---

## Especificações de Hardware (Setup Técnico)

A arquitetura de hardware foi projetada para priorizar uma alta relação potência-peso, utilizando componentes de resposta rápida:

* **Microcontrolador:** Arduino Nano ATmega328P (processamento distribuído a uma frequência de loop de aproximadamente 200Hz).
* **Atuadores:** 2x Motores DC de **3000 RPM** (alta rotação para ganho de velocidade linear em trechos retos).
* **Alimentação:** Bateria **LiPo de 7.4V** (garantindo descarga de corrente estável e alta taxa de C).
* **Driver de Motores:** Ponte H (controle independente de sentido e velocidade via modulação por largura de pulso - PWM).
* **Sensores:** Array/Matriz integrada com **8 sensores infravermelhos reflexivos** analógicos para leitura de contraste de pista (Threshold binarizado em software).

---

## Arquitetura de Software e Controle

O firmware vai além dos tradicionais algoritmos baseados em estruturas condicionais `if/else` simples, implementando conceitos avançados de sistemas embarcados:

1. **Estimação de Posição via Média Ponderada (Centro de Massa):** Cada um dos 8 sensores possui um peso geométrico atribuído de `0` a `7000`. O sistema calcula o centro de massa da linha na pista, gerando um erro milimétrico contínuo em relação ao *SetPoint* central (`3500`).
2. **Controle Proporcional Derivativo (PD):** O termo Proporcional corrige o desvio atual do robô, enquanto o termo Derivativo calcula a taxa de variação desse erro (velocidade de afastamento) para amortecer a resposta dos motores, mitigando oscilações severas (*overshoot*).
3. **Gerenciamento de Velocidade Adaptativa:** O sistema analisa a intensidade do erro e diminui dinamicamente a velocidade base do robô nas curvas. Isso garante maior torque operacional e estabilidade em trechos sinuosos, retornando ao PWM máximo (`255`) em retas.

---

## Desempenho na Competição & Lições Aprendidas

O robô conquistou o **4º Lugar** na classificação geral da competição da UENP. Embora o sistema de software e a malha de controle tenham respondido perfeitamente (conforme verificado via telemetria serial), o hardware enfrentou limitações físicas severas na pista de teste:

* **Déficit de Aderência (Traction Control):** Os motores de 3000 RPM geraram um torque dinâmico muito agressivo. Devido à falta de compostos aderentes adequados nos pneus (grip insuficiente), as rodas patinaram em curvas de alta velocidade, causando destracionamento e perda momentânea de rastreamento.
* **Atrito da Roda Boba (Caster Wheel):** A roda de apoio utilizada apresentou problemas de alinhamento e rolamento, gerando um vetor de arrasto mecânico indesejado nas curvas fechadas, o que sobrecarregou os motores principais e reduziu a eficiência das correções do PD.

---

## O Futuro: Roteiro para o Mark II

Este projeto foi classificado formalmente como a versão **Mark I**. Ele validou com sucesso toda a lógica matemática, a eletrônica e a arquitetura de código. 

A versão **Mark II** será desenvolvida ainda este ano, focando na resolução dos gargalos mecânicos identificados:
* Redesenho do chassi para otimização do centro de gravidade.
* Substituição dos pneus por compostos de silicone de alta aderência.
* Implementação de uma roda boba baseada em esfera de metal polido de baixo atrito.
* Implementação de um código baseado em um sistema PID (Proporcional, Integral e Derivativo.)

---
*O código completo e comentado está disponível no arquivo principal deste repositório.*
