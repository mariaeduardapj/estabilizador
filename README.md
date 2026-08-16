# ✋ Estabilizador Inteligente para Auxílio Motor

![Status](https://img.shields.io/badge/status-em%20desenvolvimento-yellow)
![License](https://img.shields.io/badge/license-MIT-blue)
![C++](https://img.shields.io/badge/language-C%2B%2B-blue)
![ESP32](https://img.shields.io/badge/platform-ESP32-green)

![alt text](20260815_230252[1]-1.jpg)

## 📌 Objetivo

Desenvolver um suporte estabilizador inteligente para auxiliar pessoas com dificuldades motoras na realização de atividades do cotidiano.

A proposta é reduzir os efeitos de movimentos involuntários por meio de sensores embarcados e sistemas de controle capazes de identificar oscilações e, futuramente, compensá-las mecanicamente.

## ℹ️ Descrição

O projeto está sendo desenvolvido na disciplina **Projeto Interdisciplinar III** do curso de Engenharia.

A ideia inicial consiste na criação de uma plataforma adaptável para diferentes objetos de uso diário, tais como:

* 🍴 Talheres
* 🪥 Escovas de dente
* 💇 Escovas de cabelo
* 🥤 Copos e recipientes leves
* ✏️ Canetas e instrumentos de escrita

Nesta primeira versão, o sistema realiza a aquisição e análise de dados de movimento utilizando um acelerômetro ADXL345 conectado a um ESP32.

## 🏗️ Arquitetura Inicial

```text
ADXL345
   │
   ▼
ESP32
   │
   ├── Leitura dos eixos X, Y e Z
   ├── Filtragem dos dados
   ├── Cálculo de RMS
   ├── Detecção de movimento
   └── Monitor Serial
```

## ⚙️ Funcionalidades da Versão 0.1

* Leitura do acelerômetro ADXL345
* Calibração inicial
* Filtragem simples dos sinais
* Cálculo da magnitude da aceleração
* Cálculo de RMS em janela de amostras
* Classificação da intensidade de movimento
* Detecção experimental de movimentos repetitivos
* Exibição dos resultados no Serial Monitor

## 🛠️ Hardware Utilizado

* ESP32 Dev Module
* Acelerômetro ADXL345
* Cabos jumper
* Protoboard

## 📚 Bibliotecas

* Adafruit ADXL345
* Adafruit Unified Sensor
* Wire

## 🚧 Status do Projeto

Versão inicial de aquisição e análise de movimento.

Funcionalidades futuras previstas:

* Controle de servomotores
* Sistema de estabilização ativa
* Ajuste automático de sensibilidade
* Interface gráfica para monitoramento
* Estudos com algoritmos de controle
* Possível integração com aprendizado de máquina

## 👨‍🔬 Equipe do Projeto

Projeto desenvolvido por:

* Isadora Ferreira Ferreira
* Letícia Pietra Bertola
* Lucas de Souza Zutin
* Maria Eduarda Pereira de Jesus
* Maria Eduarda Ravanhani
* Mariana Heloísa Araujo Toto

## 📄 Licença

Este projeto é destinado a fins acadêmicos e de pesquisa.

---

**Projeto Interdisciplinar III — Engenharia**

**Estabilizador Inteligente v0.1**
