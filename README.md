# Rebobinadeira de filme com controle de tensão por bailarino

**Projeto Integrado – Instrumentação e Microcontroladores** · 2º semestre de 2026

![Rebobinadeira montada](docs/foto_projeto.jpg)

## Integrantes

| Nome | RA |
|---|---|
| Felipe Cerquiaro da Silva Trancho | 22.01106-4 |
| Pedro Frehse Baltar | 23.95013-7 |
| Tiago Tosto Pereira Regente | 23.00815-6 |

## Objetivo

Construir uma rebobinadeira que transfere filme plástico de um rolo de entrada para um rolo de saída, com:
- **tensão constante** no filme;
- **velocidade controlada**;
- **medição do comprimento** passado, parando sozinha ao atingir o alvo definido pelo operador.

O controle é feito por um microcontrolador **RP2040** (Raspberry Pi Pico) com sistema operacional de tempo real **FreeRTOS**, numa placa de circuito impresso própria.

## Descrição geral do sistema

O filme sai do rolo de entrada, passa **por baixo** de um rolo móvel (o *bailarino*), **por cima** de um rolo guia e **por baixo** do rolo do encoder, e é enrolado no rolo de saída.

- **Tensão:** é dada pelo **peso do rolo bailarino**. Não há mola, contrapeso nem célula de carga. Enquanto o braço do bailarino flutua no meio do curso, a tensão fica garantida pela gravidade.
- **Malha 1 – braço do bailarino → freio.** Um potenciômetro no eixo do braço mede sua posição (sensor **analógico**). Um controlador PID comanda um **servo** que pressiona uma sapata de borracha contra um tambor no rolo de entrada:
  - braço subindo → freio alivia;
  - braço descendo → freio aperta.

  Mantendo o braço no meio, a entrada libera exatamente o filme que a saída puxa.
- **Malha 2 – velocidade do filme → motor.** Um **encoder óptico** de ranhura (sensor **digital**) num rolo de Ø30 mm gera um pulso a cada 4,712 mm de filme. O firmware mede a velocidade pelo tempo entre pulsos e comanda um **motor de passo NEMA 17** no rolo de saída. Usa feed-forward pelo diâmetro estimado do rolo, que cresce ao enrolar, e uma correção PI.
- **Comprimento:** contado nos pulsos do encoder, independente do diâmetro dos rolos. Perto do alvo, a velocidade é reduzida para parar no ponto certo.
- **Supervisão:** uma máquina de estados conduz o trabalho: PRONTO → PRÉ-TENSÃO → RODANDO → PARANDO → CONCLUÍDO. Alarmes param a máquina em caso de:
  - tensão alta;
  - ruptura ou fim do filme;
  - falha do encoder.

  Um botão de emergência normalmente fechado para tudo, inclusive se o fio romper.
- **Interface:** display OLED e três botões para escolher alvo e velocidade, iniciar e parar. Telemetria e comandos de ajuste pela serial USB.

## Diagrama de blocos

```mermaid
flowchart LR
    subgraph ENT["Entradas"]
        POT["Potenciômetro 10 kΩ<br/>posição do bailarino<br/>(analógico, ADC0)"]
        ENC["Encoder óptico H206<br/>velocidade e comprimento<br/>(digital, GP18)"]
        BOT["Botões B1, B2, B3"]
        EST["Emergência NF<br/>(GP15)"]
    end

    subgraph MCU["Raspberry Pi Pico – RP2040 + FreeRTOS"]
        SEG["Tarefa segurança<br/>10 ms"]
        CTRL["Tarefa controle 20 ms<br/>PID do freio<br/>malha de velocidade<br/>máquina de estados"]
        IHM["Tarefas botões,<br/>tela e telemetria"]
    end

    subgraph SAI["Saídas"]
        SERVO["Servo MG995<br/>freio do rolo de entrada<br/>(PWM, GP13)"]
        DRV["Driver A4988<br/>(STEP GP1, DIR GP0, EN GP6)"]
        MOTOR["Motor de passo NEMA 17<br/>rolo de saída"]
        OLED["Display OLED SSD1306<br/>(I²C, GP16/GP17)"]
        USB["Serial USB<br/>telemetria e comandos"]
    end

    POT --> CTRL
    ENC --> CTRL
    BOT --> IHM --> CTRL
    EST --> SEG
    CTRL --> SERVO
    CTRL --> DRV --> MOTOR
    SEG --> DRV
    SEG --> SERVO
    CTRL --> IHM
    IHM --> OLED
    IHM --> USB
```

```mermaid
flowchart LR
    E["Rolo de entrada<br/>+ freio"] --> B["Bailarino<br/>(tensão por gravidade)"] --> G["Rolo guia"] --> C["Rolo do encoder"] --> S["Rolo de saída<br/>+ NEMA 17"]
```

## Requisitos da disciplina

| Requisito | Como foi atendido |
|---|---|
| Duas grandezas físicas, um sensor analógico e um digital | Posição do braço do bailarino (potenciômetro, ADC) e velocidade e comprimento do filme (encoder óptico) |
| Condicionamento e tratamento de sinais | Filtro RC de 160 Hz na PCB; média de 16 amostras e filtro digital no potenciômetro; medição de velocidade por período |
| Processamento local | PID do freio com ganho escalonado, controle de velocidade com feed-forward, máquina de estados e alarmes |
| Microcontrolador RP2040 | Raspberry Pi Pico |
| RTOS | FreeRTOS, com tarefas de segurança, controle, botões, tela, telemetria e comandos, fila de eventos e mutex |
| Comunicação de dados | I²C (display OLED) e serial USB (telemetria e comandos) |
| Interface com o usuário | Display OLED 128×64 e botões |
| PCB própria | Face simples, 142 × 112 mm, projetada no KiCad |

## Hardware

### Mecânica
- Duas chapas laterais de MDF 9 mm (600 × 170 mm), paralelas a 140 mm, com rolamentos em todos os eixos.
- Bailarino (balancim) por gravidade, sem batentes mecânicos: o curso útil do braço é definido na calibração do potenciômetro.
- Freio: servo empurrando uma alavanca com sapata de borracha contra um tambor de PLA Ø60 mm no eixo de entrada.
- Motor de passo direto no eixo de saída, a 1/16 de passo (3200 passos por volta).
- Disposição dos eixos e caminho do filme:

![Disposição dos eixos e caminho do filme](docs/disposicao_eixos.png)

- Peças impressas em PLA: STL em [`hardware/cad/stl/`](hardware/cad/stl/) e arquivos do SolidWorks em [`hardware/cad/solidworks/`](hardware/cad/solidworks/). As chapas de MDF (base e laterais) estão em [`hardware/cad/estrutura_mdf/`](hardware/cad/estrutura_mdf/), em DXF para corte e em SolidWorks.

![Vistas isométricas das peças impressas](docs/pecas_impressas.png)

| Peça | Função |
|---|---|
| Acoplamento_Potenciometro | Liga o eixo do bailarino ao eixo do potenciômetro |
| Braço_Servo | Alavanca do freio (40,45 mm), leva a sapata de borracha |
| Disco_Encoder | Disco de 20 ranhuras, Ø40 mm, no rolo do encoder |
| Display | Suporte do display OLED |
| Pino_Bailarino | Eixo do braço do bailarino, apoiado em rolamentos |
| Rolo_Eixos | Rolos guia e do encoder |
| Rolo_balancinho | Rolo móvel do bailarino (define a tensão pelo peso) |
| Suporte_Balancinho | Braço que liga o pino do bailarino ao rolo móvel |
| Suporte_Motor_Passo | Fixa o NEMA 17 na chapa lateral, coaxial ao rolo de saída |
| Suporte_Potenciometro | Posiciona o potenciômetro alinhado ao pivô |
| Suporte_Sensor_Optico | Fixa o sensor de ranhura junto ao disco do encoder |
| Suporte_ServoMotor | Fixa o servo do freio ao lado do tambor |
| Tambor_Eixo_entrada | Tambor de freio Ø60 mm no eixo do rolo de entrada |

### Eletrônica
- **Alimentação:** fonte única de 12 V com proteção contra inversão de polaridade. Um conversor buck externo gera 5 V para o servo e o Pico.
- **PCB:** face simples, 142 × 112 mm, sem jumpers, projetada no KiCad ([`hardware/pcb/`](hardware/pcb/)). O DRC não aponta erros elétricos: 0 pads desconectados e 0 erros de footprint. Os 25 itens do relatório são avisos de configuração da biblioteca de footprints.

![Esquema elétrico da placa de controle](docs/esquema_eletrico.png)

| Vista 3D | Trilhas de cobre |
|---|---|
| ![Vista 3D da PCB](docs/pcb3d_vista_cima.png) | ![Trilhas de cobre da PCB](docs/pcb_layout_cobre.png) |

| Sinal | Pino do Pico |
|---|---|
| DIR / STEP / EN do A4988 | GP0 / GP1 / GP6 |
| Servo do freio | GP13 |
| Emergência (NF) | GP15 |
| I²C do OLED (SDA / SCL) | GP16 / GP17 |
| Encoder (canal A) | GP18 |
| Botões B2 / B3 / B1 | GP20 / GP21 / GP22 |
| Potenciômetro | GP26 (ADC0) |

A lista completa de componentes está em [`hardware/LISTA_DE_COMPONENTES.md`](hardware/LISTA_DE_COMPONENTES.md).

## Firmware

Código em C com o Pico SDK 2.3.1 e o FreeRTOS, em [`firmware/`](firmware/):

| Arquivo | Conteúdo |
|---|---|
| `src/main.c` | Tarefas do FreeRTOS, máquina de estados, calibração, comandos pela serial, tela |
| `src/pid.c`, `src/pid.h` | PID discreto: derivada sobre a medição com filtro, anti-windup, reinício sem degrau |
| `src/malhas.c`, `src/malhas.h` | Malha do freio com ganho escalonado e malha de velocidade com feed-forward pelo diâmetro |
| `src/oled.h` | Driver do display SSD1306 |

**Como compilar:**
1. Baixe o FreeRTOS-Kernel para dentro de `firmware/`. Ele não vai junto no repositório: `git clone https://github.com/FreeRTOS/FreeRTOS-Kernel.git firmware/FreeRTOS-Kernel`.
2. No VS Code, use a extensão Raspberry Pi Pico: **Import Project** → pasta `firmware` → **Compile Project**.
3. Grave o `build/rebobinadeira.uf2` no Pico (modo BOOTSEL).

## Operação

| Botão | Toque curto | Segurar |
|---|---|---|
| B1 | Iniciar / parar / confirmar | Trocar campo editado; sair de alarme |
| B2 / B3 | Diminuir / aumentar | Repetir |
| Emergência | Para o motor, desabilita o driver e aplica o freio no máximo | Para voltar: soltar o botão e segurar B1 |

## Estrutura do repositório

```
├── README.md
├── docs/                  fotos, figuras e apresentação oral
├── hardware/
│   ├── pcb/               projeto KiCad e relatório de DRC
│   ├── cad/
│   │   ├── stl/           peças impressas (STL)
│   │   ├── solidworks/    peças impressas (SolidWorks)
│   │   └── estrutura_mdf/ base e laterais de MDF (DXF e SolidWorks)
│   └── LISTA_DE_COMPONENTES.md
└── firmware/              código C + FreeRTOS do RP2040
```

A apresentação oral está em [`docs/Apresentacao_Oral_Rebobinadeira.pptx`](docs/Apresentacao_Oral_Rebobinadeira.pptx).
