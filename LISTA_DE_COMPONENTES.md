# Lista de componentes — PCB da rebobinadeira

Placa: face simples (cobre só embaixo, sem jumpers), 142 × 112 mm, fenolite ou FR-4 1,6 mm.
Furos dos componentes: 1,0 mm. Furos de fixação: 4 × 3,2 mm (M3) nos cantos.
Passo da grade: 2,54 mm.

## Componentes soldados na placa

| Ref | Qtd | Componente | Valor / especificação | Encapsulamento / passo | Função |
|---|---|---|---|---|---|
| U1 | 1 | Raspberry Pi Pico (RP2040, sem Wi-Fi) | — | 2 × barra fêmea 1×20, 2,54 mm (recomendado: não soldar o Pico direto) | Microcontrolador |
| U2 | 1 | Módulo driver A4988 (Pololu ou clone) | Vref a ajustar: Vref = 8·Rs·I | 2 × barra fêmea 1×8, 2,54 mm | Driver do NEMA 17, 1/16 de passo (MS1–MS3 ligados a 3V3) |
| C1 | 1 | Capacitor eletrolítico | 470 µF / 25 V (mín.) | Radial, passo 5,08 mm, Ø10 mm | Bulk da entrada de 12 V |
| C2 | 1 | Capacitor eletrolítico | 100 µF / 25 V (mín.) | Radial, passo 2,54 mm, Ø6,3 mm | Desacoplamento do VMOT junto ao A4988 (obrigatório: protege o driver de picos) |
| C4 | 1 | Capacitor eletrolítico | 470 µF / 16 V (10 V já serve) | Radial, passo 2,54 mm; um Ø8 mm com passo 3,5 mm entra dobrando os terminais | Reserva de 5 V para o pico de corrente do servo |
| C5 | 1 | Capacitor cerâmico | 100 nF / 50 V | Disco/multicamada, passo 5,08 mm | Filtro RC do ADC (com R1, fc ≈ 160 Hz) |
| R1 | 1 | Resistor | 10 kΩ, 1/4 W, 5 % | Axial, passo 10,16 mm | Filtro RC do ADC / proteção do GP26 |
| D1 | 1 | Diodo Schottky | 1N5822 (3 A, 40 V) | Axial DO-201, passo 15,24 mm | Proteção contra inversão de polaridade dos 12 V |
| D2 | 1 | Diodo Schottky | 1N5819 (1 A, 40 V) | Axial DO-41, passo 12,7 mm | 5 V → VSYS do Pico (deixa ligar o USB junto sem conflito) |
| J1 | 1 | Borne parafuso 2 vias | KF301-2P ou equivalente | Passo 5,08 mm | Entrada da fonte de 12 V |
| J10 | 1 | Borne parafuso 2 vias | KF301-2P | Passo 5,08 mm | 12 V → entrada do buck |
| J11 | 1 | Borne parafuso 2 vias | KF301-2P | Passo 5,08 mm | Saída de 5 V do buck → placa |
| J2 | 1 | Barra de pinos macho 1×4 (ou borne 4 vias 2,54) | — | Passo 2,54 mm | Bobinas do NEMA 17 (1B, 1A, 2A, 2B) |
| J4 | 1 | Barra de pinos macho 1×3 | — | Passo 2,54 mm | Servo MG995 (sinal, +5 V, GND) |
| J5 | 1 | Barra de pinos macho 1×3 | — | Passo 2,54 mm | Potenciômetro do bailarino (AGND, cursor, 3V3) |
| J6 | 1 | Barra de pinos macho 2×3 | — | Passo 2,54 mm | Encoder óptico (ENC_A, ENC_B, GND, 3V3) |
| J7 | 1 | Barra de pinos macho 2×3 | — | Passo 2,54 mm | Display OLED I²C (SDA, SCL, GND, 3V3) |
| J8, J12, J13 | 3 | Barra de pinos macho 1×2 | — | Passo 2,54 mm | Botões B1, B2, B3 (sinal + GND) |
| J9 | 1 | Barra de pinos macho 1×2 | — | Passo 2,54 mm | Botão de emergência (NF) |

Quantidades de barra: 2 × fêmea 1×20, 2 × fêmea 1×8 e cerca de 26 pinos macho (dá para cortar de uma barra 1×40).

## Ligados à placa (fora dela)

| Qtd | Item | Especificação | Liga em |
|---|---|---|---|
| 1 | Fonte de bancada | 12 V, 2 A ou mais | J1 |
| 1 | Conversor buck | LM2596 (ou MP1584), ajustado para 5,0 V **antes** de ligar na placa | J10 (entrada) e J11 (saída) |
| 1 | Motor de passo | NEMA 17, bipolar 4 fios | J2 |
| 1 | Servo | TowerPro MG995 (freio) | J4 |
| 1 | Potenciômetro | 10 kΩ linear, eixo 6 mm | J5 |
| 1 | Sensor óptico de ranhura | Módulo tipo H206/FC-03, saída digital 3,3 V (alimentado em 3V3) | J6 |
| 1 | Disco do encoder | 20 ranhuras, Ø40 mm, impresso | Eixo do rolo do encoder |
| 1 | Display | OLED SSD1306 128×64 I²C, endereço 0x3C | J7 |
| 3 | Botão | Push-button 2 pinos, NA | J8 (B1), J13 (B3), J12 (B2) |
| 1 | Botão de emergência | Cogumelo com contato **NF** (abre ao apertar) | J9 |
| 1 | Dissipador | Dissipador pequeno para o A4988 (vem com a maioria dos módulos) | U2 |

## Avisos de montagem
- Ajuste o buck para 5,0 V com o multímetro antes de ligar J11.
- Ajuste o Vref do A4988 antes de ligar o motor (pendente: falta a corrente do motor e o valor de Rs do módulo).
- Nunca conecte ou desconecte o motor com o A4988 energizado: isso queima o driver.
- C1, C2 e C4 são polarizados: confira o + na serigrafia.
- D1 e D2 têm polaridade: a faixa do corpo é o catodo (K).
