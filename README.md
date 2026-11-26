# Trabalho - Sistemas Embarcados para Veículos Aéreos

Fork do repositório base da disciplina, com o firmware YMFC-AL (controlador de voo para quadricóptero com Arduino Uno + MPU-6050). Este README descreve as alterações feitas no código, o motivo de cada uma e o resultado da compilação.

**Integrantes:**

## Estrutura

```
YMFC-AL_setup/              -> configura receptor e giroscópio e grava tudo na EEPROM
YMFC-AL_esc_calibrate/      -> calibração dos ESCs e teste de motores/vibração
YMFC-AL_Flight_controller/  -> controlador de voo (PID + auto level)
```

Ordem de uso: `setup` → `esc_calibrate` → `Flight_controller`. Os três precisam ser gravados no mesmo Arduino, porque o controlador de voo lê da EEPROM o que o `setup` gravou.

## Resumo do funcionamento

O controlador roda num loop fixo de 4 ms (250 Hz). A cada ciclo:

1. Os pulsos do receptor (pinos 8 a 11) são medidos por interrupção de mudança de pino (`PCINT0`) e convertidos para a faixa 1000-2000 µs usando os limites gravados na EEPROM.
2. O MPU-6050 é lido via I2C (400 kHz): acelerômetro em ±8 g e giroscópio em ±500 °/s (65,5 LSB por °/s).
3. O ângulo é estimado com um filtro complementar: o giroscópio é integrado a cada ciclo e corrigido aos poucos pelo ângulo do acelerômetro (peso 0,9996 / 0,0004).
4. No modo auto level, o ângulo vira uma correção no setpoint de velocidade angular, e três PIDs (roll, pitch e yaw) calculam a saída.
5. A saída é misturada no acelerador para os 4 motores, com compensação de tensão da bateria, e os pulsos dos ESCs são gerados manualmente nos pinos 4 a 7, com todos subindo juntos no começo do ciclo.

Como o ângulo vem da integração `ângulo += leitura * (1 / (250 Hz * 65,5))`, o tempo de loop precisa ser exatamente 4 ms. Se mudar, o ângulo calculado sai errado. Por isso as alterações abaixo tentam não aumentar o tempo de processamento de forma relevante.

## Alterações

### 1. Cada sketch na sua própria pasta

No repositório base os três `.ino` estavam na raiz. O Arduino IDE exige que o arquivo principal fique numa pasta com o mesmo nome e junta todos os `.ino` de uma pasta num único programa. Do jeito que estava, o IDE pede para mover o arquivo e, se os três ficarem juntos, a compilação falha por `setup()`/`loop()` duplicados.

### 2. Pulso dos ESCs e estouro do `micros()`

**Problema:** o fim de cada pulso era calculado como instante absoluto (`timer_channel_1 = esc_1 + loop_timer`) e comparado com `micros()`. O `micros()` é um `unsigned long` e volta a zero a cada ~71,6 minutos. Se o pulso começa pouco antes do estouro, `esc_1 + loop_timer` dá a volta e vira um número pequeno, então a comparação `timer_channel_1 <= micros()` já é verdadeira logo de cara e o pulso sai com quase 0 µs. Isso gera um ciclo com os motores em comando mínimo durante o voo.

**Correção:** comparar o tempo decorrido desde a subida do pulso, `micros() - loop_timer >= esc_1`. Na subtração entre `unsigned long` o estouro se cancela, então o resultado continua certo. A espera do loop (`micros() - loop_timer < 4000`) já era feita assim. No `esc_calibrate` a espera usava `zero_timer + 4000 > micros()`, que tinha o mesmo problema, e também foi corrigida.

### 3. Checagem do tipo de giroscópio

O código tinha:

```c
if(eeprom_data[31] == 2 || eeprom_data[31] == 3)delay(10);
```

O comentário diz que o programa deve parar se o setup foi feito sem MPU-6050, mas esse `if` só espera 10 ms e segue em frente, rodando o controlador com um sensor que ele não sabe ler. Foi trocado por um `while(eeprom_data[31] != 1)` que trava o programa piscando o LED, cobrindo também o caso de EEPROM com valor inválido.

### 4. Robustez da leitura I2C

- `Wire.setWireTimeout(3000, true)`: sem timeout, um ruído ou mau contato no barramento I2C pode travar a biblioteca Wire para sempre, com os ESCs parados no último pulso. Com o timeout, a operação é abortada e o barramento é reiniciado.
- No AVR, o `Wire.requestFrom()` já é bloqueante e retorna quantos bytes chegaram. O original ignorava o retorno e depois ficava em `while(Wire.available() < 14);`, que vira um loop infinito se a leitura falhar. Agora a leitura só é usada se chegaram os 14 bytes. Senão, os valores anteriores são mantidos e o LED de aviso acende.
- A subtração do offset de calibração do giroscópio estava fora do bloco de leitura. Se a leitura falhasse, o offset seria subtraído de novo do valor antigo. Agora ela fica dentro do bloco.
- No `set_gyro_registers()`, a verificação do registrador `0x1B` também usa o retorno do `requestFrom()`.
- A conversão dos canais do receptor ficava entre o `requestFrom()` e o `while(Wire.available())`, como se fosse executada enquanto os dados chegavam. Como o `requestFrom()` é bloqueante isso não acontecia, então ela foi movida para depois da leitura do sensor. Ela continua sendo chamada no mesmo ponto do loop, durante a janela do pulso dos ESCs.

### 5. Leitura atômica do receptor

`receiver_input[]` é escrito dentro da ISR e lido no loop principal, mas não era `volatile`. Sem `volatile`, o compilador pode guardar o valor num registrador e não ler a memória de novo. Além disso, é um `int` de 2 bytes num microcontrolador de 8 bits: a cópia leva duas instruções e a interrupção pode acontecer entre elas, misturando o byte alto de um pulso com o byte baixo de outro. Por exemplo, se o valor muda de 1535 (`0x05FF`) para 1536 (`0x0600`) no meio da cópia, o loop pode ler 1280 (`0x0500`) ou 1791 (`0x06FF`). Foi declarado `volatile` e copiado entre `noInterrupts()` e `interrupts()`, o que deixa as interrupções desligadas por poucos ciclos de clock. Os `receiver_input_channel_x` deixaram de ser `volatile`, porque não são usados na ISR.

### 6. Failsafe de perda de sinal

O original não tinha nenhum tratamento para perda de sinal do rádio. Se o receptor parasse de mandar pulsos, `receiver_input[]` ficava com o último valor e o drone continuava com o último comando para sempre.

Agora:

- A ISR só aceita pulsos entre 900 e 2100 µs, descartando ruído e mau contato, e guarda o instante do último pulso válido de cada canal.
- Se algum canal fica mais de 100 ms sem pulso válido (`check_failsafe()`), roll, pitch e yaw vão para o centro, e o auto level mantém o drone nivelado. O acelerador começa do último valor (limitado a 1500 µs) e desce 1 µs a cada 4 ciclos (~62 µs/s) até 1100 µs, quando os motores são desarmados. O LED acende.
- Durante o failsafe não é possível armar os motores.
- Se o sinal voltar, o controle volta para o rádio.

É um failsafe simples. Ele não sabe a altura do drone, então a taxa de descida foi escolhida devagar de propósito. Também só funciona com receptores que **param** de mandar pulso ao perder o sinal. Os que repetem o último valor precisam ter o failsafe configurado no próprio receptor.

### 7. PID: derivada na medida

No original o termo D era `Kd * (erro - erro_anterior)`, com `erro = gyro - setpoint`. Quando o setpoint muda de uma vez, a derivada do erro tem um pico (*derivative kick*). Isso acontece o tempo todo, porque o receptor manda um quadro a cada ~20 ms, ou seja, a cada 5 ciclos do loop. O setpoint fica parado por 5 ciclos e depois muda em degrau. Mover o stick 100 µs dentro de um quadro faz o setpoint pular ~33 °/s em um ciclo. Com `Kd = 12`, isso dá um pico de ~400 µs na saída, que já é o limite do PID (±400).

Agora o D usa só a variação da medida: `Kd * (gyro - gyro_anterior)`. Para perturbações externas (vento, por exemplo) o efeito é o mesmo de antes, porque o setpoint não muda. Só sai o pico causado pelo comando. Na hora de armar, `gyro_anterior` começa com a leitura atual, para não haver salto na primeira iteração.

### 8. PID: integrador congelado no chão

Com os motores armados e o acelerador no mínimo, o drone está apoiado no chão e não consegue corrigir nenhum erro de ângulo. Num chão inclinado, o integrador acumulava até o limite e o drone saía torto ou tombava ao decolar. Agora o termo I só acumula com o acelerador acima de 1100 µs (`PID_I_THROTTLE_MIN`). Abaixo disso ele fica congelado, não zerado, para não perder o valor numa descida rápida com o acelerador baixo.

### 9. Constantes com nome

Os números `0.0000611`, `0.000001066`, `65.5` e `4000` apareciam soltos no código. Eles viraram constantes calculadas a partir do período do loop e da sensibilidade do giroscópio:

```c
#define LOOP_PERIOD_US          4000
#define GYRO_LSB_PER_DPS        65.5
#define GYRO_ANGLE_FACTOR       (LOOP_PERIOD_US / 1000000.0 / GYRO_LSB_PER_DPS)  // 0.0000611
#define GYRO_ANGLE_FACTOR_RAD   (GYRO_ANGLE_FACTOR * PI / 180.0)                 // 0.000001066
```

O compilador calcula esses valores na compilação, então não há custo em tempo de execução, e fica claro de onde cada número vem. O comentário original `1 / (250Hz / 65.5)` estava errado: o certo é `1 / (250 * 65.5)`.

### 10. Outras correções pequenas

- `esc_calibrate`: o modo de ângulos (`a`) não tinha a proteção contra `asin()` de valor maior que 1, que gera NaN. O controlador de voo já tinha essa proteção.
- Comentários errados: o registrador `ACCEL_CONFIG` é `0x1C` (o comentário dizia `1A`) e a leitura começa no `0x3B` (o comentário dizia `43h`).
- As variáveis `timer_channel_x` e `esc_timer` deixaram de ser usadas e foram removidas.

## Compilação

Compilado com `arduino-cli` 1.2.0, core `arduino:avr` 1.8.6, placa Arduino Uno (ATmega328P), com `--warnings all` e sem nenhum aviso.

```
arduino-cli compile -b arduino:avr:uno --warnings all YMFC-AL_Flight_controller
arduino-cli compile -b arduino:avr:uno --warnings all YMFC-AL_esc_calibrate
arduino-cli compile -b arduino:avr:uno --warnings all YMFC-AL_setup
```

Pelo Arduino IDE, basta abrir o `.ino` de dentro de cada pasta e selecionar a placa Arduino Uno.

| Sketch | Flash original | Flash final | RAM original | RAM final |
|---|---|---|---|---|
| Flight_controller | 12374 B (38%) | 12814 B (39%) | 495 B (24%) | 507 B (24%) |
| esc_calibrate | 13042 B (40%) | 13070 B (40%) | 1106 B (54%) | 1098 B (53%) |
| setup | 19890 B (61%) | 19890 B (61%) | 515 B (25%) | 515 B (25%) |

O aumento de flash no controlador de voo vem quase todo do failsafe. Na RAM entraram os instantes do último pulso de cada canal e as variáveis do failsafe, e saíram os `timer_channel_x`.

## Limitações

- As alterações foram validadas por compilação e por análise do código. Não foram testadas em voo. Antes de voar, o comportamento do failsafe deve ser testado na bancada, **sem hélices**, desligando o rádio com os motores armados.
- Os ganhos de PID não foram alterados. Como o termo D mudou de forma, pode ser preciso reajustar um pouco o `pid_d_gain`.
- O `YMFC-AL_setup` não foi modificado, pois só roda uma vez na bancada e não controla os motores.
