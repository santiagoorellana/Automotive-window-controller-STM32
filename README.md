# STM32 Window Controller

Controlador embebido para la ventanilla eléctrica de un automóvil, escrito
en C sobre HAL de STM32. Implementa subida y bajada manual, antipinzamiento
redundante (sensor de presión + barrera infrarroja), finales de carrera,
estimación de posición y protección térmica del motor por NTC.

---

## Características

- **Subida y bajada manual** por pulsadores con antirrebote por software.
- **Antipinzamiento redundante** durante el cierre:
  - Sensor de presión binario en la goma del marco.
  - Barrera infrarroja en el hueco de la ventanilla.
  - Cualquiera de las dos señales dispara una **reversa de 1,5 s**.
- **Finales de carrera** superior e inferior que detienen el motor y
  sirven como referencia absoluta de posición.
- **Estimación de posición** por integración temporal
  (1 unidad/ms, 1 s de recorrido total).
- **Protección térmica** del motor: NTC leído por ADC, aviso a 80 °C
  y corte definitivo a 100 °C con histéresis.
- **Driver de motor** mediante puente H con entrada PWM y dos GPIO de
  sentido. Ambas direcciones nunca se activan simultáneamente
  (interlock en software).
- **Log de depuración** por UART2, activable con `DEBUG_LOG`.

---

## Arquitectura del software

El firmware está organizado en seis bloques dentro de `main.c`:

```
PARTE 1  Includes y configuración
PARTE 2  Tipos y API pública
PARTE 3  Estado interno y utilidades
PARTE 4  Lógica del controlador (FSM)
PARTE 5  Inicialización de periféricos
PARTE 6  Punto de entrada
```

### Máquina de estados

```
              ┌────────────────────────────┐
   botón UP   │                            │  botón DOWN
   ─────────► │       WIN_MOVING_UP        │ ◄─────────
              │                            │
              └─────┬──────────────────────┘
                    │ pinch / IR (solo durante UP)
                    ▼
              ┌─────────────┐   timeout 1,5 s
              │WIN_REVERSING├──────────────────► WIN_IDLE
              └─────────────┘
   botón DOWN  ┌───────────────┐
   ──────────► │WIN_MOVING_DOWN│ ── eot_bot ──► WIN_IDLE
              └───────────────┘
   T ≥ 100 °C  ─────────────► WIN_FAULT_OVERHEAT
```

El lazo principal (`window_tick`) se ejecuta cada 1 ms y realiza diez
pasos en orden: lectura debounced de entradas → muestreo de temperatura →
protección térmica → pulsadores → antipinzamiento → fin de reversa →
integración de posición → finales de carrera → salida al motor → log
periódico.

### Antipinzamiento

- El sensor de la goma y la barrera IR se evalúan **solo** cuando el
  estado es `WIN_MOVING_UP` (cerrando). Durante la apertura no hay
  riesgo de pinzamiento.
- Al detectarse cualquiera de las dos señales, el estado pasa a
  `WIN_REVERSING` con dirección `-1` durante `PINCH_REVERSE_MS` (1,5 s).
- Al terminar la reversa se pasa a `WIN_IDLE` y el usuario puede volver
  a intentar el cierre de inmediato.

### Antirrebote

Cada switch tiene su propia máquina `debounce_t`. El estado debounced
solo cambia si la lectura cruda se ha mantenido estable durante
`DEBOUNCE_MS` (5 ms). Esto elimina el ruido mecánico de los pulsadores
y de los finales de carrera sin añadir retardos perceptibles.

### Integración de posición

```
position = 0      → totalmente abierta (abajo)
position = 1000   → totalmente cerrada (arriba)
STEP_PER_MS = 1   → 1 s de recorrido total
```

Cada vez que el motor está en marcha se suma o resta `STEP_PER_MS` por
milisegundo. Los finales de carrera fuerzan la posición a sus valores
extremos, lo que resincroniza la estimación en cada ciclo completo.

### Protección térmica

- Lectura del NTC cada 100 ms, conversión por ecuación Beta.
- Entre 80 °C y 100 °C se registra un aviso por UART.
- A 100 °C el fallo se latcha y el motor se corta hasta que la
  temperatura baje 5 °C por debajo del umbral de aviso (histéresis).
- Al arranque se asume 25 °C hasta la primera lectura válida.

### Log de depuración

Ejemplo de la salida UART durante un cierre con pinzamiento:

```
[000000] [INIT] window controller ready
[000123] [BTN] UP
[000124] [STATUS] pos=0 state=1 T=24.8C
[000374] [STATUS] pos=250 state=1 T=25.1C
[000624] [STATUS] pos=500 state=1 T=25.3C
[000701] [PINCH] pressure -> reverse
[000701] [STATUS] pos=577 state=3 T=25.3C
[000951] [STATUS] pos=327 state=3 T=25.4C
[001151] [STATUS] pos=127 state=3 T=25.4C
[002201] [REV] done -> IDLE
[002201] [STATUS] pos=0 state=0 T=25.4C
```

---

## Plataforma objetivo

- **MCU**: STM32G431RB. El firmware es portable a otras variantes
  STM32G4, STM32F3 o STM32F0 cambiando los parámetros de reloj y
  periféricos de la PARTE 5.
- **Driver de motor**: puente H con entradas IN1/IN2 y PWM
  (DRV8876, VNH5019, BTN8962 o equivalente).
- **Motor**: motorreductor DC 12 V de ventanilla automotriz.
- **Sensor de presión**: switch mecánico o FSR con comparador Schmitt
  a nivel lógico 3,3 V.
- **Barrera IR**: receptor modulado a 38 kHz con salida digital
  (nivel alto cuando el haz está bloqueado).
- **Finales de carrera**: contactos normalmente abiertos a GND.
- **NTC**: 10 kΩ, β = 3950, en divisor con resistencia fija de 10 kΩ.
- **Transceptor UART**: ST-Link VCP o convertidor USB-Serial externo.

### Asignación de pines

| Señal | Pin | Modo | Descripción |
|-------|-----|------|-------------|
| `MOTOR_PWM` | PA8  | TIM1_CH1 AF | PWM al puente H, 20 kHz |
| `MOTOR_IN1` | PB0  | GPIO out    | Sentido A |
| `MOTOR_IN2` | PB1  | GPIO out    | Sentido B |
| `PINCH`     | PC13 | GPIO in PU  | Sensor de presión (activo LOW) |
| `EOT_TOP`   | PC14 | GPIO in PU  | Final de carrera superior (activo LOW) |
| `EOT_BOT`   | PC15 | GPIO in PU  | Final de carrera inferior (activo LOW) |
| `IR_OBJ`    | PB4  | GPIO in     | Barrera IR (activo HIGH) |
| `BTN_UP`    | PB5  | GPIO in PU  | Pulsador subir (activo LOW) |
| `BTN_DOWN`  | PB6  | GPIO in PU  | Pulsador bajar (activo LOW) |
| `NTC`       | PA0  | ADC1_IN1    | Sensor de temperatura |
| `UART2_TX`  | PA2  | USART2_TX   | Log de depuración |
| `UART2_RX`  | PA3  | USART2_RX   | Reservado |

### Configuración de periféricos

- **Reloj**: 170 MHz desde PLL sobre HSI.
- **TIM1**: PWM Generation CH1, `PSC = 0`, `ARR = 999`, `Pulse = 0`.
- **ADC1**: 12 bits, muestreo único por polling, sin DMA.
- **USART2**: 115200 8N1.


---

## Mejoras futuras

- Sustituir la integración temporal por conteo de encoder Hall del motorreductor para una posición absoluta más precisa.
- Añadir antipinzamiento por firma de corriente del motor (shunt + ADC disparado por timer) como tercera barrera de seguridad.
- Integración con los buses de campo del vehículo (CAN / LIN) y diagnóstico UDS.
- Watchdog externo (TPS3813 o equivalente) para seguridad funcional.


---

## Autor

**Santiago Orellana** — 2026