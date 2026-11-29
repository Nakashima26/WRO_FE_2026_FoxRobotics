# Parking paralelo: estado de la rama `parking-simple` (2026-11-28)

Para integrarlo al código completo. Todo está en `PurePursuitCarrera.ino` / `PurePursuit.ino` (cambios idénticos)
y en `src/RASPI/cam/pure_pursuit/runtime_nuevo.py`.

## Cómo se prueba hoy (modo de prueba, NO carrera)
- `PARK_TEST_GUIADO = true` + `PARK_G_AUTO = 2`: al GO el carro **no hace la carrera**, va directo a buscar el estacionamiento.
- Fase 60: sigue la pared exterior (ToF lateral del lado más cercano) a `PARK_G_PARED_MM = 300` con rumbo PI
  (`PARK_G_KP`, `PARK_G_KI`); detecta madera 1, hueco y madera 2 **relativo a la pared** (bajada ≥ `PARK_G_BAJADA_MM`).
- Fase 70 (REPLAY, `PARK_R_TRAMOS_ENC = 3` tramos):
  0. adelante centro 139 mm (menos `PARK_R_T0_RODADA_MM`) desde la bajada de la madera 2;
  1. reversa a tope hacia la pared hasta BNO `PARK_S_T1 - PARK_R_T1_ANT_DEG` (≈61°, tope `PARK_R_T1_MAX_MM`);
  2. reversa con el volante al centro hasta ToF trasero ≤ `PARK_R_RECTA_TB_MM = 170` (tope `PARK_R_RECTA_MAX_MM`).
- Fases 52-59 (acomodo por BNO + ToF): reversa a tope contraria hasta ToF trasero ≤ 30 + 0.5·|θ| o θ ≤ `PARK_R_T2`;
  luego alterna adelante/atrás hasta |θ| ≤ 1° (corta por ToF frontal, trasero, mm, o "SIN AVANCE" = BNO quieto 400 ms
  con el volante a tope aunque el encoder cuente → contacto).
- "Paralelo" = el rumbo del BNO al dar GO (hay que arrancar derecho). En carrera habría que dar ese rumbo de otra forma.

## Resultados (scripts/parking_geo/CORRIDAS_1128.md, corridas 472-481)
Lo que decide el resultado es la separación de la pared al empezar la reversa (ToF lateral):

| tR al reversear | resultado |
|---|---|
| ~260 | pega con la pared de afuera al enderezar |
| 276-325 | 3 tramos, la mejor entrada |
| 347-371 | 4 tramos; el tramo adelante llega a ToF frontal 10-30 mm (roza enfrente) |
| ~400 | pega con la madera de atrás |

Radios medidos: reversa a tope hacia la pared ~160 mm (consistente); reversa a tope contraria ~180-220; adelante a tope ~240.
La reversa "recta" (servo 75) siempre gira +5..+12°. La corrida hecha a mano (445, `MEDIDAS_PARK_445.md`) NO sirve de
referencia de radios (empujado el carro pivotea).

## Actualización 23:47 (corridas 482-488)
- Pared: `PARK_G_KP` 0.05 → **0.15**°/mm, tope 7 → 10°. Arrancando a 22-23 cm ya llega a ~300 (482 con 0.05 se quedó en 265).
- El error de pared solo usa lecturas ≥ pared − 40 mm: la orilla de la madera 2 (bajada gradual) abría el carro +4..+6° antes de reversear (486/487).
- **Compensación por separación** (`PARK_R_SEP_*`): se mide el ToF lateral tras la madera 2 durante el tramo 0.
  - > 310 mm: el tramo 0 avanza +0.5 mm por mm de más (tope 80). 483 (368, +29) y 484/485 (~400, +42/+45) entraron bien.
  - < 290 mm: T1 −2°/cm (mín 40).
  - Queda en el log como evento `SEP <sep> n<muestras> extra <mm> T1 <deg>`.
- Abierto: con la misma separación la reversa contraria termina entre 4° y 22° (la "recta" se tuerce 4-10° según la corrida)
  y el ToF frontal llega a 13-15 mm en algunos acomodos. Resolver eso antes de subir velocidad.

## Actualizacion 2026-11-29 (corridas 499-511, ver CORRIDAS_1128.md)
- Tramo 2 (recta en reversa) corta por pose (encoder+BNO desde la madera 2): profundidad y <= -(sep - 150); el tramo 0 termina en
  x_s calculado para que la reversa contraria empiece en x0 = -18.
- T1 = 66 - deriva esperada de la recta (la recta se tuerce 4-8 grados segun su largo): la contraria empieza a ~65-66.
- Acomodo: corte TH adelantado por rate*0.12 s (al frenar el carro sigue girando 3-7 grados) y el angulo se revisa ya parado.
- Fase 62 (solo PARK_TEST_GUIADO): centrado final con volante al centro, la mitad de tF - tB.
- 506, 508-511 entraron; 510 quedo -0.7 grados y tF 53 / tB 54. 507 choco con la esquina de la madera 2 (llego a -6 grados).
- Abierto: el angulo con el que llega a la madera 2 (+-5 grados) cambia la deteccion y el inicio de la contraria (11-21 grados).

## Pendiente / propuesta
1. (hecho) ganancia de pared y compensación por separación, ver arriba.
2. Consistencia de la reversa "recta" / reversa contraria; después subir PWM de la maniobra.
3. En carrera: llegar al estacionamiento siguiendo la pared exterior a ~300 mm y disparar esta misma maniobra.

## Logs
El ESP manda por Serial2 `PL,...` cada ~20 ms y `PEV,...` por evento durante el parking; la Pi los guarda en
`orillasNNN_tele.jsonl` (campo "esp"). Leer con `python3 scripts/parking_geo/plog.py <tele.jsonl>`.
Ojo: `try_readline` de la Pi devuelve el último renglón (puede ser PL); `_ack_reciente()` en runtime_nuevo.py lo resuelve
para el corte de grabación.

## Para volver a carrera
`PARK_TEST_GUIADO = false` (el `PARK_SIMPLE` de carrera, fases 50-59 con disparo por borde de la madera 2, sigue ahí
pero sin las medidas nuevas).
