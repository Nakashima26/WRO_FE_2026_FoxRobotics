# Parking de referencia: orillas445 (2026-11-28, a mano con PARK_TEST_GUIADO)

**Así se tiene que estacionar.** Carro movido a mano, volante mandado por WiFi, datos del ACK (`guiado_orillas445.csv`).
Pared exterior a la DERECHA. od = encoder (mm, + adelante), ángulo = BNO relativo al rumbo con que se paró (+ = nariz hacia la isla).

## Escaneo (automático, fase 60)
| Evento | od (mm) | ToF der (mm) |
|---|---|---|
| Madera 1: bajada | ~688 | 285 → 117 |
| Madera 1: subida | ~734 | 77 → 237 |
| Madera 2: bajada → se para | 957 → 970 | 313 → 126 |
| **Madera 2: borde de salida** (lectura vuelve a la pared) | **~995** | 185 → 310 |
| Pared después de la madera 2 | — | ~327 (hueco carro-pared ≈ 30 cm) |

Ojo: el rumbo se fue de −4° a +6° durante el escaneo (control de rumbo flojo).

## Maniobra
| # | Volante | Sentido | Recorrido | Ángulo | Corte / fin |
|---|---|---|---|---|---|
| 0 | centro | adelante | 970 → 1096 (+126) | ~0 | **eje trasero ≈ 1 cm ANTES de la cara de afuera de la madera 2** (borde visto en 995 + 101 mm; ToF 110.6 mm delante del eje) |
| 1 | tope derecha (servo 1, hacia la pared) | reversa | 158 mm | −2° → **63°** | radio ≈ **140 mm** al eje trasero |
| 2 | centro | reversa | 140 mm | 63° → 68° | **ToF trasero ≈ 110 mm** |
| 3 | tope izquierda (servo 156) | reversa | ~64–79 mm | 68° → ~26–30° | ToF trasero ≈ 44–62 mm |
| 4 | tope derecha | adelante | ~13–41 mm | ~26–30° → ~5–9° | **ToF frontal ≈ 28–54 mm** |
| 5 | tope izquierda | reversa | ~13–35 mm | → ~0° | ToF trasero ≈ 31 mm, frontal ≈ 81 mm |

Final: dentro del cajón, paralelo; ToF der (pared) ~68–81 mm.

Los tramos 3–5 son a mano: el carro pivotea/derrapa al empujarlo (20° en 13–41 mm), así que de ahí **no** salen radios; el
acomodo final hay que medirlo con el carro moviéndose solo. Hay dos lecturas de recorrido para esos tramos (las de en vivo y
las del resumen del log), por eso los rangos.

## Contra el simulador (parkgeo.py)
- Radio reversa a tope hacia la pared: real **~140 mm** vs 165 del modelo.
- Con R 140, hueco 30 cm, T1 63°, recta a ToF trasero 110 mm: el sim pide el eje en **+0.5..+1.5 cm** pasado la madera 2; real −1 cm
  → ~2 cm de diferencia, probablemente lo que adelanta el cono del ToF lateral al ver el borde (PARK_S_BORDE_OFS_MM).
