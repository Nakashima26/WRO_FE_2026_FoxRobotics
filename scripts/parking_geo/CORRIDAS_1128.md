# Corridas parking guiado REPLAY + BNO/ToF (2026-11-28 noche, pared 300, recta hasta tB 170)

Notas del usuario por corrida (el resto: "corrio bien" salvo que diga otra cosa).

- 473: bien (usuario).
- 478: **pego con la madera de ATRAS**. El usuario lo puso a proposito mas separado de la pared al arranque para ver que pasaba.
- 480: usuario lo arranco MUY pegado a la pared de afuera a proposito. No alcanzo a corregir (llego pegadisimo al estacionamiento, reversa a tR 259); pego con la madera de ENFRENTE. Usuario: "no se si el pid esta muy bajo".
- 481: ultima de la serie de 10 (usuario: "ya quedo").
- 482: arranque pegado (237); KP de pared 0.05 no lo abrio (se quedo en 265), SEP 272 -> T1 57.4, se trabo afuera a 54 grados.
- 483: arranque separado (414); SEP 368 -> tramo 0 +29 mm; la reversa a la izq llego a 11.8 grados (antes 20-30 a esa separacion); 3 tramos, entro bien (usuario).
- 484: separado (426); SEP 394 -> +42 mm; reversa izq hasta 28.5 grados (478 sin compensar a 397: 39); 4 tramos, minF 23; entro bien (usuario). K 0.5 se queda corto a ~400.
- 485: separado (438); SEP 400 -> +45 mm; reversa izq hasta 24.9; 4 tramos, minF 14; entro bien (usuario).
- 486: pegado (229); KP 0.15 llego a ~290-309 (rumbo hasta +9 al corregir); la orilla de la madera 2 entro al error de pared -> +6 grados al reversear; SEP 335 +13; reversa izq hasta 4.4 grados con tB 30; 3 tramos; usuario: entro pero la esquina delantera casi pega con la madera de enfrente al reversear a la izquierda.
- 487: (firmware sin el fix de orilla) SEP 307, +4 grados al reversear, reversa izq hasta 19, 4 tramos, minF 13.
- 488: pegado (222) -> 312 y derecho (-0.9) con el fix de orilla; reversa izq hasta 22 con tB 41; 4 tramos, minF 15; bien (usuario).
- 498: tramo 0 +20 mm pero x0 igual (-35): la recta por tB 170 lo compensa; reversa izq hasta 30, minF 6, quedo chueco (usuario).
- 499: recta por pose x0=-18; reversa izq hasta 15, minF 18; bien (usuario).
- 500: sep 290, x0 -18, y0 -158; reversa izq rozo la pared EXTERIOR (patino: 235 mm para 50 grados, TIMEOUT a 17 con tB 43); al final se acomodo sin chocar (usuario). Iba muy pegado.
- 501: sep 320, x0 -18, reversa izq hasta 9, minF 41, tR final 100.
- 502: sep 329, x0 -18, reversa izq hasta 12, minF 52, tR final 121: usuario: no entra lo suficiente, queda ligeramente afuera. Con x0 fijo la profundidad y0 queda ~-140 siempre -> el hueco final sigue a la separacion.

## 503-511 (2026-11-29): recta por profundidad, T1 por deriva, centrado y corte TH adelantado
La reversa contraria endereza 0.34 grados/mm en todas (radio ~166) y corta por tB ~36 a ~150 mm:
angulo final = angulo al iniciarla - 0.34*mm. La recta en reversa se tuerce mas entre mas larga.
- 503-505 (recta por profundidad, T1 61): recta 90-138 mm -> contraria empieza a 68 y termina a 14-18; el tramo adelante (corta en tF ~45) no endereza todo y nada lo regresa: terminan pegadas enfrente (tF 46 / 2 / 32). 505 ademas llego a la madera 2 con -10.9 grados (sep 383).
- 5f9a3c40: T1 = 66 - deriva esperada de la recta (3 + 0.05*mm, tope 8) y centrado final fase 62 (mitad de tF-tB, volante al centro).
- 506: T1 59.1, contraria 64.7 -> 11.8, un tramo, final tF 54 / tB 56 (centrado "ya"), -2.5 grados.
- 507: CHOCO. Llego a la madera 2 con -6.3 grados (el seguimiento de pared lo giro -7.9 tras el hueco) -> la madera se detecta ~15 mm tarde; T1 58 y y0 -172: en la contraria el costado delantero derecho pego con la esquina de la madera 2 (tR 36, SIN AVANCE a 53 grados). Pendiente: corregir la deteccion de la madera 2 por el angulo y limitar el rumbo tras el hueco.
- 508: entro; contraria 14.9; el tramo adelante corto en 0.0 a 99 mm/s y al frenar giro hasta -7.2 (el volante tarda en volver).
- 509: entro (usuario: perfecta); 0.9 -> -4.2 al frenar.
- d43c67bc: corte TH adelantado rate*0.12 s (tope 8) y revision del angulo ya parado en la fase 62 (otro tramo si |th|>2).
- 510: contraria 21.5 (x0 -27, solo 133 mm); 2 tramos; TH corto a 1.2 -> -0.35 parado; centro 15 mm; final -0.7, tF 53 / tB 54. Usuario: muy bien.
- 511: llego a la madera 2 abierto +4.8 -> contraria 67.3 -> 18.6; TH corto a 4.9 -> -1.65 (se paso 6.5, el adelanto se quedo corto); centrado REV 9 pero tF 43 / tB 61 casi no cambio. Usuario: bien, un poco chueco pero dentro.
