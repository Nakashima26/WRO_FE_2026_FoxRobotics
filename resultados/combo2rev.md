# Revisión de código combo2rev (solo lectura)

Tipo: **revisión de código** (no hubo tanda del gemelo). Rama `origin/grok/t/combo2rev` @ d30d8361; revisados 97df4b31, 436585b2, d30d8361 (+ 503f4603 por `frame_time`/`ROUTE_FIX_MAX_YAW_RATE_DPS`, que los 3 usan). La base 59e1030f no está en el remoto de la box; comparé contra `HEAD~3` (503f4603). No pude correr pytest (el venv de la box no trae pytest); revisión solo por lectura.
Rutas relativas a `src/RASPI/cam/pure_pursuit/`. Los números de línea son de d30d8361.

## Prioridad alta / media

1. **route_mode.py:2542 `_force_recta_prefers_tof` y :2675 `_early_stable_tof` — umbrales en lecturas, no en tiempo** (media-alta). `n_inform >= 8` y "2 lecturas informativas" (`latest - count >= 2`) se cumplen en 57/40 = 1.4x menos tiempo a 57 fps (8 lecturas ≈ 140 ms vs 200 ms; 2 lecturas ≈ 35 ms). Si el ToF/sonar refresca más lento que los ACK, las "lecturas informativas" repiten el mismo valor y la confirmación es casi nula: EARLY_STABLE podría fijar con un pico de 2 repeticiones. Arreglo: exigir además un tiempo mínimo (p. ej. >= 0.15 s con `frame_time`/monotonic) o contar solo cambios del ToF crudo; subir el 2 a >=4 si no.
2. **start_fix.py:~252 (503f4603, usado por los 3) filtro de yaw usa tiempo de procesamiento del cuadro, no del ACK** (media). `yaw_step > max_rate*dt` con `dt = frame_time - prev_time`; si dos ACK se procesan en ráfaga (dt 5-8 ms por jitter/GC) un giro legítimo de 100°/s (1.7° por ACK a 60 Hz) se rechaza (límite 0.5-0.8°) y se pierden lecturas justo en la salida; si hay un hueco largo (dt grande) el límite crece y pasa un salto. Arreglo: `dt = max(dt, 1/ACK_HZ)` (≈16 ms) y tope superior (p. ej. min(dt, 0.1)). Nota: ACK repetidos retornan antes de actualizar `last_odom_time`, bien.
3. **route_mode.py:1941-1970 (V2-3 perfil CLEAR)** (media). (a) `hazard` y `wall` se miden desde la línea central sin sumar error de pose ni semiancho del carro; umbral 350 mm y reserva `wall-150` dejan poco margen si el localizador tiene +-40-80 mm (el gemelo con pose perfecta no lo ve). Arreglo: restar ~60-80 mm de `reserve` (o parámetro ROUTE_PROFILE_CLEAR_POSE_MARGIN_MM). (b) `signs` se indexa como ndarray (`signs[None,:,0]`, :1954); si llega como lista de tuplas -> TypeError solo cuando se prenden los flags. Arreglo: `signs = np.asarray(signs, float)` antes. (c) `hazard` usa posición sin `lead` mientras `v_c` resta `lead` a la distancia (:1936): ligera inconsistencia, conservadora, ok.
4. **route_mode.py:1941-1970 `a_c == a_lat` comparación de flotantes para decidir "no modificada por tight/L1"** (baja-media). Funciona porque son el mismo float, pero si `ROUTE_PROFILE_TIGHT_KAPPA` da el mismo valor numérico que `a_lat` se tratará igual. Arreglo: máscara booleana explícita (`base_mask = ...`) en lugar de comparar valores.
5. **route_mode.py:1918 `ROUTE_L23_PROFILE_HORIZON_MM` acorta el horizonte pero `m`/`span` también alimenta el frenado** (media). Con horizonte < distancia de frenado a la velocidad de recta (v^2/(2*a_brk), p. ej. 1.0 m/s y 600 mm/s² = 833 mm + lead) no se ve la curva a tiempo. Arreglo: validar `horizon >= v_max^2/(2*a_brk)` (assert/clamp) al leer el config.

## Localizador (436585b2)

6. **localizer.py:400 `_odom_yaw_advance` usa `time.monotonic()` en :596** (media). En el gemelo hace falta que el reloj sea el simulado (TWIN_RELOJ_SIM) o la ventana de 0.06 s/0.15 s se calcula con reloj real y el resultado depende de la carga de la box. En el carro es el tiempo de procesamiento, no el de medición del ACK: jitter de cuadro mete ruido en `dyaw*lag/dt` (con dt de 60-77 ms el error de tasa es pequeño, ok). Arreglo: pasar `now` desde el llamador con el mismo reloj que usa StartFix (`frame_time`).
7. **localizer.py:~425 signo `th = x[2] + radians(y0) - yaw_advance`** (verificar). El docstring dice rumbo = th - yaw; que el avance resta no es obvio con ese convenio. Tiene sentido si IMU atrasa y el yaw real va adelante (mismo signo que la tasa) solo si la convención de th es contraria al yaw. El gemelo lo validó en ac5 v3 (con yaw simulado con retardo); en el carro confirmar el signo con una vuelta de prueba mirando [SLIP]/innovación en CW y CCW (el flag es por tc (7,8): comprobar que esas esquinas son del mismo sentido de giro en ambos sentidos de pista; `LOC_ODOM_YAW_LAG_TC` es fijo, no depende de CW/CCW).
8. **localizer.py:400 casos borde de la ventana** (baja). Primer ~60 ms tras limpiar el historial devuelve 0 (escalón de corrección al entrar a tc 7-8: el avance aparece de golpe, ~lag*rate = 6° a 100°/s, rotando todo el incremento de ese ACK; es un salto, no una rampa). Arreglo: rampa lineal o aplicar con dt parcial (usar dt real aunque < 60 ms si >= 20 ms). En reversa dp invierte pero el yaw avanza igual: el avance rota dp con el mismo signo, correcto; sin embargo una pausa >0.15 s limpia (bien). Con `yaw` envolviendo +-180 el módulo está bien.
9. **localizer.py:596-598 `_odom_yaw_history.clear()` solo si `lag_s > 0`** (baja): con el flag apagado la deque queda vacía, ok. Si `tc` falta (None) en un ACK dentro de la zona se limpia el historial y se pierde el avance 60 ms.

## Arranque

10. **route_mode.py:~976-990 FORCE_RECTA_TOF_GAP_MM 120** (baja-media). `pm >= 0.75` con `n_inform >= 8` gana al pico firme contra 1-2 votos de recta; si el pico viene de las señales del cajón (el comentario de :905 dice que antes de la pared del fondo el pico es de señales) pesa más de lo que debería. Mitigación existente: solo entra en el forzado (tc==0). Arreglo propuesto: exigir también `d_f` (frontal) <= ~150 cm o pared del fondo vista.
11. **route_mode.py:798 `frame_time` solo se calcula si `ROUTE_FIX_MAX_YAW_RATE_DPS is not None`** (info). OK con el flag de la prueba (100); si alguien lo pone None, `fix.update` recibe None y usa el límite por lectura (2.5° por lectura), que es el que cambia a 57 fps: a 57 fps pasa lecturas aun girando. No es bug, pero no mezclar.

## Cosas que no vi mal
- Unidades mm/m, deg/rad en lo nuevo: consistentes (`radians` solo en el avance; `dyaw*lag/dt` queda en grados -> radianes ok).
- Valores por defecto apagados: `LOC_ODOM_YAW_LAG_S=0.0`, `ROUTE_FIX_EARLY_STABLE_TOF=False`, `FORCE_RECTA_TOF_GAP_MM=None`, `PROFILE_CLEAR_*=None`: sin cambio de comportamiento en el camino viejo (revisado por lectura).
- Costo CPU del perfil nuevo en Pi 5: arreglos de ~100 puntos x señales; despreciable a 57 fps.

## Riesgos del carro real que el gemelo no ve
- Jitter de planificación de la Pi y cola de ACK (puntos 2, 6) y el retardo real del IMU (0.06 s es el medido; varía con la tasa del IMU).
- Error de pose real en la reserva del perfil (punto 3a).
- Deriva térmica/voltaje: `raised = K*(clear_floor-pwm0)` se recorta por `v_max` solo si `voltage` llega; sin ACK de vbat el piso sube con la curva nominal.
