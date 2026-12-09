# Parking: qué hacer sin Claude (12-09)

## DECISIÓN 12-08: `PARK_R_X0_MM = −8` (ya en main) y NO tocar los engranes antes de la competencia.

También 12-08: `PARK_S_FRENTE_LAG_S = 0.30` (antes 0.15). La 1047 pegó con la madera de enfrente: el tramo adelante
cortaba muy tarde cuando iba rápido. Si ahora tarda más tramos en enderezarse, se puede bajar a 0.25, nunca a 0.15.

`PARK_S2_ZONA_ESQ` quedó en **`false`** (probado 1064-1072: más chueco, más tramos y en CW se pasaba). Era: la reversa a tope (tramo 52) frena antes de cortar
(antes cortaba a 190-256 mm/s y seguía rodando 4-7 cm). Si sale peor en casa: ponerlo en `false`.

## 0. Antes de correr: flashear main (la ESP tiene un firmware malo)
1. Abrir en Arduino IDE: `C:\001Escul\WRO2026\WRO2026\src\ESP32\PurePursuitCarrera\PurePursuitCarrera.ino`
   (esa carpeta ya está en main).
2. Placa: ESP32 Dev Module. Puerto: el de la ESP (era COM9).
3. Subir. Si da error de checksum: Herramientas → Upload Speed → 115200, y volver a subir.
4. Reiniciar el runtime en la Pi: apagar y prender el carro, o
   `ssh raspi5 'sudo systemctl stop wro-runtime; sleep 4; sudo systemctl start wro-runtime'`
   (nunca `systemctl restart`: traba la cámara).

## 1. La perilla: `PARK_R_X0_MM` (búscala con Ctrl+F; hoy **−8**, decidido 12-08; antes −18)
Dice qué tan adelante se para el carro antes de meterse en reversa.
- Más grande (−8, 0) = se para más adelante = **más lejos de la madera de atrás**, más cerca de la madera 2 (la de adelante del cajón).
- Más chico (−28) = al revés.
- Cada 10 = 1 cm. Después de cambiarlo, flashear otra vez (paso 0).

## 2. Si quitas el juego del engrane
Hoy el juego se come 0–3 cm del avance antes de meterse. Sin el juego, el carro se va a parar
**~1.5–2 cm más adelante** sin cambiar nada. Eso es bueno para la madera de atrás. Pero al
enderezar, la esquina de enfrente pasa más cerca de la madera 2: antes pasaba a ~6–10 cm (CCW)
y a ~3.5–5 cm (CW).

Haz 3–5 estacionadas **en cada sentido** y mira:

| Si pasa esto | Cambia `PARK_R_X0_MM` |
|---|---|
| Roza la madera 2 (adelante) al enderezar | −18 → −28 |
| Todavía roza la madera de atrás con la llanta | −18 → −8 |
| Ninguna de las dos | no toques nada |

No cambies otras constantes del parking: todas se cortan por ToF o por giroscopio, no les afecta el juego.

## 3. Probar en casa (pared + 2 maderas), igual que en carrera
1. En el `.ino` (Ctrl+F `PARK_TEST_GUIADO`): ponlo en `true`. `PARK_TEST_REVERSA` ya está en `true`. Flashear.
2. Pared recta de ~2 m. Las 2 maderas perpendiculares a la pared, salen 20 cm, **26.3 cm entre caras de adentro**.
3. Carro paralelo a la pared, a 30 cm (no 50: en la 1048 se fue en diagonal a buscarla y confundió la pared
   con la madera 1), unos 50 cm antes de la primera madera. El lado lo escoge solo a los 10 cm de rodar
   (ToF lateral entre 8 y 70 cm; evento `PARED IZQ`/`PARED DER`). Antes lo escogía al picar el botón y la mano
   ganaba: por eso las CW 1053/1054 ignoraron las maderas.
4. GO. Hace: sigue la pared → madera 1 → hueco → madera 2 → avanza 28 cm y se para → **reversa
   buscando la madera 2, como en carrera** → al verla hace exactamente lo mismo que en carrera.
5. Aquí la **madera de atrás es la primera que pasa** (madera 1).
6. Para parecerse a la 1045 (llegó a 33 cm de la pared): `PARK_G_PARED_MM = 330` (Ctrl+F). La 1041 iba a 30 (300).

Experimento (2–3 intentos de cada uno):

| `PARK_R_X0_MM` | Qué debería pasar |
|---|---|
| −18 | lo de siempre |
| −44 | la llanta de atrás toca la madera de atrás (simula la 1045: 2.6 cm más hondo). Si NO toca, el análisis está mal |
| −8 | más lejos de atrás; ver que la esquina de enfrente no toque la madera 2 al enderezar |

**Antes de la carrera: `PARK_TEST_GUIADO = false` y flashear.** Si se queda en `true`, el carro no corre la carrera.

## 4. Si NO quitas el juego
Con −18: de 62 estacionadas (968–1045), 3 rozaron la madera de atrás (983, 1039, 1045) y
casi todas pasan a 0–2 cm. Opcional: −8 (1 cm más adelante) da ~1 cm más de margen atrás.
No está probado en pista.
