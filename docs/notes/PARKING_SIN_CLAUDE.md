# Parking: qué hacer sin Claude (12-09)

## 0. Antes de correr: flashear main (la ESP tiene un firmware malo)
1. Abrir en Arduino IDE: `C:\001Escul\WRO2026\WRO2026\src\ESP32\PurePursuitCarrera\PurePursuitCarrera.ino`
   (esa carpeta ya está en main).
2. Placa: ESP32 Dev Module. Puerto: el de la ESP (era COM9).
3. Subir. Si da error de checksum: Herramientas → Upload Speed → 115200, y volver a subir.
4. Reiniciar el runtime en la Pi: apagar y prender el carro, o
   `ssh raspi5 'sudo systemctl stop wro-runtime; sleep 4; sudo systemctl start wro-runtime'`
   (nunca `systemctl restart`: traba la cámara).

## 1. La perilla: `PARK_R_X0_MM` (línea ~2235, hoy −18)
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

## 3. Si NO quitas el juego
Con −18: de 62 estacionadas (968–1045), 3 rozaron la madera de atrás (983, 1039, 1045) y
casi todas pasan a 0–2 cm. Opcional: −8 (1 cm más adelante) da ~1 cm más de margen atrás.
No está probado en pista.
