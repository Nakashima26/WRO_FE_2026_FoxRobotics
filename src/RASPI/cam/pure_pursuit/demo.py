"""Modo demo: acomodo conocido, cámara ignorada, el carro va a pura ruta (encoder + BNO + ToF).

Para demostraciones donde la luz no deja ver las latas. El mapa digital arranca con TODAS las
señales confirmadas (DEMO_LAYOUT) y el resto de los asientos vacíos; el pipeline recibe un cuadro
negro, así que la cámara no vota latas, cintas ni rosa. El ESP hace lo de siempre: INICIO (salida
del cajón, PARK_FORCE_INICIO), sigue la ruta con su odometría y estaciona al final.

Acomodo: "W/T1:R,N/X2:G,..." en el marco del mapa (cajón en la recta W, DIGITAL_MAP_PARKING).
Encender en la Pi: archivo DEMO_FILE (~/wro_demo) con el acomodo en la primera línea; apagar: borrarlo.
"""
from __future__ import annotations

import os

from . import config as C
from .wro_field import SEATS, SECTIONS_CW

# Lo que el modo demo cambia encima de carrera.json (la cámara no sirve -> nada que dependa de ella).
OVERRIDES = {
    "CAM_CHECK_ENABLED": False,     # cuarto oscuro: el chequeo de p99 no deja armar
    "ROUTE_START_BLIND": False,     # cajón en el w0 oficial (1000): no se busca con la cinta
    "PARK_FORCE_INICIO": True,      # sale del cajón sin ver el rosa
}


def parse(spec: str) -> dict[tuple[str, str], str]:
    out: dict[tuple[str, str], str] = {}
    for item in spec.replace(" ", "").split(","):
        if not item:
            continue
        sec_seat, col = item.split(":")
        sec, seat = sec_seat.upper().split("/")
        if sec not in SECTIONS_CW or seat not in SEATS:
            raise ValueError(f"DEMO_LAYOUT: asiento inválido {item!r}")
        out[(sec, seat)] = "Green" if col.upper().startswith("G") else "Red"
    for sec in SECTIONS_CW:
        if not any(s == sec for s, _ in out):
            # route_mode vuelve a "mirar" una recta sin señales: con la cámara ciega quedaría desconocida
            raise ValueError(f"DEMO_LAYOUT: la recta {sec} necesita al menos una señal")
    return out


def layout() -> dict[tuple[str, str], str] | None:
    spec = getattr(C, "DEMO_LAYOUT", None)
    return parse(spec) if spec else None


def empty_seats(lay: dict) -> set:
    return {(sec, s) for sec in SECTIONS_CW for s in SEATS if (sec, s) not in lay}


def load_from_file() -> str | None:
    """Acomodo de DEMO_FILE (si existe) -> C.DEMO_LAYOUT + OVERRIDES. Devuelve el acomodo o None."""
    path = os.path.expanduser(str(getattr(C, "DEMO_FILE", "") or ""))
    if not path or not os.path.isfile(path):
        return None
    with open(path, encoding="utf-8") as f:
        spec = next((ln.strip() for ln in f if ln.strip() and not ln.lstrip().startswith("#")), "")
    parse(spec)   # que truene aquí y no a media carrera
    C.DEMO_LAYOUT = spec
    for k, v in OVERRIDES.items():
        setattr(C, k, v)
    return spec


def seed_map(dm) -> None:
    lay = layout()
    if lay:
        dm.confirmed.update(lay)
